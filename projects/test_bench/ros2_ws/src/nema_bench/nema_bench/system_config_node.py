# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""
system_config — single source of truth for the bench configuration.

Backing store: YAML at <config_dir>/config.yaml, where config_dir is a ROS
parameter (default ~/.nema_bench). The launcher sets it from
projects/test_bench/config/paths.env (NEMA_RUNTIME_DIR). If the file does not exist at
boot it is created with defaults. If it exists but uses an old schema, it is
migrated automatically with a .bak backup.

Schema:

  joints:                       # per-joint configs. All per-joint tunables
    J1:                         # live here (NOT in system_tuning).
      node_id, active, steps_base, microsteps, gear_ratio, dir_invert
      limit_neg_deg: <= 0       # negative side from zero (degrees)
      limit_pos_deg: >= 0       # positive side (degrees)
      goal_tolerance_deg
      goal_timeout_s
      encoder_alive_timeout_s
      pid: {kp, ki, kd}

  tools:                        # NOT in joints — the tool may not be a
    active: <profile_key | null>  # rotary motor (servo, pneumatic, digital,
    profiles:                     # etc). Each profile declares its 'type'
      <name>:                     # and the remaining fields depend on the type.
        type: servo | pneumatic | digital_output
        node_id, ... (per type)

  system_tuning:                # system-wide (not per-joint)
    feedback_period_s
    state_pub_period_s

  feature_flags:
    debug_usb, motion_log_verbose, ...

Unit convention: the YAML stores degrees (user-facing) in *_deg fields. Client
nodes (motion_controller, etc) do the deg->rad conversion on read. The config
server neither knows nor cares about the unit — it only serializes.

Services:
  /system_config/get         (GetConfig)
  /system_config/set         (SetConfig)
  /system_config/list        (ListConfigKeys)
  /system_config/save        (Trigger) — persist everything to disk

Latched topic:
  /system_config/changes     (ConfigChange) — runtime changes
"""
import json
import shutil
from pathlib import Path

import rclpy
import yaml
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy
from std_srvs.srv import Trigger

from nema_bench_interfaces.msg import ConfigChange
from nema_bench_interfaces.srv import (
    GetConfig,
    ListConfigKeys,
    SetConfig,
)


# Runtime config location used when the `config_dir` parameter is not provided
# (bare `ros2 run`). The launcher sets config_dir from projects/test_bench/config/paths.env
# (NEMA_RUNTIME_DIR); this fallback is a project-owned home directory.
DEFAULT_CONFIG_DIR = Path.home() / ".nema_bench"

# Default configuration.
DEFAULT_CONFIG = {
    "joints": {
        "J1": {
            "node_id": 1,
            "active": True,
            "steps_base": 200,
            "microsteps": 8,
            "gear_ratio": 1.0,
            "dir_invert": False,
            # Range limits from the motor zero (degrees).
            # neg <= 0, pos >= 0; a zero means "no side in that direction".
            "limit_neg_deg": -180.0,
            "limit_pos_deg":  180.0,
            # Per-joint control-loop tunables
            "goal_tolerance_deg": 1.15,    # ~0.02 rad
            "goal_timeout_s": 15.0,
            "encoder_alive_timeout_s": 2.0,
            # Closed-loop PID (future)
            "pid": {"kp": 0.0, "ki": 0.0, "kd": 0.0},
        },
    },
    "tools": {
        # active = a profiles key, or None if no tool is mounted
        "active": None,
        "profiles": {},
    },
    # Mirror of the raw_zero each Pico node holds in its flash. The Pico (flash)
    # is authoritative; this YAML reflects the last value reported via MSG_CALIB.
    # source: "btn" | "ser" | "none".
    "calibration": {
        "J1":   {"raw_zero": 0, "source": "none", "timestamp": ""},
        "J2":   {"raw_zero": 0, "source": "none", "timestamp": ""},
        "J3":   {"raw_zero": 0, "source": "none", "timestamp": ""},
        "J4":   {"raw_zero": 0, "source": "none", "timestamp": ""},
        "J5":   {"raw_zero": 0, "source": "none", "timestamp": ""},
        "J6":   {"raw_zero": 0, "source": "none", "timestamp": ""},
        "TOOL": {"raw_zero": 0, "source": "none", "timestamp": ""},
    },
    "system_tuning": {
        # System-wide (NOT per-joint): control-loop rates
        "feedback_period_s": 0.1,    # 10 Hz feedback action
        "state_pub_period_s": 0.05,  # 20 Hz /controller_state publish
    },
    "feature_flags": {
        "debug_usb": False,
        "motion_log_verbose": False,
    },
    "ui": {
        # GUI language: "en" (shipped default) or "es". Read at startup by the
        # GUI and the event-emitting nodes (motion_controller, system_watchdog).
        # Change with /system_config/set and relaunch; a future GUI menu can
        # write it live via the same service.
        "language": "en",
    },
}

# Supported tool types and the required fields for each.
TOOL_TYPES = {
    "servo": {
        "required": ["node_id", "limit_neg_deg", "limit_pos_deg"],
        "optional": ["response_ms"],
    },
    "pneumatic": {
        "required": ["node_id", "pulse_ms"],
        "optional": [],
    },
    "digital_output": {
        "required": ["node_id"],
        "optional": [],
    },
}


class SystemConfigNode(Node):
    def __init__(self):
        super().__init__("system_config")

        # Runtime config location: a ROS parameter (the launcher sets it from
        # projects/test_bench/config/paths.env -> NEMA_RUNTIME_DIR). Empty -> fall back
        # to the project-owned default home directory.
        self.declare_parameter("config_dir", "")
        config_dir = self.get_parameter("config_dir").value or ""
        base = Path(config_dir).expanduser() if config_dir else DEFAULT_CONFIG_DIR
        self._config_dir = base
        self._config_file = base / "config.yaml"
        self._backup_file = base / "config.yaml.bak"

        self._config = self._load_or_init_config()
        self.get_logger().info(
            f"Config loaded from {self._config_file} "
            f"(categories: {list(self._config.keys())})"
        )

        latched_qos = QoSProfile(
            depth=10,
            reliability=QoSReliabilityPolicy.RELIABLE,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
        )
        self._changes_pub = self.create_publisher(
            ConfigChange, "/system_config/changes", latched_qos
        )

        self.create_service(GetConfig, "/system_config/get", self._handle_get)
        self.create_service(SetConfig, "/system_config/set", self._handle_set)
        self.create_service(
            ListConfigKeys, "/system_config/list", self._handle_list
        )
        self.create_service(Trigger, "/system_config/save", self._handle_save)

        self.get_logger().info("system_config ready")

    # ---- Backing store ---------------------------------------------------

    def _load_or_init_config(self) -> dict:
        if not self._config_file.exists():
            self._config_dir.mkdir(parents=True, exist_ok=True)
            with open(self._config_file, "w") as f:
                yaml.safe_dump(DEFAULT_CONFIG, f, sort_keys=False)
            self.get_logger().warning(
                f"No previous config; created {self._config_file} with defaults"
            )
            return self._deep_copy(DEFAULT_CONFIG)

        with open(self._config_file, "r") as f:
            loaded = yaml.safe_load(f) or {}

        # Automatic migration from the old schema to the current one
        if self._needs_migration(loaded):
            shutil.copy(self._config_file, self._backup_file)
            self.get_logger().warning(
                f"Old schema detected; migrating. Backup: {self._backup_file}"
            )
            loaded = self._migrate_schema(loaded)
            with open(self._config_file, "w") as f:
                yaml.safe_dump(loaded, f, sort_keys=False)

        # Merge: add any missing categories (e.g. tools in an old yaml that
        # only had joints+system_tuning+feature_flags)
        added = []
        for cat, defaults in DEFAULT_CONFIG.items():
            if cat not in loaded:
                loaded[cat] = self._deep_copy(defaults)
                added.append(cat)
        if added:
            with open(self._config_file, "w") as f:
                yaml.safe_dump(loaded, f, sort_keys=False)
            self.get_logger().warning(
                f"Categories added to the existing YAML: {added}"
            )
        return loaded

    @staticmethod
    def _deep_copy(obj):
        return json.loads(json.dumps(obj))

    def _needs_migration(self, loaded: dict) -> bool:
        """True if the loaded YAML is the old schema (has 'node_configs' or
        'motion_tuning') and must be migrated to the current schema."""
        return ("node_configs" in loaded) or ("motion_tuning" in loaded)

    def _migrate_schema(self, old: dict) -> dict:
        """One-shot migration from the old schema to the current one:
          - node_configs -> joints, with angular fields rad -> deg
          - per-joint motion_tuning (goal_tolerance, goal_timeout,
            motor_alive_timeout) -> joints.<J>.{...}
          - global motion_tuning (feedback_period, state_pub_period)
            -> system_tuning
          - tools stays at defaults (new category)
        """
        import math

        new = {}

        # joints (from node_configs)
        new["joints"] = {}
        for joint_key, joint_cfg in (old.get("node_configs", {}) or {}).items():
            mig = dict(joint_cfg)
            # rad -> deg for the angle fields
            for old_key, new_key in [
                ("limit_neg_rad", "limit_neg_deg"),
                ("limit_pos_rad", "limit_pos_deg"),
                ("min_pos_rad",   "limit_neg_deg"),  # older alias
                ("max_pos_rad",   "limit_pos_deg"),  # older alias
            ]:
                if old_key in mig:
                    mig[new_key] = math.degrees(float(mig.pop(old_key)))
            # old-schema motion_tuning.* tunables -> per-joint goal_* fields
            old_mt = old.get("motion_tuning", {}) or {}
            if "goal_tolerance_rad" in old_mt:
                mig["goal_tolerance_deg"] = math.degrees(
                    float(old_mt["goal_tolerance_rad"]))
            if "goal_timeout_s" in old_mt:
                mig["goal_timeout_s"] = float(old_mt["goal_timeout_s"])
            if "motor_alive_timeout_s" in old_mt:
                mig["encoder_alive_timeout_s"] = float(
                    old_mt["motor_alive_timeout_s"])
            new["joints"][joint_key] = mig

        # system_tuning (globals from the old motion_tuning)
        new["system_tuning"] = {}
        old_mt = old.get("motion_tuning", {}) or {}
        for key in ("feedback_period_s", "state_pub_period_s"):
            if key in old_mt:
                new["system_tuning"][key] = float(old_mt[key])

        # tools (new category, empty defaults)
        new["tools"] = self._deep_copy(DEFAULT_CONFIG["tools"])

        # feature_flags is preserved as-is
        if "feature_flags" in old:
            new["feature_flags"] = old["feature_flags"]

        return new

    def _persist_to_disk(self) -> None:
        with open(self._config_file, "w") as f:
            yaml.safe_dump(self._config, f, sort_keys=False)

    # ---- Validation ------------------------------------------------------

    def _validate(self, category: str, key: str, value):
        """Return None if OK, or an error string."""
        if category == "joints":
            return self._validate_joint(key, value)
        if category == "tools":
            return self._validate_tools(key, value)
        if category == "system_tuning":
            return self._validate_system_tuning(key, value)
        if category == "feature_flags":
            return None  # simple bools/strings
        if category == "ui":
            return self._validate_ui(key, value)
        # Unknown categories are allowed (future extensibility)
        return None

    def _validate_ui(self, key, value):
        if key == "language" and value not in ("en", "es"):
            return f"ui.language must be 'en' or 'es'; got {value}"
        return None

    def _validate_joint(self, key: str, value):
        """Rules for a joint (everything in degrees):
          - value must be a dict
          - limit_neg_deg <= 0 (negative side; 0 = no negative side)
          - limit_pos_deg >= 0 (positive side; 0 = no positive side)
          - limit_neg_deg <= limit_pos_deg (not crossed)
          - goal_tolerance_deg >= 0
          - goal_timeout_s > 0
          - encoder_alive_timeout_s > 0
        """
        if not isinstance(value, dict):
            return f"joints.{key} must be a dict"

        if "limit_neg_deg" in value:
            ln = value["limit_neg_deg"]
            if not isinstance(ln, (int, float)):
                return (f"limit_neg_deg must be a number "
                        f"(it is {type(ln).__name__})")
            if ln > 0:
                return (f"limit_neg_deg must be <= 0 (negative side from "
                        f"zero); got {ln}")

        if "limit_pos_deg" in value:
            lp = value["limit_pos_deg"]
            if not isinstance(lp, (int, float)):
                return (f"limit_pos_deg must be a number "
                        f"(it is {type(lp).__name__})")
            if lp < 0:
                return (f"limit_pos_deg must be >= 0 (positive side from "
                        f"zero); got {lp}")

        if "limit_neg_deg" in value and "limit_pos_deg" in value:
            if value["limit_neg_deg"] > value["limit_pos_deg"]:
                return (f"limit_neg_deg ({value['limit_neg_deg']}) > "
                        f"limit_pos_deg ({value['limit_pos_deg']}) "
                        f"— crossed limits")

        if "goal_tolerance_deg" in value:
            gt = value["goal_tolerance_deg"]
            if not isinstance(gt, (int, float)) or gt < 0:
                return f"goal_tolerance_deg must be a number >= 0; {gt}"

        for k in ("goal_timeout_s", "encoder_alive_timeout_s"):
            if k in value:
                v = value[k]
                if not isinstance(v, (int, float)) or v <= 0:
                    return f"{k} must be a number > 0; got {v}"

        return None

    def _validate_tools(self, key: str, value):
        """Rules for tools:
          - tools.active = string (existing profile key) or None
          - tools.profiles = dict of profiles, each with a valid 'type'
          - each profile validates its fields per type
        """
        if key == "active":
            if value is None:
                return None
            if not isinstance(value, str):
                return f"tools.active must be a string or null; {value}"
            # Validate the profile exists (if profiles is already in config)
            profs = self._config.get("tools", {}).get("profiles", {})
            if value not in profs and value != "":
                return (f"tools.active = '{value}' but that profile does not "
                        f"exist in tools.profiles (available: {list(profs.keys())})")
            return None

        if key == "profiles":
            if not isinstance(value, dict):
                return "tools.profiles must be a dict"
            for prof_name, prof in value.items():
                err = self._validate_tool_profile(prof_name, prof)
                if err is not None:
                    return err
            return None

        return f"tools only has the keys 'active' and 'profiles'; got '{key}'"

    def _validate_tool_profile(self, name: str, prof):
        if not isinstance(prof, dict):
            return f"tools.profiles.{name} must be a dict"
        t = prof.get("type")
        if t is None:
            return f"tools.profiles.{name} requires a 'type' field"
        if t not in TOOL_TYPES:
            return (f"tools.profiles.{name}.type='{t}' invalid; "
                    f"valid: {list(TOOL_TYPES.keys())}")
        spec = TOOL_TYPES[t]
        for req in spec["required"]:
            if req not in prof:
                return (f"tools.profiles.{name} (type={t}) requires '{req}'")
        # Validate limit_*_deg if present
        if "limit_neg_deg" in prof and prof["limit_neg_deg"] > 0:
            return (f"tools.profiles.{name}.limit_neg_deg must be <= 0; "
                    f"{prof['limit_neg_deg']}")
        if "limit_pos_deg" in prof and prof["limit_pos_deg"] < 0:
            return (f"tools.profiles.{name}.limit_pos_deg must be >= 0; "
                    f"{prof['limit_pos_deg']}")
        return None

    def _validate_system_tuning(self, key: str, value):
        """system_tuning: all its tunables are periods in seconds > 0."""
        if not isinstance(value, (int, float)) or value <= 0:
            return f"system_tuning.{key} must be a number > 0; got {value}"
        return None

    # ---- Service handlers ------------------------------------------------

    def _handle_get(self, req, resp):
        cat = self._config.get(req.category)
        if cat is None:
            resp.success = False
            resp.error = f"Unknown category: '{req.category}'"
            return resp
        if req.key not in cat:
            resp.success = False
            resp.error = f"Key '{req.key}' does not exist in '{req.category}'"
            return resp
        resp.success = True
        resp.value_json = json.dumps(cat[req.key])
        return resp

    def _handle_set(self, req, resp):
        try:
            value = json.loads(req.value_json)
        except json.JSONDecodeError as e:
            resp.success = False
            resp.error = f"value_json is not valid JSON: {e}"
            return resp

        err = self._validate(req.category, req.key, value)
        if err is not None:
            resp.success = False
            resp.error = err
            return resp

        if req.category not in self._config:
            self._config[req.category] = {}
        self._config[req.category][req.key] = value

        if req.persist:
            try:
                self._persist_to_disk()
            except Exception as e:
                resp.success = False
                resp.error = f"Persist failed: {e}"
                return resp

        change = ConfigChange()
        change.category = req.category
        change.key = req.key
        change.value_json = req.value_json
        self._changes_pub.publish(change)

        self.get_logger().info(
            f"set {req.category}.{req.key} = {req.value_json[:60]}"
            f"{' (persisted)' if req.persist else ''}"
        )
        resp.success = True
        return resp

    def _handle_list(self, req, resp):
        cat = self._config.get(req.category)
        if cat is None:
            resp.success = False
            resp.error = f"Unknown category: '{req.category}'"
            return resp
        resp.success = True
        resp.keys = list(cat.keys())
        return resp

    def _handle_save(self, _req, resp):
        try:
            self._persist_to_disk()
            resp.success = True
            resp.message = f"Saved to {self._config_file}"
        except Exception as e:
            resp.success = False
            resp.message = f"Save failed: {e}"
        return resp


def main(args=None):
    rclpy.init(args=args)
    node = SystemConfigNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
