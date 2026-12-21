# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""
system_config: the single source of truth for the bench configuration.

It keeps one YAML file, validates every write and announces each change on a
latched topic, so the other nodes can apply it while they run.

WHY IT EXISTS
  Tunables, limits and the operator language must live in one place that every
  node reads the same way, and that survives a restart. Only this node touches
  the file.

WHAT IT READS
  The file <config_dir>/config.yaml. It subscribes to no topic.

WHAT IT PUBLISHES
  /system_config/changes  (ConfigChange, transient local, depth 10)  one message
                          per accepted set. motion_controller follows it for
                          system_tuning and joints.J1.

WHAT IT SERVES
  /system_config/get   (GetConfig)       one value as JSON.
  /system_config/set   (SetConfig)       validate and store one value; with
                       `persist` true the file is written at once, otherwise the
                       value stays in memory until /system_config/save.
  /system_config/list  (ListConfigKeys)  the keys of a category.
  /system_config/save  (std_srvs/Trigger)  write everything to disk.

WHAT IT CALLS
  Nothing.

ROS PARAMETERS
  config_dir  (string, default empty)  folder that holds config.yaml. Empty means
              ~/.nema_bench (DEFAULT_CONFIG_DIR). The launcher sets it from
              NEMA_RUNTIME_DIR of projects/test_bench/config/paths.env.

WHAT IT DOES NOT DO
  It does not know the unit of a value: it only serializes. The YAML holds angles
  in degrees (the *_deg fields) and the clients convert to rad. It does not push
  values to the nodes: they read at start-up and follow /system_config/changes.
  It validates joints, tools, system_tuning and ui; the other categories are
  stored as they come.

START-UP
  If config.yaml does not exist it is created from DEFAULT_CONFIG. If it has the
  legacy layout (a `node_configs` or `motion_tuning` key) it is copied to
  config.yaml.bak and migrated. A category missing from an existing file is added
  from the defaults.

SCHEMA
  joints:                     # per-joint values, all the per-joint tunables
    J1:
      node_id, active, steps_base, microsteps, gear_ratio, dir_invert
      limit_neg_deg: <= 0     # negative side from zero [deg]
      limit_pos_deg: >= 0     # positive side from zero [deg]
      goal_tolerance_deg, goal_timeout_s, encoder_alive_timeout_s
      pid: {kp, ki, kd}       # stored; no node reads it
  tools:                      # not under joints: a tool need not be a rotary motor
    active: <profile name | null>
    profiles:
      <name>:
        type: servo | pneumatic | digital_output   # the other fields follow it
  system_tuning:              # system-wide, not per joint
    feedback_period_s, state_pub_period_s
  calibration:                # mirror of the encoder zero; written by
    J1 ... J6, TOOL           # motion_controller (calibration.J1)
  feature_flags:              # stored; no node reads them
    debug_usb, motion_log_verbose
  ui:
    language: en | es         # read by the panel, motion_controller, system_watchdog
"""

import json
from pathlib import Path
import shutil

from nema_bench_interfaces.msg import ConfigChange
from nema_bench_interfaces.srv import GetConfig, ListConfigKeys, SetConfig
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy
from std_srvs.srv import Trigger
import yaml

# Folder of config.yaml when the `config_dir` parameter is empty (a bare
# `ros2 run`). The launcher always passes it; this is a home folder owned by the
# project.
DEFAULT_CONFIG_DIR = Path.home() / '.nema_bench'

# Configuration written when config.yaml does not exist, and the source of any
# category that an existing file lacks. Angles are in degrees, times in seconds.
DEFAULT_CONFIG = {
    'joints': {
        'J1': {
            'node_id': 1,
            'active': True,
            'steps_base': 200,
            'microsteps': 8,
            'gear_ratio': 1.0,
            'dir_invert': False,
            # Range limits from the motor zero [deg].
            # neg <= 0, pos >= 0; a zero means "no side in that direction".
            'limit_neg_deg': -180.0,
            'limit_pos_deg': 180.0,
            # Per-joint control-loop tunables.
            'goal_tolerance_deg': 1.15,  # ~0.02 rad
            'goal_timeout_s': 15.0,
            'encoder_alive_timeout_s': 2.0,
            # Closed-loop PID gains. No node reads them.
            'pid': {'kp': 0.0, 'ki': 0.0, 'kd': 0.0},
        },
    },
    'tools': {
        # active = a profiles key, or None if no tool is mounted
        'active': None,
        'profiles': {},
    },
    # Mirror of the raw_zero each Pico node holds in its flash. The Pico (flash)
    # is authoritative; this YAML reflects the last value reported via MSG_CALIB.
    # source: "btn" | "ser" | "none".
    'calibration': {
        'J1': {'raw_zero': 0, 'source': 'none', 'timestamp': ''},
        'J2': {'raw_zero': 0, 'source': 'none', 'timestamp': ''},
        'J3': {'raw_zero': 0, 'source': 'none', 'timestamp': ''},
        'J4': {'raw_zero': 0, 'source': 'none', 'timestamp': ''},
        'J5': {'raw_zero': 0, 'source': 'none', 'timestamp': ''},
        'J6': {'raw_zero': 0, 'source': 'none', 'timestamp': ''},
        'TOOL': {'raw_zero': 0, 'source': 'none', 'timestamp': ''},
    },
    'system_tuning': {
        # System-wide (not per joint): control-loop periods [s]
        'feedback_period_s': 0.1,  # 10 Hz move feedback
        'state_pub_period_s': 0.05,  # 20 Hz /controller_state
    },
    'feature_flags': {
        'debug_usb': False,
        'motion_log_verbose': False,
    },
    'ui': {
        # GUI language: "en" (the default) or "es". Read at start-up by the panel
        # and by the nodes that emit operator lines (motion_controller,
        # system_watchdog). Change it with /system_config/set and relaunch.
        'language': 'en',
    },
}

# Supported tool types and the fields each one requires or accepts.
TOOL_TYPES = {
    'servo': {
        'required': ['node_id', 'limit_neg_deg', 'limit_pos_deg'],
        'optional': ['response_ms'],
    },
    'pneumatic': {
        'required': ['node_id', 'pulse_ms'],
        'optional': [],
    },
    'digital_output': {
        'required': ['node_id'],
        'optional': [],
    },
}


class SystemConfigNode(Node):
    """The configuration node: wiring here, then store, validation and handlers."""

    # ---- Wiring: parameter, store, publisher, services ----
    def __init__(self):
        super().__init__('system_config')

        # Folder of the config file: a ROS parameter, set by the launcher from
        # NEMA_RUNTIME_DIR of projects/test_bench/config/paths.env. Empty falls
        # back to the project's own folder in the home directory.
        self.declare_parameter('config_dir', '')
        config_dir = self.get_parameter('config_dir').value or ''
        base = Path(config_dir).expanduser() if config_dir else DEFAULT_CONFIG_DIR
        self._config_dir = base
        self._config_file = base / 'config.yaml'
        self._backup_file = base / 'config.yaml.bak'

        self._config = self._load_or_init_config()
        self.get_logger().info(
            f'Config loaded from {self._config_file} '
            f'(categories: {list(self._config.keys())})'
        )

        latched_qos = QoSProfile(
            depth=10,
            reliability=QoSReliabilityPolicy.RELIABLE,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
        )
        self._changes_pub = self.create_publisher(
            ConfigChange, '/system_config/changes', latched_qos
        )

        self.create_service(GetConfig, '/system_config/get', self._handle_get)
        self.create_service(SetConfig, '/system_config/set', self._handle_set)
        self.create_service(
            ListConfigKeys, '/system_config/list', self._handle_list
        )
        self.create_service(Trigger, '/system_config/save', self._handle_save)

        self.get_logger().info('system_config ready')

    # ---- Backing store ----

    def _load_or_init_config(self) -> dict:
        """
        Load config.yaml, creating, migrating or completing it as needed.

        Called once from __init__. A missing file is created from DEFAULT_CONFIG.
        A legacy layout is migrated, with a backup. Categories missing from the
        file are added from the defaults. Returns the configuration dictionary.
        """
        if not self._config_file.exists():
            self._config_dir.mkdir(parents=True, exist_ok=True)
            with open(self._config_file, 'w') as f:
                yaml.safe_dump(DEFAULT_CONFIG, f, sort_keys=False)
            self.get_logger().warning(
                f'No previous config; created {self._config_file} with defaults'
            )
            return self._deep_copy(DEFAULT_CONFIG)

        with open(self._config_file, 'r') as f:
            loaded = yaml.safe_load(f) or {}

        # Migration from the legacy layout to the current one
        if self._needs_migration(loaded):
            shutil.copy(self._config_file, self._backup_file)
            self.get_logger().warning(
                f'Old schema detected; migrating. Backup: {self._backup_file}'
            )
            loaded = self._migrate_schema(loaded)
            with open(self._config_file, 'w') as f:
                yaml.safe_dump(loaded, f, sort_keys=False)

        # Add the categories the file lacks (for example `tools` in a file that
        # only had joints, system_tuning and feature_flags).
        added = []
        for cat, defaults in DEFAULT_CONFIG.items():
            if cat not in loaded:
                loaded[cat] = self._deep_copy(defaults)
                added.append(cat)
        if added:
            with open(self._config_file, 'w') as f:
                yaml.safe_dump(loaded, f, sort_keys=False)
            self.get_logger().warning(
                f'Categories added to the existing YAML: {added}'
            )
        return loaded

    @staticmethod
    def _deep_copy(obj):
        """Return an independent copy of a JSON-compatible object."""
        return json.loads(json.dumps(obj))

    def _needs_migration(self, loaded: dict) -> bool:
        """Return True if the YAML has the legacy layout and must be migrated."""
        return ('node_configs' in loaded) or ('motion_tuning' in loaded)

    def _migrate_schema(self, old: dict) -> dict:
        """
        Convert the legacy layout (node_configs, motion_tuning) to the current one.

        Called once by `_load_or_init_config`.
          - node_configs becomes joints, with the angle fields from rad to deg.
          - the per-joint motion_tuning values (goal_tolerance, goal_timeout,
            motor_alive_timeout) go into joints.<J>.
          - the global motion_tuning values (feedback_period, state_pub_period)
            go into system_tuning.
          - tools is set to the defaults.
        """
        import math

        new = {}

        # joints (from node_configs)
        new['joints'] = {}
        for joint_key, joint_cfg in (old.get('node_configs', {}) or {}).items():
            mig = dict(joint_cfg)
            # rad -> deg for the angle fields
            for old_key, new_key in [
                ('limit_neg_rad', 'limit_neg_deg'),
                ('limit_pos_rad', 'limit_pos_deg'),
                ('min_pos_rad', 'limit_neg_deg'),  # alias of the legacy layout
                ('max_pos_rad', 'limit_pos_deg'),  # alias of the legacy layout
            ]:
                if old_key in mig:
                    mig[new_key] = math.degrees(float(mig.pop(old_key)))
            # motion_tuning values go to the per-joint goal_* fields
            old_mt = old.get('motion_tuning', {}) or {}
            if 'goal_tolerance_rad' in old_mt:
                mig['goal_tolerance_deg'] = math.degrees(
                    float(old_mt['goal_tolerance_rad']))
            if 'goal_timeout_s' in old_mt:
                mig['goal_timeout_s'] = float(old_mt['goal_timeout_s'])
            if 'motor_alive_timeout_s' in old_mt:
                mig['encoder_alive_timeout_s'] = float(
                    old_mt['motor_alive_timeout_s'])
            new['joints'][joint_key] = mig

        # system_tuning: the global values of motion_tuning
        new['system_tuning'] = {}
        old_mt = old.get('motion_tuning', {}) or {}
        for key in ('feedback_period_s', 'state_pub_period_s'):
            if key in old_mt:
                new['system_tuning'][key] = float(old_mt[key])

        # tools: the defaults, the legacy layout had none
        new['tools'] = self._deep_copy(DEFAULT_CONFIG['tools'])

        # feature_flags is kept as it is
        if 'feature_flags' in old:
            new['feature_flags'] = old['feature_flags']

        return new

    def _persist_to_disk(self) -> None:
        """Write the whole configuration to config.yaml."""
        with open(self._config_file, 'w') as f:
            yaml.safe_dump(self._config, f, sort_keys=False)

    # ---- Validation ----

    def _validate(self, category: str, key: str, value):
        """Check one value before it is stored; return None if OK, else the error text."""
        if category == 'joints':
            return self._validate_joint(key, value)
        if category == 'tools':
            return self._validate_tools(key, value)
        if category == 'system_tuning':
            return self._validate_system_tuning(key, value)
        if category == 'feature_flags':
            return None  # simple bools/strings
        if category == 'ui':
            return self._validate_ui(key, value)
        # Unknown categories are accepted, so a category can be added without
        # touching the validator.
        return None

    def _validate_ui(self, key, value):
        """Check `ui.language`: it must be 'en' or 'es'."""
        if key == 'language' and value not in ('en', 'es'):
            return f"ui.language must be 'en' or 'es'; got {value}"
        return None

    def _validate_joint(self, key: str, value):
        """
        Check joints.<key>; every angle is in degrees.

        The rules, each applied only to the fields present:
          - value must be a dict
          - limit_neg_deg <= 0 (negative side; 0 = no negative side)
          - limit_pos_deg >= 0 (positive side; 0 = no positive side)
          - limit_neg_deg <= limit_pos_deg (not crossed)
          - goal_tolerance_deg >= 0
          - goal_timeout_s > 0
          - encoder_alive_timeout_s > 0
        """
        if not isinstance(value, dict):
            return f'joints.{key} must be a dict'

        if 'limit_neg_deg' in value:
            ln = value['limit_neg_deg']
            if not isinstance(ln, (int, float)):
                return (f'limit_neg_deg must be a number '
                        f'(it is {type(ln).__name__})')
            if ln > 0:
                return (f'limit_neg_deg must be <= 0 (negative side from '
                        f'zero); got {ln}')

        if 'limit_pos_deg' in value:
            lp = value['limit_pos_deg']
            if not isinstance(lp, (int, float)):
                return (f'limit_pos_deg must be a number '
                        f'(it is {type(lp).__name__})')
            if lp < 0:
                return (f'limit_pos_deg must be >= 0 (positive side from '
                        f'zero); got {lp}')

        if 'limit_neg_deg' in value and 'limit_pos_deg' in value:
            if value['limit_neg_deg'] > value['limit_pos_deg']:
                return (f"limit_neg_deg ({value['limit_neg_deg']}) > "
                        f"limit_pos_deg ({value['limit_pos_deg']}) "
                        f'— crossed limits')

        if 'goal_tolerance_deg' in value:
            gt = value['goal_tolerance_deg']
            if not isinstance(gt, (int, float)) or gt < 0:
                return f'goal_tolerance_deg must be a number >= 0; {gt}'

        for k in ('goal_timeout_s', 'encoder_alive_timeout_s'):
            if k in value:
                v = value[k]
                if not isinstance(v, (int, float)) or v <= 0:
                    return f'{k} must be a number > 0; got {v}'

        return None

    def _validate_tools(self, key: str, value):
        """
        Check tools.<key>.

        The rules:
          - tools.active = string (existing profile key) or None
          - tools.profiles = dict of profiles, each with a valid 'type'
          - each profile validates its fields per type
        """
        if key == 'active':
            if value is None:
                return None
            if not isinstance(value, str):
                return f'tools.active must be a string or null; {value}'
            # Validate the profile exists (if profiles is already in config)
            profs = self._config.get('tools', {}).get('profiles', {})
            if value not in profs and value != '':
                return (f"tools.active = '{value}' but that profile does not "
                        f'exist in tools.profiles (available: {list(profs.keys())})')
            return None

        if key == 'profiles':
            if not isinstance(value, dict):
                return 'tools.profiles must be a dict'
            for prof_name, prof in value.items():
                err = self._validate_tool_profile(prof_name, prof)
                if err is not None:
                    return err
            return None

        return f"tools only has the keys 'active' and 'profiles'; got '{key}'"

    def _validate_tool_profile(self, name: str, prof):
        """Check one tool profile: a dict with a known `type` and that type's fields."""
        if not isinstance(prof, dict):
            return f'tools.profiles.{name} must be a dict'
        t = prof.get('type')
        if t is None:
            return f"tools.profiles.{name} requires a 'type' field"
        if t not in TOOL_TYPES:
            return (f"tools.profiles.{name}.type='{t}' invalid; "
                    f'valid: {list(TOOL_TYPES.keys())}')
        spec = TOOL_TYPES[t]
        for req in spec['required']:
            if req not in prof:
                return (f"tools.profiles.{name} (type={t}) requires '{req}'")
        # limit_*_deg, if present, keep the sign convention of the joints
        if 'limit_neg_deg' in prof and prof['limit_neg_deg'] > 0:
            return (f'tools.profiles.{name}.limit_neg_deg must be <= 0; '
                    f"{prof['limit_neg_deg']}")
        if 'limit_pos_deg' in prof and prof['limit_pos_deg'] < 0:
            return (f'tools.profiles.{name}.limit_pos_deg must be >= 0; '
                    f"{prof['limit_pos_deg']}")
        return None

    def _validate_system_tuning(self, key: str, value):
        """Check system_tuning.<key>: every value is a period in seconds, > 0."""
        if not isinstance(value, (int, float)) or value <= 0:
            return f'system_tuning.{key} must be a number > 0; got {value}'
        return None

    # ---- Service handlers ----

    def _handle_get(self, req, resp):
        """Serve /system_config/get: one value as JSON, or the reason it is missing."""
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
        """
        Serve /system_config/set: validate, store, optionally persist, announce.

        `value_json` is the whole new value of the key. An accepted set is
        published on /system_config/changes. A refusal carries the reason in
        `error`.
        """
        try:
            value = json.loads(req.value_json)
        except json.JSONDecodeError as e:
            resp.success = False
            resp.error = f'value_json is not valid JSON: {e}'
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
                resp.error = f'Persist failed: {e}'
                return resp

        change = ConfigChange()
        change.category = req.category
        change.key = req.key
        change.value_json = req.value_json
        self._changes_pub.publish(change)

        self.get_logger().info(
            f'set {req.category}.{req.key} = {req.value_json[:60]}'
            f"{' (persisted)' if req.persist else ''}"
        )
        resp.success = True
        return resp

    def _handle_list(self, req, resp):
        """Serve /system_config/list: the keys of a category."""
        cat = self._config.get(req.category)
        if cat is None:
            resp.success = False
            resp.error = f"Unknown category: '{req.category}'"
            return resp
        resp.success = True
        resp.keys = list(cat.keys())
        return resp

    def _handle_save(self, _req, resp):
        """Serve /system_config/save: write the whole configuration to disk."""
        try:
            self._persist_to_disk()
            resp.success = True
            resp.message = f'Saved to {self._config_file}'
        except Exception as e:
            resp.success = False
            resp.message = f'Save failed: {e}'
        return resp


def main(args=None):
    """Start the node and spin it until shutdown."""
    rclpy.init(args=args)
    node = SystemConfigNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
