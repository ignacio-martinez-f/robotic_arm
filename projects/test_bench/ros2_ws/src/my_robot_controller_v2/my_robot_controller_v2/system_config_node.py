"""
system_config — single source of truth de configs del sistema nema V2.

Backing store: YAML en ~/.nema_v2/config.yaml. Si no existe al boot, se crea
con defaults. Si existe pero usa schema viejo (anterior a A.4), se migra
automaticamente con backup .bak.

Schema (post A.4):

  joints:                       # configs por junta. Todos los tunables
    J1:                         # per-junta viven aqui (NO en system_tuning).
      node_id, active, steps_base, microsteps, gear_ratio, dir_invert
      limit_neg_deg: <= 0       # lado negativo desde el cero (grados)
      limit_pos_deg: >= 0       # lado positivo (grados)
      goal_tolerance_deg
      goal_timeout_s
      encoder_alive_timeout_s
      pid: {kp, ki, kd}

  tools:                        # NO va en joints — la herramienta puede no
    active: <profile_key | null>  # ser un motor rotatorio (servo, neumatica,
    profiles:                     # digital, etc). Cada perfil declara su 'type'
      <name>:                     # y los demas campos dependen del type.
        type: servo | pneumatic | digital_output
        node_id, ... (segun type)

  system_tuning:                # globales del sistema (no per-junta)
    feedback_period_s
    state_pub_period_s

  feature_flags:
    debug_usb, motion_log_verbose, ...

Convencion de unidades: el YAML guarda grados (user-facing) en campos *_deg.
Los nodos clientes (motion_controller, etc) hacen la conversion deg->rad al
leer. El config_server NO sabe ni le importa la unidad — solo serializa.

Servicios:
  /system_config/get         (GetConfig)
  /system_config/set         (SetConfig)
  /system_config/list        (ListConfigKeys)
  /system_config/save        (Trigger) — persiste todo a disco

Topic latched:
  /system_config/changes     (ConfigChange) — cambios en runtime
"""
import json
import shutil
from pathlib import Path

import rclpy
import yaml
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy
from std_srvs.srv import Trigger

from my_robot_controller_v2_interfaces.msg import ConfigChange
from my_robot_controller_v2_interfaces.srv import (
    GetConfig,
    ListConfigKeys,
    SetConfig,
)


CONFIG_DIR = Path.home() / ".nema_v2"
CONFIG_FILE = CONFIG_DIR / "config.yaml"
BACKUP_FILE = CONFIG_DIR / "config.yaml.bak"

# Defaults Fase A.4 — schema reorganizado.
DEFAULT_CONFIG = {
    "joints": {
        "J1": {
            "node_id": 1,
            "active": True,
            "steps_base": 200,
            "microsteps": 8,
            "gear_ratio": 1.0,
            "dir_invert": False,
            # Limites del rango desde el cero del motor (grados).
            # neg <= 0, pos >= 0; un cero indica "sin lado en esa direccion".
            "limit_neg_deg": -180.0,
            "limit_pos_deg":  180.0,
            # Tunables per-junta del control loop
            "goal_tolerance_deg": 1.15,    # ~0.02 rad
            "goal_timeout_s": 15.0,
            "encoder_alive_timeout_s": 2.0,
            # PID closed-loop (futuro)
            "pid": {"kp": 0.0, "ki": 0.0, "kd": 0.0},
        },
    },
    "tools": {
        # active = clave de profiles, o None si no hay herramienta montada
        "active": None,
        "profiles": {},
    },
    # Fase D — espejo del raw_zero que cada nodo Pico tiene en su flash.
    # El Pico (flash) es autoritativo; este YAML refleja el ultimo valor
    # reportado via MSG_CALIB. source: "btn" | "ser" | "none".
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
        # Globales (NO per-junta): frecuencias del control loop
        "feedback_period_s": 0.1,    # 10 Hz feedback action
        "state_pub_period_s": 0.05,  # 20 Hz pub /controller_state
    },
    "feature_flags": {
        "debug_usb": False,
        "motion_log_verbose": False,
    },
}

# Tipos de herramienta soportados y campos requeridos para cada uno.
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

        self._config = self._load_or_init_config()
        self.get_logger().info(
            f"Config cargada desde {CONFIG_FILE} "
            f"(categorias: {list(self._config.keys())})"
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

        self.get_logger().info("system_config listo")

    # ---- Backing store ---------------------------------------------------

    def _load_or_init_config(self) -> dict:
        if not CONFIG_FILE.exists():
            CONFIG_DIR.mkdir(parents=True, exist_ok=True)
            with open(CONFIG_FILE, "w") as f:
                yaml.safe_dump(DEFAULT_CONFIG, f, sort_keys=False)
            self.get_logger().warning(
                f"Sin config previa; creado {CONFIG_FILE} con defaults"
            )
            return self._deep_copy(DEFAULT_CONFIG)

        with open(CONFIG_FILE, "r") as f:
            loaded = yaml.safe_load(f) or {}

        # Migracion automatica de schema viejo (A.1-A.3) -> nuevo (A.4)
        if self._needs_migration(loaded):
            shutil.copy(CONFIG_FILE, BACKUP_FILE)
            self.get_logger().warning(
                f"Schema viejo detectado; migrando. Backup: {BACKUP_FILE}"
            )
            loaded = self._migrate_schema(loaded)
            with open(CONFIG_FILE, "w") as f:
                yaml.safe_dump(loaded, f, sort_keys=False)

        # Merge: agregar categorias que falten (e.g. tools en yaml viejo
        # que solo tenia joints+system_tuning+feature_flags)
        added = []
        for cat, defaults in DEFAULT_CONFIG.items():
            if cat not in loaded:
                loaded[cat] = self._deep_copy(defaults)
                added.append(cat)
        if added:
            with open(CONFIG_FILE, "w") as f:
                yaml.safe_dump(loaded, f, sort_keys=False)
            self.get_logger().warning(
                f"Categorias agregadas al YAML existente: {added}"
            )
        return loaded

    @staticmethod
    def _deep_copy(obj):
        return json.loads(json.dumps(obj))

    def _needs_migration(self, loaded: dict) -> bool:
        """True si el YAML cargado es del schema viejo (tiene 'node_configs'
        o 'motion_tuning') y debe migrarse al nuevo schema."""
        return ("node_configs" in loaded) or ("motion_tuning" in loaded)

    def _migrate_schema(self, old: dict) -> dict:
        """Migracion one-shot del schema viejo al nuevo:
          - node_configs -> joints, con campos angulares rad -> deg
          - motion_tuning per-junta (goal_tolerance, goal_timeout,
            motor_alive_timeout) -> joints.<J>.{...}
          - motion_tuning globales (feedback_period, state_pub_period)
            -> system_tuning
          - tools queda en defaults (categoria nueva)
        """
        import math

        new = {}

        # joints (de node_configs)
        new["joints"] = {}
        for joint_key, joint_cfg in (old.get("node_configs", {}) or {}).items():
            mig = dict(joint_cfg)
            # rad -> deg para los campos de angulo
            for old_key, new_key in [
                ("limit_neg_rad", "limit_neg_deg"),
                ("limit_pos_rad", "limit_pos_deg"),
                ("min_pos_rad",   "limit_neg_deg"),  # alias mas viejo
                ("max_pos_rad",   "limit_pos_deg"),  # alias mas viejo
            ]:
                if old_key in mig:
                    mig[new_key] = math.degrees(float(mig.pop(old_key)))
            # tunables que vivian en motion_tuning -> per-junta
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

        # system_tuning (globales del antiguo motion_tuning)
        new["system_tuning"] = {}
        old_mt = old.get("motion_tuning", {}) or {}
        for key in ("feedback_period_s", "state_pub_period_s"):
            if key in old_mt:
                new["system_tuning"][key] = float(old_mt[key])

        # tools (categoria nueva, defaults vacios)
        new["tools"] = self._deep_copy(DEFAULT_CONFIG["tools"])

        # feature_flags se preserva tal cual
        if "feature_flags" in old:
            new["feature_flags"] = old["feature_flags"]

        return new

    def _persist_to_disk(self) -> None:
        with open(CONFIG_FILE, "w") as f:
            yaml.safe_dump(self._config, f, sort_keys=False)

    # ---- Validacion ------------------------------------------------------

    def _validate(self, category: str, key: str, value):
        """Retorna None si OK, o un string de error."""
        if category == "joints":
            return self._validate_joint(key, value)
        if category == "tools":
            return self._validate_tools(key, value)
        if category == "system_tuning":
            return self._validate_system_tuning(key, value)
        if category == "feature_flags":
            return None  # bools/strings simples
        # Categorias desconocidas se permiten (extensibilidad futura)
        return None

    def _validate_joint(self, key: str, value):
        """Reglas para una junta (todo en grados):
          - value debe ser dict
          - limit_neg_deg <= 0 (lado negativo; 0 = sin lado negativo)
          - limit_pos_deg >= 0 (lado positivo; 0 = sin lado positivo)
          - limit_neg_deg <= limit_pos_deg (no cruzados)
          - goal_tolerance_deg >= 0
          - goal_timeout_s > 0
          - encoder_alive_timeout_s > 0
        """
        if not isinstance(value, dict):
            return f"joints.{key} debe ser dict"

        if "limit_neg_deg" in value:
            ln = value["limit_neg_deg"]
            if not isinstance(ln, (int, float)):
                return (f"limit_neg_deg debe ser numero "
                        f"(es {type(ln).__name__})")
            if ln > 0:
                return (f"limit_neg_deg debe ser <= 0 (lado negativo desde "
                        f"el cero); recibido {ln}")

        if "limit_pos_deg" in value:
            lp = value["limit_pos_deg"]
            if not isinstance(lp, (int, float)):
                return (f"limit_pos_deg debe ser numero "
                        f"(es {type(lp).__name__})")
            if lp < 0:
                return (f"limit_pos_deg debe ser >= 0 (lado positivo desde "
                        f"el cero); recibido {lp}")

        if "limit_neg_deg" in value and "limit_pos_deg" in value:
            if value["limit_neg_deg"] > value["limit_pos_deg"]:
                return (f"limit_neg_deg ({value['limit_neg_deg']}) > "
                        f"limit_pos_deg ({value['limit_pos_deg']}) "
                        f"— limites cruzados")

        if "goal_tolerance_deg" in value:
            gt = value["goal_tolerance_deg"]
            if not isinstance(gt, (int, float)) or gt < 0:
                return f"goal_tolerance_deg debe ser numero >= 0; {gt}"

        for k in ("goal_timeout_s", "encoder_alive_timeout_s"):
            if k in value:
                v = value[k]
                if not isinstance(v, (int, float)) or v <= 0:
                    return f"{k} debe ser numero > 0; recibido {v}"

        return None

    def _validate_tools(self, key: str, value):
        """Reglas para tools:
          - tools.active = string (clave de profile existente) o None
          - tools.profiles = dict de profiles, cada uno con 'type' valido
          - cada profile valida sus campos segun type
        """
        if key == "active":
            if value is None:
                return None
            if not isinstance(value, str):
                return f"tools.active debe ser string o null; {value}"
            # Validar que el profile existe (si profiles ya esta en config)
            profs = self._config.get("tools", {}).get("profiles", {})
            if value not in profs and value != "":
                return (f"tools.active = '{value}' pero ese perfil no existe "
                        f"en tools.profiles (disponibles: {list(profs.keys())})")
            return None

        if key == "profiles":
            if not isinstance(value, dict):
                return "tools.profiles debe ser dict"
            for prof_name, prof in value.items():
                err = self._validate_tool_profile(prof_name, prof)
                if err is not None:
                    return err
            return None

        return f"tools tiene solo claves 'active' y 'profiles'; recibido '{key}'"

    def _validate_tool_profile(self, name: str, prof):
        if not isinstance(prof, dict):
            return f"tools.profiles.{name} debe ser dict"
        t = prof.get("type")
        if t is None:
            return f"tools.profiles.{name} requiere campo 'type'"
        if t not in TOOL_TYPES:
            return (f"tools.profiles.{name}.type='{t}' invalido; "
                    f"validos: {list(TOOL_TYPES.keys())}")
        spec = TOOL_TYPES[t]
        for req in spec["required"]:
            if req not in prof:
                return (f"tools.profiles.{name} (type={t}) requiere '{req}'")
        # Validar limit_*_deg si aplican
        if "limit_neg_deg" in prof and prof["limit_neg_deg"] > 0:
            return (f"tools.profiles.{name}.limit_neg_deg debe ser <= 0; "
                    f"{prof['limit_neg_deg']}")
        if "limit_pos_deg" in prof and prof["limit_pos_deg"] < 0:
            return (f"tools.profiles.{name}.limit_pos_deg debe ser >= 0; "
                    f"{prof['limit_pos_deg']}")
        return None

    def _validate_system_tuning(self, key: str, value):
        """system_tuning: todos sus tunables son periodos en segundos > 0."""
        if not isinstance(value, (int, float)) or value <= 0:
            return f"system_tuning.{key} debe ser numero > 0; recibido {value}"
        return None

    # ---- Service handlers ------------------------------------------------

    def _handle_get(self, req, resp):
        cat = self._config.get(req.category)
        if cat is None:
            resp.success = False
            resp.error = f"Categoria desconocida: '{req.category}'"
            return resp
        if req.key not in cat:
            resp.success = False
            resp.error = f"Clave '{req.key}' no existe en '{req.category}'"
            return resp
        resp.success = True
        resp.value_json = json.dumps(cat[req.key])
        return resp

    def _handle_set(self, req, resp):
        try:
            value = json.loads(req.value_json)
        except json.JSONDecodeError as e:
            resp.success = False
            resp.error = f"value_json no es JSON valido: {e}"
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
                resp.error = f"Persistencia fallo: {e}"
                return resp

        change = ConfigChange()
        change.category = req.category
        change.key = req.key
        change.value_json = req.value_json
        self._changes_pub.publish(change)

        self.get_logger().info(
            f"set {req.category}.{req.key} = {req.value_json[:60]}"
            f"{' (persistido)' if req.persist else ''}"
        )
        resp.success = True
        return resp

    def _handle_list(self, req, resp):
        cat = self._config.get(req.category)
        if cat is None:
            resp.success = False
            resp.error = f"Categoria desconocida: '{req.category}'"
            return resp
        resp.success = True
        resp.keys = list(cat.keys())
        return resp

    def _handle_save(self, _req, resp):
        try:
            self._persist_to_disk()
            resp.success = True
            resp.message = f"Guardado en {CONFIG_FILE}"
        except Exception as e:
            resp.success = False
            resp.message = f"Fallo al guardar: {e}"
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
