#!/usr/bin/env python3
"""
motion_controller_node.py — Cerebro de alto nivel del NEMA digital twin V2.

[V2] Único nodo con autoridad sobre el firmware ESP32. Mantiene la state
machine (ESTOP latch, PLAY pause, mutex vel/pos), valida intents recibidos
de la GUI o de futuros clientes (input_router, scripts), y traduce a
comandos simples para el firmware.

ARQUITECTURA:
  Subs (entrada):
    /joint_states        (sensor_msgs/JointState)  — pos actual desde firmware
    /control_status      (std_msgs/String, TL)     — estado encoder/AGC/MAG
    /ui/intent/velocity  (std_msgs/Float32)        — RPM con signo, stream ~50Hz

  Services (server):
    /ui/intent/safety    (SafetyAction)            — ESTOP/RELEASE/PLAY/ZERO/STATUS
    /ui/intent/pos_incr  (PositionIncrement)       — delta rad sobre target actual

  Action server:
    /ui/intent/move_to_position (MoveToPosition)   — movimiento absoluto rad
                                                     con feedback (% progreso)
                                                     y soporte de cancel/preempt.
                                                     Reemplaza pos_abs y HOME.

  Pub (salida hacia firmware):
    /cmd_vel_target      (std_msgs/Float32)        — RPM hacia firmware (stream)

  Service clients del firmware (reemplazan /cmd_pos_target y /cmd_request):
    /esp32/set_position_target (Esp32SetPositionTarget)  — target rad, accepted/rejected
    /esp32/set_estop           (std_srvs/SetBool)         — engage/release latch
    /esp32/zero_encoder        (std_srvs/Trigger)         — re-cero del encoder Pico
    /esp32/refresh_status      (std_srvs/Empty)           — fuerza re-pub /control_status

  Pubs (salida hacia GUI / log del operario):
    /controller_state    (ControllerState)         — estado replicado, ~20Hz
    /ui/event_log        (std_msgs/String)         — eventos user-friendly publicados
                                                     en cada handler operacional
                                                     (única fuente de mensajes
                                                     visibles al operario)

  Pull-on-demand:
    /motion_controller/get_state (GetControllerState)  — snapshot atómico del estado
"""
import math
import threading
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from rclpy.action import ActionServer, GoalResponse, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup, MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from sensor_msgs.msg import JointState
from std_msgs.msg import Float32, String
from std_srvs.srv import Empty as EmptySrv, Trigger, SetBool

import json
from my_robot_controller_v2_interfaces.msg import ControllerState, ConfigChange, ControlStatus
from my_robot_controller_v2_interfaces.srv import (
    SafetyAction, PositionIncrement, GetControllerState,
    Esp32SetPositionTarget, GetConfig, SetConfig,
)
from my_robot_controller_v2_interfaces.action import MoveToPosition

# Modos del motor (qué tipo de comando se ejecuta)
MODE_IDLE     = 'idle'
MODE_VELOCITY = 'velocity'
MODE_POSITION = 'position'

# Estados del sistema (state machine ESTOP/PAUSE).
# 3 estados explicitos. ESTOP_RELEASE siempre va a PAUSED — el operario decide
# si reanuda con PLAY (saved_target) o sobreescribe con nuevo comando.
ST_OPERATIVO = 'operativo'   # listo, sin restricciones
ST_PAUSED    = 'paused'      # frenado; saved_target listo. PLAY resume; nuevo cmd sobreescribe
ST_ESTOP     = 'estop'       # bloqueo total; rechaza vel/pos/incr. ESTOP toggle libera a PAUSED

# Defaults de fallback si el config_server no responde al boot.
# Internamente trabajamos en rad. El config_server expone los valores en
# grados (campos *_deg en YAML) y este nodo hace la conversion al leer.
# Schema actual (post A.4): tunables per-junta viven en joints.<J>; y
# system_tuning tiene los globales (feedback_period_s, state_pub_period_s).
DEFAULT_TUNABLES = {
    'goal_tolerance_rad':      0.02,    # ~1.15 deg
    'goal_timeout_s':          15.0,
    'encoder_alive_timeout_s': 2.0,
    'feedback_period_s':       0.1,
    'state_pub_period_s':      0.05,
}
# Limites del rango de movimiento de J1 (defaults si config_server no responde).
# limit_neg_rad = lado negativo del rango desde el cero (siempre <= 0).
# limit_pos_rad = lado positivo (siempre >= 0). Asimetricos a proposito:
# las juntas del brazo no son simetricas respecto al cero (e.g. J2: -45 a +90).
DEFAULT_LIMIT_NEG_RAD = -math.pi
DEFAULT_LIMIT_POS_RAD =  math.pi


class MotionController(Node):

    def __init__(self):
        super().__init__('motion_controller')

        # Tunables y limites — defaults; sobrescritos al boot desde config_server
        # via /system_config/get. Hot-reload soft: cambios via /system_config/changes
        # actualizan estas variables, pero el goal en curso usa el snapshot que
        # tomó al iniciar _execute_move.
        self._tunables      = dict(DEFAULT_TUNABLES)
        self._limit_neg_rad = DEFAULT_LIMIT_NEG_RAD
        self._limit_pos_rad = DEFAULT_LIMIT_POS_RAD

        # Estado del sistema (single source of truth — state machine 3 estados)
        self._state              = ST_OPERATIVO
        self._mode               = MODE_IDLE
        self._current_target_rad = 0.0
        self._saved_target_rad   = 0.0
        self._motor_pos_rad      = 0.0

        # Link health — venido del watchdog vía /esp32/link_ping_ms.
        # last_link_ms: None=sin medición, -1.0=DOWN, >0=round-trip ms.
        # last_link_ms_t: monotonic del último mensaje (para detectar staleness
        # si el watchdog está caído, no si el firmware está caído).
        self._last_link_ms   = None
        self._last_link_ms_t = 0.0

        # Cache MÍNIMO de /control_status — solo lo que necesita el sync de
        # calibración Fase D al config_server. El resto (agc/mag/flags/enc) y
        # la composición + emisión de STATUS al operario viven en el watchdog.
        # Fase D — calibracion espejada del Pico. None = sin valor recibido aun.
        # Cuando cambia, se sincroniza a calibration.J1 del config_server.
        self._enc_zero      = None
        self._enc_zsrc      = None

        # Cache del ultimo evento publicado a /ui/event_log para suprimir
        # repeticiones identicas (evita spam de N STATUS iguales durante el
        # warming up de la conexion XRCE en el arranque)
        self._last_event_text = None

        # Coordinación de goals de la action
        self._goal_lock           = threading.Lock()
        self._current_goal_handle = None  # tipo: ServerGoalHandle | None

        # Callback groups: services y subs en MUTUALLY_EXCLUSIVE para evitar
        # race del MultiThreadedExecutor que invocaba el handler dos veces por
        # un solo request. Action server mantiene su Reentrant aparte abajo.
        self._cg_main = MutuallyExclusiveCallbackGroup()

        # Subs firmware
        self.create_subscription(JointState, 'joint_states',
                                 self._on_joint_state, 10,
                                 callback_group=self._cg_main)
        qos_tl = QoSProfile(depth=1,
                            durability=DurabilityPolicy.TRANSIENT_LOCAL,
                            reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(ControlStatus, 'control_status',
                                 self._on_status, qos_tl,
                                 callback_group=self._cg_main)
        # Link health desde el watchdog — fuente única para _motor_is_connected.
        self.create_subscription(Float32, 'esp32/link_ping_ms',
                                 self._on_link_ping_ms, 10,
                                 callback_group=self._cg_main)

        # Sub intent velocidad (topic, alta frecuencia)
        self.create_subscription(Float32, 'ui/intent/velocity',
                                 self._on_velocity_intent, 10,
                                 callback_group=self._cg_main)

        # Pub firmware: solo /cmd_vel_target sigue siendo topic (stream continuo).
        self.pub_vel = self.create_publisher(Float32, 'cmd_vel_target', 10)

        # Clients firmware: 4 services reemplazan /cmd_pos_target y /cmd_request.
        self.cli_esp32_set_pos = self.create_client(Esp32SetPositionTarget,
                                                    'esp32/set_position_target')
        self.cli_esp32_estop   = self.create_client(SetBool, 'esp32/set_estop')
        self.cli_esp32_zero    = self.create_client(Trigger, 'esp32/zero_encoder')
        # /esp32/refresh_status ya no se invoca desde acá — vive en el watchdog
        # como parte del pipeline /ui/intent/refresh_status.

        # Pub estado para la GUI
        self.pub_state = self.create_publisher(ControllerState,
                                               'controller_state', 10)

        # Pub eventos user-friendly para que la GUI los muestre en su log widget
        self.pub_event_log = self.create_publisher(String, 'ui/event_log', 10)

        # Services — todos en MutuallyExclusiveCallbackGroup para serializar.
        self.create_service(SafetyAction,
                            'ui/intent/safety',  self._srv_safety,
                            callback_group=self._cg_main)
        self.create_service(PositionIncrement,
                            'ui/intent/pos_incr', self._srv_pos_incr,
                            callback_group=self._cg_main)
        self.create_service(GetControllerState,
                            'motion_controller/get_state',
                            self._srv_get_state,
                            callback_group=self._cg_main)

        # Action server (callback group reentrante para que feedback/timer no
        # se bloqueen mientras execute_callback está en su loop)
        cb_group = ReentrantCallbackGroup()
        self._action_server = ActionServer(
            self,
            MoveToPosition,
            'ui/intent/move_to_position',
            execute_callback=self._execute_move,
            callback_group=cb_group,
            goal_callback=self._goal_callback,
            handle_accepted_callback=self._handle_accepted,
            cancel_callback=self._cancel_callback,
        )

        # Cliente del config_server — bloqueo corto al boot, fallback a defaults
        # si no responde (system_config puede no haber arrancado todavía).
        self._cfg_client = self.create_client(
            GetConfig, '/system_config/get', callback_group=self._cg_main)
        # Cliente de write — Fase D usa esto para espejar raw_zero del Pico.
        self._cfg_set_client = self.create_client(
            SetConfig, '/system_config/set', callback_group=self._cg_main)
        self._load_initial_config()

        # Suscripcion a cambios del config_server — hot-reload soft de tunables.
        # Los cambios se reflejan en self._tunables / self._limit_neg_rad /
        # self._limit_pos_rad inmediatamente, pero un goal MoveToPosition en curso
        # ya tomo snapshot al inicio y no se ve afectado.
        qos_changes = QoSProfile(depth=10,
                                 durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                 reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(ConfigChange,
                                 '/system_config/changes',
                                 self._on_config_change, qos_changes,
                                 callback_group=self._cg_main)

        # Publicación de estado — periodo viene del config_server (default 0.05s = 20Hz)
        self.create_timer(self._tunables['state_pub_period_s'],
                          self._publish_state, callback_group=self._cg_main)

        self.get_logger().info(
            f'motion_controller listo — estado inicial: {self._state}')

    # ── Config server: lectura inicial + hot-reload soft ──────────────────────

    def _load_initial_config(self):
        """Lee del config_server al boot. Si no esta disponible, usa defaults
        en silencio (con un warning). El sistema funciona aunque config_server
        no haya arrancado: solo no se aprovechan los tunables persistidos.

        Schema esperado (post A.4):
          - joints.J1.{limit_neg_deg, limit_pos_deg, goal_tolerance_deg,
                       goal_timeout_s, encoder_alive_timeout_s, ...}
          - system_tuning.{feedback_period_s, state_pub_period_s}
        Convierte grados -> rad en el boundary del cliente."""
        # 5 s para tolerar el discovery de DDS cuando ambos nodos arrancan
        # en paralelo desde el launch (hace falta más que la latencia natural
        # de _load_or_init_config + create_service del system_config)
        if not self._cfg_client.wait_for_service(timeout_sec=5.0):
            self.get_logger().warning(
                'config_server no respondio en 5s — usando defaults')
            return

        # Globales del sistema
        st = self._fetch_value('system_tuning', 'feedback_period_s')
        if isinstance(st, (int, float)):
            self._tunables['feedback_period_s'] = float(st)
        st = self._fetch_value('system_tuning', 'state_pub_period_s')
        if isinstance(st, (int, float)):
            self._tunables['state_pub_period_s'] = float(st)

        # Per-junta J1 (limites + tunables) — conversion deg->rad
        self._apply_joint_config('J1', self._fetch_value('joints', 'J1'))

        self.get_logger().info(
            f'config cargada: tunables={self._tunables} '
            f'limites=[{math.degrees(self._limit_neg_rad):+.1f}°, '
            f'{math.degrees(self._limit_pos_rad):+.1f}°]')

    def _apply_joint_config(self, joint_key: str, v):
        """Aplica el dict de un joint a las variables internas, haciendo
        conversion deg->rad en los campos angulares. joint_key es informativo
        (hoy solo J1)."""
        if not isinstance(v, dict):
            return
        if 'limit_neg_deg' in v:
            self._limit_neg_rad = math.radians(float(v['limit_neg_deg']))
        if 'limit_pos_deg' in v:
            self._limit_pos_rad = math.radians(float(v['limit_pos_deg']))
        if 'goal_tolerance_deg' in v:
            self._tunables['goal_tolerance_rad'] = math.radians(
                float(v['goal_tolerance_deg']))
        if 'goal_timeout_s' in v:
            self._tunables['goal_timeout_s'] = float(v['goal_timeout_s'])
        if 'encoder_alive_timeout_s' in v:
            self._tunables['encoder_alive_timeout_s'] = float(
                v['encoder_alive_timeout_s'])

    def _fetch_value(self, category: str, key: str):
        """Helper bloqueante para leer una clave. Retorna el valor (deserializado
        de JSON) o None si fallo."""
        req = GetConfig.Request()
        req.category = category
        req.key = key
        future = self._cfg_client.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=1.0)
        if not future.done():
            self.get_logger().warning(f'timeout leyendo {category}.{key}')
            return None
        resp = future.result()
        if not resp.success:
            self.get_logger().warning(
                f'config_server: {resp.error or "sin valor"} ({category}.{key})')
            return None
        try:
            return json.loads(resp.value_json)
        except json.JSONDecodeError:
            self.get_logger().warning(
                f'config_server retorno JSON invalido en {category}.{key}')
            return None

    def _fetch_tunable(self, category: str, key: str, into: dict):
        """Lee un escalar desde config_server y lo guarda en into[key].
        Si falla, into[key] mantiene su valor actual (default)."""
        v = self._fetch_value(category, key)
        if v is not None:
            into[key] = v

    def _on_config_change(self, msg: ConfigChange):
        """Callback del topic /system_config/changes. Aplica updates de tunables
        del motion_controller. NO afecta goals en curso (toman snapshot)."""
        try:
            value = json.loads(msg.value_json)
        except json.JSONDecodeError:
            return

        if msg.category == 'system_tuning':
            if msg.key in ('feedback_period_s', 'state_pub_period_s'):
                if isinstance(value, (int, float)) and value > 0:
                    self._tunables[msg.key] = float(value)
                    self.get_logger().info(
                        f'tunable global actualizado: {msg.key}={value} '
                        f'(aplica al proximo goal/ciclo)')

        elif msg.category == 'joints' and msg.key == 'J1':
            if isinstance(value, dict):
                old_neg, old_pos = self._limit_neg_rad, self._limit_pos_rad
                self._apply_joint_config('J1', value)
                self.get_logger().info(
                    f'config J1 actualizada: '
                    f'limites=[{math.degrees(self._limit_neg_rad):+.1f}°, '
                    f'{math.degrees(self._limit_pos_rad):+.1f}°] '
                    f'(prev=[{math.degrees(old_neg):+.1f}°, '
                    f'{math.degrees(old_pos):+.1f}°]) '
                    f'(aplica al proximo goal)')

    # ── Derivaciones del state (interfaz publica estable) ─────────────────────
    @property
    def _estop_active(self) -> bool:
        return self._state == ST_ESTOP

    @property
    def _paused(self) -> bool:
        return self._state == ST_PAUSED

    def _set_state(self, new_state: str, reason: str = ''):
        if new_state != self._state:
            msg_txt = f'STATE: {self._state} → {new_state}' + (f' ({reason})' if reason else '')
            self.get_logger().info(msg_txt)
            self._publish_event(msg_txt)
            self._state = new_state

    def _publish_event(self, text: str, force: bool = False):
        """Publica un evento user-friendly al bus /ui/event_log para la GUI.

        De-dup por texto (default): suprime publicaciones consecutivas con el
        mismo texto. Evita spam durante warming-up XRCE o polling — la GUI
        solo ve los cambios reales de estado.

        force=True: bypass del de-dup. Usar para eventos que SON feedback
        explícito de una acción del operario (típicamente STATUS, donde el
        usuario espera ver una línea en el log cada vez que presiona el
        botón, aunque el contenido sea idéntico al anterior)."""
        if not force and text == self._last_event_text:
            return
        self._last_event_text = text
        self.pub_event_log.publish(String(data=text))

    def _motor_is_connected(self) -> bool:
        """True si el watchdog reportó link OK recientemente.

        Fuente única de verdad: /esp32/link_ping_ms publicado por el
        system_watchdog. -1.0 = DOWN (watchdog detectó timeout). Si no
        recibimos updates del watchdog en >encoder_alive_timeout_s,
        asumimos que el watchdog murió y reportamos desconectado.
        """
        if self._last_link_ms_t == 0.0:
            return False  # boot, sin medición todavía
        stale = (time.monotonic() - self._last_link_ms_t
                 > self._tunables['encoder_alive_timeout_s'])
        if stale:
            return False
        return self._last_link_ms is not None and self._last_link_ms > 0

    def _call_esp32(self, client, request, label: str):
        """Llamada async fire-and-forget a un service del firmware con log de fallos."""
        if not client.service_is_ready():
            self.get_logger().warn(f'service {label} no disponible — comando perdido')
            return
        future = client.call_async(request)
        future.add_done_callback(lambda f: self._log_esp32_response(f, label))

    def _log_esp32_response(self, future, label: str):
        try:
            resp = future.result()
            ok = getattr(resp, 'accepted', None)
            if ok is None:
                ok = getattr(resp, 'success', True)
            if not ok:
                msg = getattr(resp, 'reason', None) or getattr(resp, 'message', '?')
                self.get_logger().warn(f'firmware {label} rechazó: {msg}')
        except Exception as e:
            self.get_logger().error(f'firmware {label} excepción: {e}')

    # ── Subs ──────────────────────────────────────────────────────────────────

    def _on_joint_state(self, msg: JointState):
        if 'nema_joint' in msg.name:
            idx = list(msg.name).index('nema_joint')
            if idx < len(msg.position):
                self._motor_pos_rad = msg.position[idx]

    def _on_link_ping_ms(self, msg: Float32):
        self._last_link_ms   = float(msg.data)
        self._last_link_ms_t = time.monotonic()

    def _on_status(self, msg: ControlStatus):
        """Usa SOLO los campos de calibración Fase D (raw_zero/calib_source) para
        espejarlos al config_server. El resto del estado del encoder
        (agc/mag/flags/connected) lo consume el watchdog para componer el STATUS.
        Fase 7: msg.alarm/alarm_source/estop_physical/tilt_deg disponibles (placeholder).
        Esquema multi-eje: indice 0 = J1 (banco single-axis)."""
        # int() obligatorio: los arrays de rosidl deserializan a numpy (int32/uint8)
        # y json.dumps no serializa tipos numpy (rompia _sync_calibration_to_config).
        zero = int(msg.raw_zero[0])
        zsrc = int(msg.calib_source[0])
        if zero != self._enc_zero or zsrc != self._enc_zsrc:
            self._enc_zero = zero
            self._enc_zsrc = zsrc
            self._sync_calibration_to_config('J1', zero, zsrc)

    def _sync_calibration_to_config(self, joint_key: str, raw_zero: int, source_int: int):
        """Espeja al config_server el raw_zero+source recibido del Pico via MSG_CALIB.
        El Pico es autoritativo; este sync mantiene el YAML legible para el operario
        y para herramientas externas (backup, diff git, wizards futuros)."""
        from datetime import datetime, timezone
        src_str = {0: 'btn', 1: 'ser', 0xFF: 'none'}.get(source_int, f'unknown({source_int})')
        if not self._cfg_set_client.service_is_ready():
            self.get_logger().debug(
                f'sync calibration {joint_key}: config_server no listo, salteando')
            return
        req = SetConfig.Request()
        req.category   = 'calibration'
        req.key        = joint_key
        req.value_json = json.dumps({
            'raw_zero':  raw_zero,
            'source':    src_str,
            'timestamp': datetime.now(timezone.utc).isoformat(),
        })
        req.persist    = True
        future = self._cfg_set_client.call_async(req)
        future.add_done_callback(
            lambda f, jk=joint_key, rz=raw_zero, ss=src_str:
                self._on_calib_synced(f, jk, rz, ss))

    def _on_calib_synced(self, future, jk: str, rz: int, ss: str):
        try:
            resp = future.result()
        except Exception as e:
            self.get_logger().warning(f'sync calibration {jk} fallo: {e}')
            return
        if getattr(resp, 'success', False):
            self.get_logger().info(
                f'calibration.{jk} sincronizada: raw_zero={rz} source={ss}')
        else:
            err = getattr(resp, 'error', 'sin detalle')
            self.get_logger().warning(
                f'calibration.{jk} sync rechazada por config_server: {err}')

    def _on_velocity_intent(self, msg: Float32):
        if self._estop_active:
            return
        rpm = float(msg.data)
        if rpm == 0.0:
            self.pub_vel.publish(Float32(data=0.0))
            if self._mode == MODE_VELOCITY:
                self._mode = MODE_IDLE
            return
        # Velocidad activa cancela cualquier goal de posición en curso —
        # el operario tomó control manual.
        self._abort_active_goal()
        if self._state == ST_PAUSED:
            self._set_state(ST_OPERATIVO, 'velocity intent')
        self.pub_vel.publish(Float32(data=rpm))
        self._current_target_rad = self._motor_pos_rad
        self._mode = MODE_VELOCITY

    # ── Services ──────────────────────────────────────────────────────────────

    def _srv_safety(self, request, response):
        a = request.action
        Req = SafetyAction.Request
        if a == Req.ESTOP_ENGAGE:   return self._do_estop_engage(response)
        if a == Req.ESTOP_RELEASE:  return self._do_estop_release(response)
        if a == Req.ESTOP_TOGGLE:
            return (self._do_estop_release(response) if self._estop_active
                    else self._do_estop_engage(response))
        if a == Req.PLAY_TOGGLE:    return self._do_play_toggle(response)
        if a == Req.ZERO:           return self._do_zero(response)
        if a == Req.REQ_STATUS:
            # REQ_STATUS migró a /ui/intent/refresh_status (watchdog).
            # Mantener este reject explícito durante un período de transición
            # ayuda a detectar callers viejos. Eliminar cuando todos migren.
            response.accepted = False
            response.reason = 'deprecated_use_/ui/intent/refresh_status'
            return response
        response.accepted = False
        response.reason = f'unknown_action_{a}'
        return response

    def _srv_pos_incr(self, request, response):
        if self._estop_active:
            response.accepted = False
            response.reason = 'estop_active'
            response.effective_target_rad = self._current_target_rad
            return response
        self._abort_active_goal()

        cur = self._motor_pos_rad
        delta = float(request.delta_rad)
        delta_deg = math.degrees(delta)

        # Safety post-overshoot: si el motor quedó fuera del rango operacional
        # (por inercia del freno o cualquier bug residual), solo permitir delta
        # que apunte hacia el límite más cercano. Rechazar deltas "hacia afuera"
        # con evento explicativo. Una vez de vuelta en rango, todo normal.
        if cur > self._limit_pos_rad and delta > 0.0:
            response.accepted = False
            response.reason = 'over_pos_limit_no_outward'
            response.effective_target_rad = self._current_target_rad
            self._publish_event(
                f'Incremento {delta_deg:+.1f}° rechazado: motor fuera del límite '
                f'+{math.degrees(self._limit_pos_rad):.1f}° (cur={math.degrees(cur):+.1f}°), '
                f'solo se permite volver al rango')
            return response
        if cur < self._limit_neg_rad and delta < 0.0:
            response.accepted = False
            response.reason = 'over_neg_limit_no_outward'
            response.effective_target_rad = self._current_target_rad
            self._publish_event(
                f'Incremento {delta_deg:+.1f}° rechazado: motor fuera del límite '
                f'{math.degrees(self._limit_neg_rad):.1f}° (cur={math.degrees(cur):+.1f}°), '
                f'solo se permite volver al rango')
            return response

        target = self._current_target_rad + delta
        target = max(self._limit_neg_rad, min(self._limit_pos_rad, target))
        # force=True: mismo criterio que la action MoveToPosition — el D-pad es
        # un comando explícito del operario y debe poder priorizar sobre velocity
        # activo o sobre el frenado post-overshoot que puede dejar g_motor_moving=1
        # por unos pocos ticks (ver feedback_uros_setup memoria).
        self._set_position_target(target, force=True)
        self._publish_event(
            f'Incremento {delta_deg:+.1f}° → target {math.degrees(target):+.1f}°')
        response.accepted = True
        response.reason = 'ok'
        response.effective_target_rad = target
        return response

    # ── Acciones internas (state machine) ─────────────────────────────────────

    def _do_estop_engage(self, response):
        if self._estop_active:
            response.accepted = False
            response.reason = 'already_engaged'
            return response
        # Si veniamos de OPERATIVO, capturamos el target actual como saved.
        # Si veniamos de PAUSED, el saved_target ya estaba seteado por el PLAY anterior.
        if self._state == ST_OPERATIVO:
            self._saved_target_rad = self._current_target_rad
        self._set_state(ST_ESTOP, 'engage')
        self._call_esp32(self.cli_esp32_estop, SetBool.Request(data=True),
                         'set_estop(true)')
        self.pub_vel.publish(Float32(data=0.0))
        self._abort_active_goal()
        self.get_logger().warn('ESTOP engaged')
        self._publish_event('ESTOP activado')
        response.accepted = True
        response.reason = 'engaged'
        return response

    def _do_estop_release(self, response):
        if not self._estop_active:
            response.accepted = False
            response.reason = 'not_engaged'
            return response
        # Por diseño, ESTOP siempre suelta a PAUSED — el operario decide
        # explicitamente con PLAY (resume saved_target) o nuevo comando (sobreescribe).
        self._set_state(ST_PAUSED, 'release → paused')
        self._call_esp32(self.cli_esp32_estop, SetBool.Request(data=False),
                         'set_estop(false)')
        self.get_logger().info('ESTOP released (now PAUSED — PLAY o nuevo cmd para reanudar)')
        self._publish_event('ESTOP liberado — ahora PAUSED (PLAY o nuevo cmd para reanudar)')
        response.accepted = True
        response.reason = 'released_to_paused'
        return response

    def _do_play_toggle(self, response):
        if self._estop_active:
            response.accepted = False
            response.reason = 'estop_active'
            return response
        if self._state == ST_PAUSED:
            self._set_state(ST_OPERATIVO, 'PLAY resume')
            target = self._saved_target_rad
            if abs(target - self._motor_pos_rad) > 0.01:
                self._set_position_target(target)
                self._publish_event(
                    f'PLAY — reanudando a {math.degrees(target):+.1f}°')
            else:
                self._publish_event('PLAY — ya en destino')
            response.accepted = True
            response.reason = 'resumed'
        else:
            self._saved_target_rad = self._current_target_rad
            self._set_state(ST_PAUSED, 'PLAY pause')
            self._abort_active_goal()
            self.pub_vel.publish(Float32(data=0.0))
            req = Esp32SetPositionTarget.Request()
            req.target_rad = float(self._motor_pos_rad)
            req.force      = True
            self._call_esp32(self.cli_esp32_set_pos, req, 'set_pos(pause_anchor)')
            self._mode = MODE_IDLE
            self._publish_event(
                f'PAUSA — anclado en {math.degrees(self._motor_pos_rad):+.1f}° '
                f'(target previo {math.degrees(self._saved_target_rad):+.1f}°)')
            response.accepted = True
            response.reason = 'paused'
        return response

    def _do_zero(self, response):
        if self._estop_active:
            response.accepted = False
            response.reason = 'estop_active'
            return response
        self._abort_active_goal()
        self.pub_vel.publish(Float32(data=0.0))
        self._call_esp32(self.cli_esp32_zero, Trigger.Request(), 'zero_encoder')
        self._current_target_rad = 0.0
        self._mode = MODE_IDLE
        self._publish_event('ZERO — encoder reseteado a 0°')
        response.accepted = True
        response.reason = 'ok'
        return response

    # ── Action callbacks ──────────────────────────────────────────────────────

    def _goal_callback(self, goal_request):
        if self._estop_active:
            self.get_logger().warn(
                f'Goal REJECT (estop): target={goal_request.target_rad:+.3f} rad')
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def _handle_accepted(self, goal_handle):
        # Preempción: si hay un goal activo, abortarlo antes de empezar el nuevo.
        with self._goal_lock:
            prev = self._current_goal_handle
            if prev is not None and prev.is_active:
                self.get_logger().info('Preempting previous MoveToPosition goal')
                prev.abort()
            self._current_goal_handle = goal_handle
        # execute() lanza _execute_move en otro hilo (gracias a ReentrantCBGroup
        # + MultiThreadedExecutor en main()).
        goal_handle.execute()

    def _cancel_callback(self, goal_handle):
        return CancelResponse.ACCEPT

    def _execute_move(self, goal_handle):
        # Snapshot al inicio: este goal usa los tunables y limites vigentes en
        # este momento. Cambios via /system_config/changes durante la ejecucion
        # NO afectan a este goal — se aplicaran al proximo. Hot-reload soft.
        snap_lim_neg   = self._limit_neg_rad
        snap_lim_pos   = self._limit_pos_rad
        snap_tolerance = self._tunables['goal_tolerance_rad']
        snap_timeout   = self._tunables['goal_timeout_s']
        snap_feedback  = self._tunables['feedback_period_s']

        target = max(snap_lim_neg, min(snap_lim_pos,
                                       float(goal_handle.request.target_rad)))
        initial_pos = self._motor_pos_rad
        total_distance = abs(target - initial_pos)

        # Empuja al firmware con force=True: la action MoveToPosition es una orden
        # explicita del operario (HOME, slider, Go grados) que debe tener prioridad
        # sobre cualquier joystick activo o velocity en curso. Sin force=True, el
        # firmware rechaza el set_pos si g_motor_moving=1 (ej. tras pasar el limite
        # en MODE_VELOCITY) y el goal queda esperando hasta timeout.
        self._set_position_target(target, force=True)
        self.get_logger().info(
            f'Goal accepted: target={math.degrees(target):+.1f}° '
            f'(dist {math.degrees(total_distance):.1f}°)')
        self._publish_event(
            f'Movimiento iniciado: target {math.degrees(target):+.1f}° '
            f'(dist {math.degrees(total_distance):.1f}°)')

        feedback = MoveToPosition.Feedback()
        start_t = time.monotonic()
        success = False
        reason = 'unknown'

        while True:
            # Salidas anticipadas, en orden de prioridad
            if self._estop_active:
                reason = 'estop'
                self._stop_at_current()
                break
            if self._paused:
                reason = 'paused'
                # _do_play_toggle ya frenó el motor — no re-stoppear
                break
            if goal_handle.is_cancel_requested:
                reason = 'canceled'
                self._stop_at_current()
                break
            if not goal_handle.is_active:
                # Externamente abortado (preempción por nuevo goal)
                reason = 'preempted'
                break
            if time.monotonic() - start_t > snap_timeout:
                reason = 'timeout'
                self._stop_at_current()
                break

            cur = self._motor_pos_rad
            distance = abs(target - cur)

            if distance < snap_tolerance:
                success = True
                reason = 'completed'
                break

            feedback.current_pos_rad        = cur
            feedback.distance_remaining_rad = distance
            feedback.progress_pct = (
                max(0.0, min(1.0, (total_distance - distance) / total_distance))
                if total_distance > 1e-6 else 1.0
            )
            goal_handle.publish_feedback(feedback)
            time.sleep(snap_feedback)

        result = MoveToPosition.Result()
        result.success       = success
        result.reason        = reason
        result.final_pos_rad = self._motor_pos_rad
        result.elapsed_s     = time.monotonic() - start_t

        # Marcar el goal con el estado correcto. Solo si sigue activo —
        # si ya fue abortado externamente, no podemos volver a transicionar.
        if goal_handle.is_active:
            if success:
                goal_handle.succeed()
            elif reason == 'canceled':
                goal_handle.canceled()
            else:
                goal_handle.abort()

        self.get_logger().info(
            f'Goal {reason}: pos={math.degrees(result.final_pos_rad):+.1f}° '
            f'in {result.elapsed_s:.2f}s')
        self._publish_event(
            f'Movimiento {reason}: pos {math.degrees(result.final_pos_rad):+.1f}° '
            f'en {result.elapsed_s:.2f}s')
        return result

    def _abort_active_goal(self):
        """Aborta el goal MoveToPosition activo si lo hay (sin esperar)."""
        with self._goal_lock:
            gh = self._current_goal_handle
            if gh is not None and gh.is_active:
                gh.abort()

    def _stop_at_current(self):
        """Frenado suave: vel=0 + pos_target=pos_actual. No toca state machine."""
        cur = self._motor_pos_rad
        self.pub_vel.publish(Float32(data=0.0))
        req = Esp32SetPositionTarget.Request()
        req.target_rad = float(cur)
        req.force      = True
        self._call_esp32(self.cli_esp32_set_pos, req, 'set_pos(stop_anchor)')
        self._current_target_rad = cur

    # ── Helpers ───────────────────────────────────────────────────────────────

    def _set_position_target(self, target_rad: float, force: bool = False):
        """Envia set_position_target al firmware.

        force=True: el firmware resetea velocity y entra en MODO POSICION inmediato,
        sobreescribiendo cualquier joystick activo. Usar para acciones explicitas del
        operario (HOME, slider, Go grados via action MoveToPosition).

        force=False (default): el firmware rechaza si g_motor_moving=1. Usar para
        incrementos finos via D-pad (_srv_pos_incr) que asumen motor parado.

        Why: si el operario se pasa del limite en MODE_VELOCITY, motor.c hace
        s_vel_rpm=0; continue sin pasar a MODE_POSICION (g_motor_moving sigue 1).
        Una accion HOME subsecuente con force=False seria rechazada → la action
        queda esperando target que nunca aplica → timeout. force=True lo evita.
        """
        if self._state == ST_PAUSED:
            self._set_state(ST_OPERATIVO, 'new pos target')
        self._current_target_rad = target_rad
        req = Esp32SetPositionTarget.Request()
        req.target_rad = float(target_rad)
        req.force      = bool(force)
        self._call_esp32(self.cli_esp32_set_pos, req, 'set_pos')
        self._mode = MODE_POSITION

    def _build_state_msg(self) -> ControllerState:
        """Construye un snapshot ControllerState con el estado actual."""
        msg = ControllerState()
        msg.estop_active = self._estop_active
        msg.paused = self._paused
        msg.mode = self._mode
        msg.current_target_rad = self._current_target_rad
        msg.saved_target_rad = self._saved_target_rad
        msg.stamp = self.get_clock().now().to_msg()
        return msg

    def _publish_state(self):
        self.pub_state.publish(self._build_state_msg())

    def _srv_get_state(self, request, response):
        response.state = self._build_state_msg()
        return response


def main(args=None):
    rclpy.init(args=args)
    node = MotionController()
    # MultiThreadedExecutor permite que execute_callback de la action no
    # bloquee otros callbacks (services, timer de /controller_state, subs).
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
