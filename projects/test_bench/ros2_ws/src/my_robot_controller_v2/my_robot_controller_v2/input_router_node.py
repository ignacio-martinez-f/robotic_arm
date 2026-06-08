#!/usr/bin/env python3
"""
input_router_node.py — Adaptador hardware → semántica para el NEMA twin V2.

[V2] Único nodo encargado de decodificar el mando físico (/joy) y traducirlo
a intents semánticas. Soporta múltiples perfiles de mando — la elección del
perfil activo se hace al arrancar vía parámetro ROS:

    ros2 run my_robot_controller_v2 input_router \\
         --ros-args -p mando_profile:=xbox_arthos

Si quieres usar un mando distinto, añade un nuevo MandoProfile a
MANDO_PROFILES más abajo y selecciónalo con el parámetro.

ARQUITECTURA:
  Subs:
    /joy              (sensor_msgs/Joy)              entrada física
    /controller_state (ControllerState)              feedback de estado
  Pubs:
    /ui/intent/velocity (Float32, RPM con signo)     stream del eje X
  Service clients:
    /ui/intent/safety         (SafetyAction)         ESTOP/PLAY/ZERO
    /ui/intent/pos_incr       (PositionIncrement)    D-pad horizontal ±15°
    /ui/intent/refresh_status (Trigger)              Btn A → pedir STATUS al watchdog
  Action clients:
    /ui/intent/move_to_position (MoveToPosition)     botón HOME → target=0
"""

import math
import time
from dataclasses import dataclass
from typing import Tuple, Dict

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from sensor_msgs.msg import Joy
from std_msgs.msg import Float32
from std_srvs.srv import Trigger
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy

from my_robot_controller_v2_interfaces.msg import ControllerState, RouterProfile
from my_robot_controller_v2_interfaces.srv import GetRouterProfile as GetRouterProfileSrv
from my_robot_controller_v2_interfaces.srv import (
    SafetyAction, PositionIncrement,
)
from my_robot_controller_v2_interfaces.action import MoveToPosition

TICK_HZ = 100.0

# Debounce software por boton — bloquea ediciones repetidas en ventana corta.
# Soluciona dobles disparos por bounce hardware o eventos duplicados de BT.
# 250 ms es suficiente para humanos y bloquea cualquier rebote tipico (<50 ms).
BTN_DEBOUNCE_S = 0.25


# ═════════════════════════════════════════════════════════════════════════════
# PERFIL DE MANDO
# ═════════════════════════════════════════════════════════════════════════════

@dataclass(frozen=True)
class MandoProfile:
    """Mapeo y tuning de un mando concreto.

    Para añadir un mando nuevo:
      1. Lanza joy_node y mira los índices con `ros2 topic echo /joy`.
      2. Copia el bloque de xbox_arthos en MANDO_PROFILES, renombra y ajusta.
      3. Lanza el router con `-p mando_profile:=tu_perfil`.
    """
    name: str
    description: str

    # ── Mapeo de ejes ────────────────────────────────────────────────────────
    axis_vel_x: int            # eje principal: stick que mueve velocidad
    axis_vel_x_invert: bool    # True si "derecha física" = axes[i] negativo
    axis_fine_x: int           # eje secundario: D-pad o gatillo para incrementos
    axis_fine_x_invert: bool

    # ── Mapeo de botones ─────────────────────────────────────────────────────
    btn_estop:  int            # toggle ESTOP (mayor prioridad, no se bloquea)
    btn_home:   int            # action MoveToPosition(target=0)
    btn_play:   int            # toggle PLAY/PAUSE
    btn_zero:   int            # service ZERO (re-cero del encoder)
    btn_status: int            # service REQ_STATUS

    # ── Tuning velocidad ─────────────────────────────────────────────────────
    deadzone: float            # |joy_x| ≤ esto → no se publica vel
    velocity_zones: Tuple[Tuple[float, float], ...]
                              # ((threshold_abs, rpm), ...) ordenado ascendente

    # ── Tuning control fino (D-pad) ─────────────────────────────────────────
    fine_step_deg: float       # grados por pulso del D-pad
    fine_hold_s:   float       # tiempo sostenido antes de auto-repeat
    fine_repeat_s: float       # intervalo entre auto-repeats

    # ── Conexión ─────────────────────────────────────────────────────────────
    joy_timeout_s: float       # sin /joy más de esto → "mando desconectado"
    joy_stale_s:   float       # frame más viejo que esto → stick tratado como centro


MANDO_PROFILES: Dict[str, MandoProfile] = {
    # ─────────────────────────────────────────────────────────────────────────
    # Mando Xbox/8BitDo bluetooth — el que se usa actualmente en Arthos-VI/IX.
    # Validado contra el mando físico del proyecto. Ver memoria reference_mando.
    # ─────────────────────────────────────────────────────────────────────────
    'xbox_arthos': MandoProfile(
        name='xbox_arthos',
        description='Mando Xbox/8BitDo BT del proyecto (mapping validado)',
        axis_vel_x=0,
        axis_vel_x_invert=True,    # stick derecha → axes[0] negativo
        axis_fine_x=6,
        axis_fine_x_invert=True,
        btn_estop=1,    # B
        btn_home=15,    # HOME (Guide)
        btn_play=11,    # Start
        btn_zero=4,     # Y
        btn_status=0,   # A
        deadzone=0.30,
        velocity_zones=(
            (0.42, 10),   # Z1 — mínima
            (0.53, 20),   # Z2
            (0.65, 35),   # Z3
            (0.77, 45),   # Z4
            (0.88, 53),   # Z5
            (1.01, 60),   # Z6 — máxima
        ),
        fine_step_deg=15.0,
        fine_hold_s=0.40,
        fine_repeat_s=0.30,
        joy_timeout_s=1.0,
        joy_stale_s=0.15,
    ),

    # ─────────────────────────────────────────────────────────────────────────
    # Plantilla — descomentar y ajustar cuando se conecte un mando nuevo.
    # Los índices son ejemplos típicos para Logitech F710 en modo XInput; NO
    # validados aún en Arthos. Capturar con `ros2 topic echo /joy` antes de fiar.
    # ─────────────────────────────────────────────────────────────────────────
    # 'logitech_f710_xinput': MandoProfile(
    #     name='logitech_f710_xinput',
    #     description='Logitech F710 (XInput, switch en X) — INDICES POR VALIDAR',
    #     axis_vel_x=0, axis_vel_x_invert=False,
    #     axis_fine_x=4, axis_fine_x_invert=False,
    #     btn_estop=1, btn_home=8, btn_play=9, btn_zero=3, btn_status=0,
    #     deadzone=0.20,
    #     velocity_zones=(
    #         (0.30, 10), (0.45, 20), (0.60, 35),
    #         (0.75, 45), (0.88, 53), (1.01, 60),
    #     ),
    #     fine_step_deg=15.0, fine_hold_s=0.40, fine_repeat_s=0.30,
    #     joy_timeout_s=1.0, joy_stale_s=0.15,
    # ),
}


# ═════════════════════════════════════════════════════════════════════════════
# Nodo
# ═════════════════════════════════════════════════════════════════════════════

class InputRouter(Node):

    def __init__(self):
        super().__init__('input_router')

        # ── Selección de perfil vía parámetro ROS ────────────────────────────
        # Cambiar en runtime no soportado — reiniciar el nodo con otro -p mando_profile:=...
        profile_name = self.declare_parameter('mando_profile', 'xbox_arthos').value
        if profile_name not in MANDO_PROFILES:
            self.get_logger().error(
                f'Perfil "{profile_name}" no existe. '
                f'Disponibles: {list(MANDO_PROFILES.keys())}. '
                f'Usando xbox_arthos por defecto.')
            profile_name = 'xbox_arthos'
        self.p = MANDO_PROFILES[profile_name]

        # ── Estado mando (cache de /joy) ─────────────────────────────────────
        self.joy_x         = 0.0
        self.dpad_x        = 0.0
        self.home_btn      = 0
        self.b_btn         = 0
        self.y_btn         = 0
        self.a_btn         = 0
        self.play_btn      = 0
        self.joy_connected = False
        self.joy_last_seen = 0.0

        # ── Estado controller (cache) ────────────────────────────────────────
        self.ctrl_estop_active = False
        self.ctrl_paused       = False
        self.ctrl_connected    = False

        # ── Estado interno del router ────────────────────────────────────────
        self._joy_armed      = False
        self._was_joy_active = False

        self._prev_b_btn    = 0
        self._prev_home_btn = 0
        self._prev_play_btn = 0
        self._prev_y_btn    = 0
        self._prev_a_btn    = 0

        self._fine_dpad = {'prev': 0.0, 'press_t': 0.0, 'last_t': 0.0}

        # Cooldown por boton — last fire timestamp, para debounce
        self._btn_last_fire = {'b': 0.0, 'home': 0.0, 'play': 0.0, 'y': 0.0, 'a': 0.0}

        # ── Subs ─────────────────────────────────────────────────────────────
        self.create_subscription(Joy, 'joy', self._joy_cb, 10)
        self.create_subscription(ControllerState, 'controller_state',
                                 self._ctrl_cb, 10)

        # ── Pub / clients ────────────────────────────────────────────────────
        self.vel_intent_pub = self.create_publisher(Float32,
                                                     'ui/intent/velocity', 10)


        # Publicacion latched del perfil activo — permite que la GUI sepa qué
        # zonas / deadzone usar para sus indicadores aunque arranque despues
        # del router. TRANSIENT_LOCAL + RELIABLE = el ultimo sample se entrega
        # a subscriptores nuevos.
        qos_latched = QoSProfile(depth=1,
                                 durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                 reliability=ReliabilityPolicy.RELIABLE)
        self.profile_pub = self.create_publisher(RouterProfile,
                                                 'input_router/active_profile',
                                                 qos_latched)
        self.cli_safety   = self.create_client(SafetyAction,      'ui/intent/safety')
        self.cli_pos_incr = self.create_client(PositionIncrement, 'ui/intent/pos_incr')
        self.cli_refresh  = self.create_client(Trigger,           'ui/intent/refresh_status')
        self.cli_move     = ActionClient(self, MoveToPosition,    'ui/intent/move_to_position')

        # ── Service complementario: pull-on-demand del perfil activo ─────────
        # Sirve fundamentalmente para debug y scripts; el topic latched
        # /input_router/active_profile sigue siendo la via primaria.
        self.create_service(GetRouterProfileSrv,
                            'input_router/get_profile',
                            self._srv_get_profile)

        # ── Loop 100Hz ───────────────────────────────────────────────────────
        self.create_timer(1.0 / TICK_HZ, self._tick)

        self._publish_active_profile()
        self.get_logger().info(
            f'input_router listo — perfil "{self.p.name}" ({self.p.description})')

    # ── Callbacks ─────────────────────────────────────────────────────────────

    def _joy_cb(self, msg: Joy):
        p = self.p
        self.joy_connected = True
        self.joy_last_seen = time.monotonic()

        sx = -1.0 if p.axis_vel_x_invert  else 1.0
        sd = -1.0 if p.axis_fine_x_invert else 1.0
        if len(msg.axes) > p.axis_vel_x:
            self.joy_x  = sx * msg.axes[p.axis_vel_x]
        if len(msg.axes) > p.axis_fine_x:
            self.dpad_x = sd * msg.axes[p.axis_fine_x]

        self.home_btn = msg.buttons[p.btn_home]   if len(msg.buttons) > p.btn_home   else 0
        self.b_btn    = msg.buttons[p.btn_estop]  if len(msg.buttons) > p.btn_estop  else 0
        self.y_btn    = msg.buttons[p.btn_zero]   if len(msg.buttons) > p.btn_zero   else 0
        self.a_btn    = msg.buttons[p.btn_status] if len(msg.buttons) > p.btn_status else 0
        self.play_btn = msg.buttons[p.btn_play]   if len(msg.buttons) > p.btn_play   else 0

    def _ctrl_cb(self, msg: ControllerState):
        self.ctrl_connected    = True
        self.ctrl_estop_active = msg.estop_active
        self.ctrl_paused       = msg.paused

    # ── Helpers de decodificación (usan el perfil) ───────────────────────────

    def _joy_to_vel(self, joy_x: float) -> float:
        abs_x = abs(joy_x)
        sign  = 1.0 if joy_x > 0 else -1.0
        for thresh, vel in self.p.velocity_zones:
            if abs_x < thresh:
                return sign * vel
        return sign * self.p.velocity_zones[-1][1]

    # ── Emisores de intents ───────────────────────────────────────────────────

    def _publish_velocity(self, rpm: float):
        self.vel_intent_pub.publish(Float32(data=float(rpm)))

    def _call_safety(self, action_code: int):
        if not self.cli_safety.service_is_ready():
            return
        req = SafetyAction.Request(action=int(action_code))
        future = self.cli_safety.call_async(req)
        future.add_done_callback(lambda f: self._log_safety_response(f, action_code))

    def _call_refresh_status(self):
        if not self.cli_refresh.service_is_ready():
            return
        self.cli_refresh.call_async(Trigger.Request())

    def _log_safety_response(self, future, action_code):
        try:
            resp = future.result()
            tag = 'OK' if resp.accepted else 'RECHAZADA'
            self.get_logger().info(
                f'  ↳ safety action={action_code} {tag}: {resp.reason}')
        except Exception as e:
            self.get_logger().error(f'safety action={action_code} excepción: {e}')

    def _send_increment(self, sign: float):
        if not self.cli_pos_incr.service_is_ready():
            return
        req = PositionIncrement.Request(
            delta_rad=sign * math.radians(self.p.fine_step_deg))
        future = self.cli_pos_incr.call_async(req)
        future.add_done_callback(lambda f: self._log_incr_response(f, sign))

    def _log_incr_response(self, future, sign):
        try:
            resp = future.result()
            tag = 'OK' if resp.accepted else 'RECHAZADO'
            self.get_logger().info(
                f'  ↳ pos_incr (sign={sign:+.0f}) {tag}: {resp.reason}')
        except Exception as e:
            self.get_logger().error(f'pos_incr excepción: {e}')

    def _send_home(self):
        if not self.cli_move.server_is_ready():
            self.get_logger().warn('action server no disponible — HOME ignorado')
            return
        goal = MoveToPosition.Goal(target_rad=0.0)
        send_future = self.cli_move.send_goal_async(goal)
        send_future.add_done_callback(self._on_home_response)

    def _on_home_response(self, send_future):
        try:
            gh = send_future.result()
        except Exception as e:
            self.get_logger().error(f'HOME send_goal excepción: {e}')
            return
        if not gh.accepted:
            self.get_logger().warn('HOME goal rechazado por el controller')

    def _btn_can_fire(self, key: str, now: float) -> bool:
        """True si han pasado >= BTN_DEBOUNCE_S desde el ultimo disparo de este boton."""
        if now - self._btn_last_fire[key] < BTN_DEBOUNCE_S:
            return False
        self._btn_last_fire[key] = now
        return True

    def _disarm_joystick(self):
        self._joy_armed      = False
        self._was_joy_active = False
        self._fine_dpad['press_t'] = 0.0
        self._fine_dpad['last_t']  = 0.0

    # ── Tick principal 100Hz ─────────────────────────────────────────────────

    def _tick(self):
        p = self.p
        now = time.monotonic()

        # Timeout joystick
        if self.joy_connected and (now - self.joy_last_seen > p.joy_timeout_s):
            self.joy_connected = False
            self.joy_x = self.dpad_x = 0.0
            self._joy_armed = False
            if not self.ctrl_estop_active:
                self._publish_velocity(0.0)
            self.get_logger().info('Mando desconectado — vel=0 enviado')

        # Armar joystick (centrar antes de operar)
        if self.joy_connected and not self._joy_armed and not self.ctrl_estop_active:
            if abs(self.joy_x) <= p.deadzone:
                self._joy_armed = True
                self.get_logger().info('Joystick armado')

        # ── Botón ESTOP — máxima prioridad ───────────────────────────────────
        # Los eventos visibles al usuario los publica el motion_controller cuando
        # ejecuta la accion correspondiente — asi GUI y mando son indistinguibles.
        # Aqui solo logueamos a consola para depuracion.
        if self.b_btn and not self._prev_b_btn and self._btn_can_fire('b', now):
            self.get_logger().info('Btn B → ESTOP_TOGGLE')
            self._call_safety(SafetyAction.Request.ESTOP_TOGGLE)
        self._prev_b_btn = self.b_btn

        if not self.ctrl_estop_active:
            if self.home_btn and not self._prev_home_btn and self._btn_can_fire('home', now):
                self.get_logger().info('Btn HOME → MoveToPosition(0)')
                self._send_home()
                self._disarm_joystick()
            if self.play_btn and not self._prev_play_btn and self._btn_can_fire('play', now):
                self.get_logger().info('Btn PLAY → PLAY_TOGGLE')
                self._call_safety(SafetyAction.Request.PLAY_TOGGLE)
            if self.y_btn and not self._prev_y_btn and self._btn_can_fire('y', now):
                self.get_logger().info('Btn Y → ZERO')
                self._call_safety(SafetyAction.Request.ZERO)
            if self.a_btn and not self._prev_a_btn and self._btn_can_fire('a', now):
                self.get_logger().info('Btn A → refresh_status (watchdog)')
                self._call_refresh_status()
            self._prev_home_btn = self.home_btn
            self._prev_play_btn = self.play_btn
            self._prev_y_btn    = self.y_btn
            self._prev_a_btn    = self.a_btn

            # ── Joystick → /ui/intent/velocity ───────────────────────────────
            joy_fresh  = (now - self.joy_last_seen) < p.joy_stale_s
            joy_active = (self._joy_armed and joy_fresh
                          and abs(self.joy_x) > p.deadzone)
            if joy_active:
                self._publish_velocity(self._joy_to_vel(self.joy_x))
            elif self._was_joy_active:
                self._publish_velocity(0.0)
            self._was_joy_active = joy_active

            # ── D-Pad → /ui/intent/pos_incr (solo si stick suelto) ───────────
            if not joy_active and not self.ctrl_paused:
                self._tick_fine_dpad(now)
        else:
            self._prev_home_btn = self.home_btn
            self._prev_play_btn = self.play_btn
            self._prev_y_btn    = self.y_btn
            self._prev_a_btn    = self.a_btn
            self._was_joy_active = False

    def _tick_fine_dpad(self, now: float):
        p = self.p
        f = self._fine_dpad
        d = self.dpad_x
        if d != 0.0 and f['prev'] == 0.0:
            self._send_increment(math.copysign(1.0, d))
            f['press_t'] = now
            f['last_t']  = now
        elif d != 0.0:
            if now - f['press_t'] > p.fine_hold_s and now - f['last_t'] > p.fine_repeat_s:
                self._send_increment(math.copysign(1.0, d))
                f['last_t'] = now
        f['prev'] = d


    def _build_profile_msg(self) -> RouterProfile:
        """Construye un RouterProfile a partir del perfil activo."""
        msg = RouterProfile()
        msg.name             = self.p.name
        msg.description      = self.p.description
        msg.deadzone         = float(self.p.deadzone)
        msg.zone_thresholds  = [float(t) for t, _ in self.p.velocity_zones]
        msg.zone_rpms        = [float(r) for _, r in self.p.velocity_zones]
        return msg

    def _publish_active_profile(self):
        """Publica el perfil activo en topic latched. Llamar al inicio y tras reload."""
        self.profile_pub.publish(self._build_profile_msg())

    def _srv_get_profile(self, request, response):
        response.profile = self._build_profile_msg()
        return response


def main(args=None):
    rclpy.init(args=args)
    node = InputRouter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
