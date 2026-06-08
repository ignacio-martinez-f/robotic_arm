#!/usr/bin/env python3
"""
system_watchdog_node.py — Supervisión y recovery del sistema NEMA V2.

Cero estado de control. Observación + alertas + recovery + STATUS pipeline.

RESPONSABILIDADES:
  1. Medición de convergencia inicial: al primer signo de vida del
     motion_controller (primer /controller_state), dispara un REQ_STATUS para
     superar el race del TL QoS de micro-ROS al arranque del agente, y
     cronometra el tiempo hasta recibir datos válidos del encoder. Reporta
     "Conexion exitosa — tiempo X.XXs" al /ui/event_log.
     NOTA: el reset del firmware al boot del sistema NO está acá — lo hace
     ~/ros2_scripts/reset_p4.sh invocado desde lanzar_nema_v2.sh ANTES de
     arrancar el agente. Esto es uniforme USB+WiFi y robusto a estado XRCE
     colgado del firmware previo.
  2. Link ping (host ↔ P4): a 1Hz publica un counter en /esp32/link_ping_req,
     el firmware lo echo-back en /esp32/link_ping_resp. Mide round-trip y
     publica el resultado (ms) en /esp32/link_ping_ms para la GUI. Si pasan
     más de LINK_PING_TIMEOUT_S sin respuesta, publica -1.0 (link DOWN).
     Transport-agnostic: funciona igual con USB serial y WiFi UDP.
  3. STATUS pipeline (intent /ui/intent/refresh_status, Trigger): cuando el
     operario pide ver el estado, el watchdog llama al firmware
     /esp32/refresh_status, espera el próximo /control_status con valores
     frescos, y emite una linea STATUS al /ui/event_log. Fallback a 1s con
     valores cacheados si el /control_status nuevo no llega (Pico colgado o
     CAN muerto).
  4. Auto-recovery por link DOWN: si link_ping_ms reporta DOWN durante más
     de LINK_DOWN_THRESHOLD_S segundos, invoca ~/ros2_scripts/reset_p4.sh con
     el transporte configurado (parameter 'transport' = usb|wifi). Guard
     interno _reset_in_progress evita disparar resets en cascada durante el
     reboot del firmware. Cooldown de RESET_COOLDOWN_S por si la recovery
     falla — permite otro intento sin requerir intervención manual.

PARÁMETROS:
  transport (str, default 'usb'): qué modo pasar a reset_p4.sh — 'usb'
    invoca DTR/RTS sobre /dev/ttyACM1 (o ttyUSB0 para S3), 'wifi' envía un
    UDP magic packet al P4. Lo setea lanzar_nema_v2.sh según la opción que
    elige el usuario en el menú de transporte.

ARQUITECTURA:
  Subs (observación pasiva):
    /controller_state     (ControllerState) — primer signo de vida del controller
    /control_status       (std_msgs/String) — estado del encoder (cache + conv)
    /esp32/link_ping_resp (std_msgs/UInt32) — echo del counter desde el P4

  Pub:
    /ui/event_log         (std_msgs/String)  — eventos visibles al operario
    /esp32/link_ping_req  (std_msgs/UInt32)  — counter periódico al P4
    /esp32/link_ping_ms   (std_msgs/Float32) — round-trip ms para la GUI

  Service client:
    /esp32/refresh_status (std_srvs/Empty)   — fuerza re-pub del firmware

  Service server:
    /ui/intent/refresh_status (std_srvs/Trigger) — operario pide ver STATUS

  Subprocess externo:
    ~/ros2_scripts/reset_p4.sh {usb|wifi}  — único path de reset del firmware
"""
import os
import subprocess
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String, UInt32, Float32
from std_srvs.srv import Trigger, Empty as EmptySrv

from my_robot_controller_v2_interfaces.msg import ControllerState, ControlStatus


# Link ping
LINK_PING_PERIOD_S  = 1.0
LINK_PING_TIMEOUT_S = 2.0

# STATUS pipeline: tiempo máximo esperando /control_status fresco tras refresh
STATUS_FRESH_TIMEOUT_S = 1.0

# Auto-recovery
LINK_DOWN_THRESHOLD_S = 2.0    # tolerancia antes de disparar reset
RESET_COOLDOWN_S      = 15.0   # tiempo máximo esperando recovery post-reset

# Path del script de reset (único path autorizado para resetear el firmware)
RESET_SCRIPT = os.path.expanduser('~/ros2_scripts/reset_p4.sh')


class SystemWatchdog(Node):

    def __init__(self):
        super().__init__('system_watchdog')

        # Parameter: transporte activo (lo setea el launch file desde el
        # menú de lanzar_nema_v2.sh). 'usb' o 'wifi'.
        self.declare_parameter('transport', 'usb')
        self._transport = self.get_parameter(
            'transport').get_parameter_value().string_value
        if self._transport not in ('usb', 'wifi'):
            self.get_logger().warn(
                f"transport '{self._transport}' inválido — usando 'usb'")
            self._transport = 'usb'

        # Subs de observación
        self.create_subscription(ControllerState, 'controller_state',
                                 self._on_controller_state, 10)
        self.create_subscription(ControlStatus, 'control_status',
                                 self._on_control_status, 10)

        # Bus de eventos al operario
        self.pub_event_log = self.create_publisher(String, 'ui/event_log', 10)

        # Client al firmware para forzar refresh del /control_status
        self.cli_esp32_refresh = self.create_client(EmptySrv, 'esp32/refresh_status')

        # Service: operario pide ver el STATUS (intent semántico)
        self.create_service(Trigger, 'ui/intent/refresh_status',
                            self._srv_refresh_status)

        # Estado de sincronización inicial
        self._sync_sent      = False
        self._sync_t0        = 0.0
        self._sync_completed = False

        # Cache del encoder (parseado de /control_status) para componer STATUS
        self._enc_connected = False
        self._enc_agc       = 0
        self._enc_mag       = 0
        self._enc_flags     = 0

        # Pipeline STATUS
        self._status_event_pending = False
        self._status_event_timeout_timer = None

        # Link ping + auto-recovery
        self.pub_ping_req  = self.create_publisher(UInt32,  'esp32/link_ping_req',  10)
        self.pub_ping_ms   = self.create_publisher(Float32, 'esp32/link_ping_ms',   10)
        self.create_subscription(UInt32, 'esp32/link_ping_resp',
                                 self._on_ping_resp, 10)
        self._ping_counter      = 0
        self._ping_pending      = {}
        self._link_down_since   = None      # monotonic desde cuando está DOWN
        self._link_down_notified = False    # evento "Link perdido" ya emitido
        self._reset_in_progress = False     # guard durante reboot del firmware
        self._reset_attempt     = 0         # contador de intentos de reconexión
        self._reset_t0          = 0.0       # cuando se disparó el último reset
        self._reset_cooldown_timer = None
        self.create_timer(LINK_PING_PERIOD_S, self._tick_ping)

        self.get_logger().info(
            f'system_watchdog listo — transport={self._transport}, '
            f'reset script={RESET_SCRIPT}')

    def _publish_event(self, text: str):
        self.pub_event_log.publish(String(data=text))

    def _compose_status_line(self) -> str:
        """Compone la linea rica STATUS — Motor:X Enc:Y Iman:Z AGC=N.
        Motor=OK se infiere de que el link está vivo (la inversa de DOWN)."""
        f = self._enc_flags
        md, mh, ml = bool(f & 0x04), bool(f & 0x02), bool(f & 0x01)
        if md and not ml and not mh:
            mag_str = 'OK'
        elif ml:
            mag_str = 'muy debil'
        elif mh:
            mag_str = 'muy fuerte'
        else:
            mag_str = 'no detectado'
        enc_str = 'OK' if self._enc_connected else 'desconectado'
        mot_str = 'OK' if not self._reset_in_progress else 'resetando'
        return (f'STATUS — Motor:{mot_str}  Enc:{enc_str}  '
                f'Iman:{mag_str}  AGC={self._enc_agc}')

    # ── Tarea 1: sync inicial (REQ_STATUS) al primer /controller_state ───────

    def _on_controller_state(self, msg: ControllerState):
        if not self._sync_sent and self.cli_esp32_refresh.service_is_ready():
            self._sync_sent = True
            self._sync_t0 = time.monotonic()
            self._publish_event('Sincronizando con el firmware...')
            self._do_req_status()

    # ── Tarea 2: cache encoder + convergencia + STATUS pending ───────────────

    def _on_control_status(self, msg: ControlStatus):
        # Esquema multi-eje: indice 0 = J1 (banco single-axis)
        # cast a tipos nativos (los arrays rosidl son numpy: bool_/uint8/uint16)
        self._enc_connected = bool(msg.encoder_connected[0])
        self._enc_agc       = int(msg.agc[0])
        self._enc_mag       = int(msg.mag[0])
        self._enc_flags     = int(msg.mag_flags[0])
        # Fase 7 (placeholder): msg.alarm, msg.alarm_source, msg.estop_physical, msg.tilt_deg

        # Convergencia inicial
        if (self._sync_sent and not self._sync_completed
                and self._enc_connected):
            self._sync_completed = True
            elapsed = time.monotonic() - self._sync_t0
            self._publish_event(
                f'Conexion exitosa — tiempo {elapsed:.2f}s')

        # Pipeline STATUS: caches frescos → emitir
        if self._status_event_pending:
            self._status_event_pending = False
            if self._status_event_timeout_timer is not None:
                self._status_event_timeout_timer.cancel()
                self._status_event_timeout_timer = None
            self._publish_event(self._compose_status_line())

    # ── Tarea 3: link ping + auto-recovery por DOWN >5s ──────────────────────

    def _tick_ping(self):
        """Emite un counter y limpia pendientes vencidos. Detecta link DOWN
        sostenido y dispara auto-recovery vía reset_p4.sh."""
        now = time.monotonic()
        stale = [n for n, t in self._ping_pending.items()
                 if (now - t) > LINK_PING_TIMEOUT_S]
        if stale:
            for n in stale:
                del self._ping_pending[n]
            self.pub_ping_ms.publish(Float32(data=-1.0))
            # Auto-recovery: si llevamos >LINK_DOWN_THRESHOLD_S DOWN y no
            # estamos ya en recovery, disparar reset.
            if not self._reset_in_progress:
                if self._link_down_since is None:
                    self._link_down_since = now
                    if not self._link_down_notified:
                        self._link_down_notified = True
                        self._publish_event(
                            f'Link perdido — monitoreando '
                            f'{LINK_DOWN_THRESHOLD_S:.0f}s antes de reconectar...')
                elif (now - self._link_down_since) > LINK_DOWN_THRESHOLD_S:
                    self._link_down_since = None
                    self._trigger_auto_reset()

        # Enviar nuevo req
        self._ping_counter = (self._ping_counter + 1) & 0xFFFFFFFF
        self._ping_pending[self._ping_counter] = now
        self.pub_ping_req.publish(UInt32(data=self._ping_counter))

    def _on_ping_resp(self, msg: UInt32):
        t_sent = self._ping_pending.pop(msg.data, None)
        if t_sent is None:
            return
        dt_ms = (time.monotonic() - t_sent) * 1000.0
        self.pub_ping_ms.publish(Float32(data=dt_ms))
        # Link recuperado: limpiar estado de auto-recovery + notificar
        self._link_down_since = None
        if self._link_down_notified:
            self._link_down_notified = False
            if not self._reset_in_progress:
                # Recuperó solo (sin haber disparado reset)
                self._publish_event('Link recuperado')
        if self._reset_in_progress:
            self._reset_in_progress = False
            if self._reset_cooldown_timer is not None:
                self._reset_cooldown_timer.cancel()
                self._reset_cooldown_timer = None
            recovery_s = time.monotonic() - self._reset_t0
            self._publish_event(
                f'Link recuperado tras reset #{self._reset_attempt} '
                f'({recovery_s:.1f}s)')

    def _trigger_auto_reset(self):
        """Invoca reset_p4.sh con el transporte configurado. No bloquea."""
        self._reset_in_progress = True
        self._reset_attempt += 1
        self._reset_t0 = time.monotonic()
        self._sync_sent      = False   # rearmar sync inicial post-recovery
        self._sync_completed = False
        self._publish_event(
            f'Reconexion automatica #{self._reset_attempt} '
            f'(reset_p4.sh {self._transport})')
        self.get_logger().warn(
            f'Auto-recovery #{self._reset_attempt}: '
            f'invocando {RESET_SCRIPT} {self._transport}')
        try:
            subprocess.Popen([RESET_SCRIPT, self._transport],
                             stdout=subprocess.DEVNULL,
                             stderr=subprocess.DEVNULL)
        except FileNotFoundError:
            self.get_logger().error(
                f'reset_p4.sh no encontrado en {RESET_SCRIPT}')
            self._publish_event(
                f'ERROR: reset_p4.sh no encontrado — aborto reconexion')
            self._reset_in_progress = False
            return
        # Cooldown: si en RESET_COOLDOWN_S el link no se recuperó, permitir
        # otro intento (degradación, no bloqueo permanente).
        if self._reset_cooldown_timer is not None:
            self._reset_cooldown_timer.cancel()
        self._reset_cooldown_timer = self.create_timer(
            RESET_COOLDOWN_S, self._clear_reset_in_progress)

    def _clear_reset_in_progress(self):
        if self._reset_cooldown_timer is not None:
            self._reset_cooldown_timer.cancel()
            self._reset_cooldown_timer = None
        if self._reset_in_progress:
            self._reset_in_progress = False
            self._publish_event(
                f'Reconexion #{self._reset_attempt} sin exito '
                f'tras {RESET_COOLDOWN_S:.0f}s — proximo intento si link sigue DOWN')

    # ── Tarea 4: STATUS pipeline (intent del operario) ───────────────────────

    def _srv_refresh_status(self, request, response):
        self._do_req_status()
        response.success = True
        response.message = 'requested'
        return response

    def _do_req_status(self):
        if self.cli_esp32_refresh.service_is_ready():
            self.cli_esp32_refresh.call_async(EmptySrv.Request())
        self._status_event_pending = True
        if self._status_event_timeout_timer is not None:
            self._status_event_timeout_timer.cancel()
        self._status_event_timeout_timer = self.create_timer(
            STATUS_FRESH_TIMEOUT_S, self._status_event_timeout_cb)

    def _status_event_timeout_cb(self):
        if self._status_event_timeout_timer is not None:
            self._status_event_timeout_timer.cancel()
            self._status_event_timeout_timer = None
        if self._status_event_pending:
            self._status_event_pending = False
            self._publish_event(
                self._compose_status_line() + ' [cached, sin refresh]')


def main(args=None):
    rclpy.init(args=args)
    node = SystemWatchdog()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
