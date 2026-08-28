#!/usr/bin/env python3
"""Meta y ruta: MOVE/AUTO se reportan solos, y pause/stop cortan el movimiento.

El simulador para EN SECO a proposito. La rampa de desaceleracion es del driver
-- en el brazo real, del firmware y su reloj de reproduccion -- y construirla
aqui seria codigo que solo corre en simulacion, en el nodo cuyo proposito es ser
el mismo en ambos. Asi que esto NO comprueba que haya rampa: comprueba que la
orden llegue y el brazo se detenga pronto.
"""
import sys
import time
import threading

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, HistoryPolicy

from sensor_msgs.msg import JointState
from sim_interfaces.msg import SystemState
from sim_interfaces.srv import SetPlayback
from sim_interfaces.action import MoveToPosition, ExecuteRoute

NAMES = {0: "IDLE", 1: "JOG", 2: "MOVE", 3: "AUTO", 4: "ESTOP", 5: "ALARM", 6: "TEACH"}
ok_count = 0
fail_count = 0


def check(label, got, want):
    global ok_count, fail_count
    good = got == want
    if good:
        ok_count += 1
    else:
        fail_count += 1
    print(f"  [{'OK ' if good else 'FALLA'}] {label}: {got}"
          + ("" if good else f"  (esperado {want})"))


class T(Node):
    def __init__(self):
        super().__init__("test_pause")
        q = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL,
                       history=HistoryPolicy.KEEP_LAST)
        self.st = None
        self.seen = []
        self.vel = []                       # (t, |v| maxima) muestreada continuamente
        self.create_subscription(SystemState, "/system_state", self._on_state, q)
        self.create_subscription(JointState, "/joint_states", self._on_joints, 10)
        self.pb = self.create_client(SetPlayback, "/motion_controller/set_playback")
        self.move = ActionClient(self, MoveToPosition, "/move_to_position")
        self.route = ActionClient(self, ExecuteRoute, "/execute_route")

    def _on_state(self, m):
        self.st = m
        if not self.seen or self.seen[-1] != m.mode:
            self.seen.append(m.mode)

    def _on_joints(self, m):
        if m.velocity:
            self.vel.append((time.monotonic(), max(abs(v) for v in m.velocity)))
            if len(self.vel) > 4000:
                del self.vel[:2000]

    def playback(self, cmd):
        r = SetPlayback.Request()
        r.command = cmd
        f = self.pb.call_async(r)
        t0 = time.monotonic()
        while not f.done() and time.monotonic() - t0 < 5:
            time.sleep(0.02)
        return f.result()

    def trail(self):
        return " -> ".join(NAMES.get(m, str(m)) for m in self.seen)

    def ramp_after(self, t_press):
        """Perfil de velocidad tras la pulsacion. Se imprime como registro de
        COMO para el simulador, no como criterio: la forma de la caida es cosa
        del driver."""
        return [(round(t - t_press, 3), round(v, 3))
                for t, v in self.vel if t_press <= t <= t_press + 1.2]


def main():
    rclpy.init()
    n = T()
    threading.Thread(target=rclpy.spin, args=(n,), daemon=True).start()

    t0 = time.time()
    while n.st is None and time.time() - t0 < 10:
        time.sleep(0.2)
    if n.st is None or not n.move.wait_for_server(timeout_sec=15.0):
        print("el sistema no responde")
        return 1
    n.pb.wait_for_service(timeout_sec=5.0)

    print("\n=== 5. Meta: entra en MOVE y vuelve a IDLE al terminar ===")
    n.seen = [n.st.mode]
    g = MoveToPosition.Goal()
    g.target_type = MoveToPosition.Goal.TARGET_JOINTS
    g.joint_positions = [0.5, 0.3, 0.4, 0.0, 0.3, 0.0]
    n.move.send_goal_async(g)
    saw = False
    t1 = time.time()
    while time.time() - t1 < 40:
        if n.st.mode == SystemState.MODE_MOVE:
            saw = True
        if saw and n.st.mode == SystemState.MODE_IDLE:
            break
        time.sleep(0.05)
    check("paso por MOVE", saw, True)
    check("termino en IDLE", NAMES[n.st.mode], "IDLE")
    print(f"         transiciones: {n.trail()}")

    print("\n=== 6. Meta + PAUSE a media trayectoria, luego PLAY ===")
    n.seen = [n.st.mode]
    g2 = MoveToPosition.Goal()
    g2.target_type = MoveToPosition.Goal.TARGET_JOINTS
    g2.joint_positions = [-1.2, 0.5, 0.6, 0.0, 0.5, 0.0]
    n.move.send_goal_async(g2)
    # Esperar a que el brazo este realmente en movimiento antes de pausar.
    t1 = time.time()
    while time.time() - t1 < 20:
        if n.vel and n.vel[-1][1] > 0.25:
            break
        time.sleep(0.02)
    v_antes = n.vel[-1][1] if n.vel else 0.0
    print(f"         velocidad antes de pausar: {v_antes:.3f} rad/s")
    t_press = time.monotonic()
    r = n.playback(SetPlayback.Request.CMD_PAUSE)
    check("pause aceptado", r.success if r else None, True)
    time.sleep(1.5)
    v_despues = n.vel[-1][1] if n.vel else 99.0
    check("el brazo quedo detenido", v_despues < 0.02, True)
    check("sigue en MOVE tras pausar", NAMES[n.st.mode], "MOVE")
    prof = n.ramp_after(t_press)
    print("         perfil tras pause (t, |v| max): "
          + "  ".join(f"{t}:{v}" for t, v in prof[::5][:10]))
    parado = next((t for t, v in prof if v < 0.02), None)
    print(f"         quedo quieto a los {parado} s")
    check("se detuvo en menos de 0.5 s", parado is not None and parado < 0.5, True)

    r = n.playback(SetPlayback.Request.CMD_PLAY)
    check("play aceptado", r.success if r else None, True)
    t1 = time.time()
    while n.st.mode != SystemState.MODE_IDLE and time.time() - t1 < 40:
        time.sleep(0.05)
    check("la meta termino tras reanudar", NAMES[n.st.mode], "IDLE")
    print(f"         transiciones: {n.trail()}")

    print("\n=== 7. Ruta + STOP a media ejecucion ===")
    if not n.route.wait_for_server(timeout_sec=10.0):
        print("  execute_route no responde")
        return 1
    n.seen = [n.st.mode]
    gr = ExecuteRoute.Goal()
    gr.route_name = "demo"
    n.route.send_goal_async(gr)
    t1 = time.time()
    saw_auto = False
    while time.time() - t1 < 25:
        if n.st.mode == SystemState.MODE_AUTO:
            saw_auto = True
        if saw_auto and n.vel and n.vel[-1][1] > 0.25:
            break
        time.sleep(0.02)
    check("paso por AUTO", saw_auto, True)
    v_antes = n.vel[-1][1] if n.vel else 0.0
    print(f"         velocidad antes de parar: {v_antes:.3f} rad/s")
    t_press = time.monotonic()
    r = n.playback(SetPlayback.Request.CMD_STOP)
    check("stop aceptado", r.success if r else None, True)
    t1 = time.time()
    while n.st.mode != SystemState.MODE_IDLE and time.time() - t1 < 15:
        time.sleep(0.05)
    dt = time.time() - t1
    check("stop libera y vuelve a IDLE", NAMES[n.st.mode], "IDLE")
    print(f"         tardo {dt:.2f} s en volver a IDLE")
    # Que acabe VOLVIENDO a IDLE no basta: una ruta que ignora el stop tambien
    # acaba, al quedarse sin puntos. Lo que se comprueba es que pare pronto.
    check("stop surtio efecto de inmediato (<2 s)", dt < 2.0, True)
    prof_stop = n.ramp_after(t_press)
    parado = next((t for t, v in prof_stop if v < 0.02), None)
    print(f"         el brazo quedo quieto a los {parado} s")
    check("el brazo se detuvo en menos de 0.5 s",
          parado is not None and parado < 0.5, True)
    prof = n.ramp_after(t_press)
    print("         perfil tras stop (t, |v| max): "
          + "  ".join(f"{t}:{v}" for t, v in prof[::5][:10]))
    print(f"         transiciones: {n.trail()}")

    print(f"\n=== RESUMEN: {ok_count} OK, {fail_count} fallas ===")
    rclpy.shutdown()
    return 1 if fail_count else 0


if __name__ == "__main__":
    sys.exit(main())
