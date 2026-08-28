#!/usr/bin/env python3
"""Comprueba el modelo de estados invertido: se pide el trabajo, el estado sigue."""
import sys
import time
import threading

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, HistoryPolicy

from sensor_msgs.msg import JointState
from sim_interfaces.msg import SystemState, JogStep
from sim_interfaces.srv import SetMode
from sim_interfaces.action import MoveToPosition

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
    print(f"  [{'OK ' if good else 'FALLA'}] {label}: {got}" + ("" if good else f"  (esperado {want})"))


class T(Node):
    def __init__(self):
        super().__init__("test_states")
        q = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL,
                       history=HistoryPolicy.KEEP_LAST)
        self.st = None
        self.seen = []
        self.q = None
        self.create_subscription(SystemState, "/system_state", self._on, q)
        self.create_subscription(JointState, "/joint_states", self._on_joints, 10)
        self.jog = self.create_publisher(JogStep, "/jog_step", 10)
        self.mode = self.create_client(SetMode, "/mode_manager/set_mode")
        self.move = ActionClient(self, MoveToPosition, "/move_to_position")

    def _on_joints(self, m):
        self.q = dict(zip(m.name, m.position))

    def _on(self, m):
        self.st = m
        if not self.seen or self.seen[-1] != m.mode:
            self.seen.append(m.mode)

    def set_mode(self, mode):
        req = SetMode.Request()
        req.mode = mode
        fut = self.mode.call_async(req)
        # El executor ya gira en su propio hilo; volver a girarlo aqui explota.
        t0 = time.time()
        while not fut.done() and time.time() - t0 < 5.0:
            time.sleep(0.02)
        return fut.result()

    def trail(self):
        return " -> ".join(NAMES.get(m, str(m)) for m in self.seen)


def main():
    rclpy.init()
    n = T()
    spin = threading.Thread(target=rclpy.spin, args=(n,), daemon=True)
    spin.start()

    t0 = time.time()
    while n.st is None and time.time() - t0 < 10:
        time.sleep(0.2)
    if n.st is None:
        print("no llega /system_state; mode_manager no esta corriendo")
        return 1
    if not n.mode.wait_for_service(timeout_sec=5.0):
        print("no responde set_mode")
        return 1

    print("\n=== 1. Estado base ===")
    check("mode", NAMES[n.st.mode], "IDLE")
    check("base_mode", NAMES[n.st.base_mode], "IDLE")
    check("allow_jog", n.st.allow_jog, True)
    check("allow_goal", n.st.allow_goal, True)
    check("allow_route", n.st.allow_route, True)

    print("\n=== 2. MOVE ya no se pide, se reporta ===")
    r = n.set_mode(SystemState.MODE_MOVE)
    check("rechazado", r.success, False)
    print(f"         mensaje: {r.message}")

    print("\n=== 3. TEACH si se pide (unico estado de sesion) ===")
    r = n.set_mode(SystemState.MODE_TEACH)
    check("aceptado", r.success, True)
    time.sleep(0.6)
    check("mode", NAMES[n.st.mode], "TEACH")
    check("allow_jog en TEACH", n.st.allow_jog, True)
    check("allow_route en TEACH", n.st.allow_route, False)
    n.set_mode(SystemState.MODE_IDLE)
    time.sleep(0.6)
    check("vuelve a IDLE", NAMES[n.st.mode], "IDLE")

    print("\n=== 4. Un jog entra en JOG y vuelve solo ===")
    n.seen = [n.st.mode]
    m = JogStep()
    m.space = JogStep.SPACE_JOINT
    m.joint_delta = [0.03, 0.0, 0.0, 0.0, 0.0, 0.0]
    m.header.frame_id = "base_link"
    for _ in range(12):                      # rafaga, como un stick real
        n.jog.publish(m)
        time.sleep(0.05)
    time.sleep(0.4)
    check("durante la rafaga hubo JOG", SystemState.MODE_JOG in n.seen, True)
    t1 = time.time()
    while n.st.mode != SystemState.MODE_IDLE and time.time() - t1 < 4:
        time.sleep(0.05)
    check("vuelve solo a IDLE", NAMES[n.st.mode], "IDLE")
    # Lo importante: UNA transicion de ida y una de vuelta, no una por incremento.
    print(f"         transiciones: {n.trail()}")
    check("sin parpadeo (<=3 cambios)", len(n.seen) <= 3, True)

    print("\n=== 5. Una meta entra en MOVE y vuelve a IDLE al terminar ===")
    if not n.move.wait_for_server(timeout_sec=10.0):
        print("  move_to_position no responde")
        return 1
    n.seen = [n.st.mode]
    g = MoveToPosition.Goal()
    g.target_type = MoveToPosition.Goal.TARGET_JOINTS
    g.joint_positions = [0.4, 0.2, 0.3, 0.0, 0.3, 0.0]
    fut = n.move.send_goal_async(g)
    t1 = time.time()
    saw_move = False
    while time.time() - t1 < 30:
        if n.st.mode == SystemState.MODE_MOVE:
            saw_move = True
        if saw_move and n.st.mode == SystemState.MODE_IDLE:
            break
        time.sleep(0.05)
    check("paso por MOVE", saw_move, True)
    check("termino en IDLE", NAMES[n.st.mode], "IDLE")
    print(f"         transiciones: {n.trail()}")

    # Comprobar que el brazo LLEGO, no solo que el estado fue y volvio. Una meta
    # que falla al instante -- por ejemplo con move_group caido -- produce
    # exactamente la misma traza IDLE -> MOVE -> IDLE, y esta prueba daba 16/16
    # con el planificador muerto hasta que se anadio esto.
    err = None
    if n.q:
        err = max(abs(n.q.get(f"joint_{i+1}", 0.0) - t)
                  for i, t in enumerate(g.joint_positions))
    print(f"         error articular maximo: "
          f"{'sin lecturas' if err is None else format(err, '.4f')} rad")
    check("el brazo llego de verdad a la meta",
          err is not None and err < 0.02, True)

    print(f"\n=== RESUMEN: {ok_count} OK, {fail_count} fallas ===")
    rclpy.shutdown()
    return 1 if fail_count else 0


if __name__ == "__main__":
    sys.exit(main())
