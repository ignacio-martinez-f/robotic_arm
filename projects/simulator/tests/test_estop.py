#!/usr/bin/env python3
"""ESTOP por software: para de inmediato, enclava y solo se sale rearmando.

El ESTOP fisico NO se prueba aqui: llega por /estop_button, que publica
system_watchdog, y ese nodo todavia no existe. Lo que si se comprueba es que la
regla de rearme asimetrica no se pueda saltar, simulando el boton fisico con una
publicacion directa en ese topic -- que es exactamente lo que hara el watchdog.
"""
import sys
import time
import threading

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, HistoryPolicy

from std_msgs.msg import Bool
from std_srvs.srv import Trigger
from sensor_msgs.msg import JointState
from sim_interfaces.msg import SystemState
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
    print(f"  [{'OK ' if good else 'FALLA'}] {label}: {got}"
          + ("" if good else f"  (esperado {want})"))


class T(Node):
    def __init__(self):
        super().__init__("test_estop")
        q = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL,
                       history=HistoryPolicy.KEEP_LAST)
        self.st = None
        self.vel = []
        self.create_subscription(SystemState, "/system_state", self._on_state, q)
        self.create_subscription(JointState, "/joint_states", self._on_joints, 10)
        self.button = self.create_publisher(Bool, "/estop_button", 10)
        self.estop = self.create_client(Trigger, "/mode_manager/estop")
        self.rearm = self.create_client(Trigger, "/mode_manager/rearm")
        self.move = ActionClient(self, MoveToPosition, "/move_to_position")

    def _on_state(self, m):
        self.st = m

    def _on_joints(self, m):
        if m.velocity:
            self.vel.append((time.monotonic(), max(abs(v) for v in m.velocity)))
            if len(self.vel) > 3000:
                del self.vel[:1500]

    def call(self, client):
        f = client.call_async(Trigger.Request())
        t0 = time.monotonic()
        while not f.done() and time.monotonic() - t0 < 5:
            time.sleep(0.02)
        return f.result()

    def press_button(self, down):
        for _ in range(3):
            self.button.publish(Bool(data=down))
            time.sleep(0.05)
        time.sleep(0.4)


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
    n.estop.wait_for_service(timeout_sec=5.0)
    n.rearm.wait_for_service(timeout_sec=5.0)

    print("\n=== 1. ESTOP por software a media trayectoria ===")
    g = MoveToPosition.Goal()
    g.target_type = MoveToPosition.Goal.TARGET_JOINTS
    g.joint_positions = [-1.2, 0.5, 0.6, 0.0, 0.5, 0.0]
    n.move.send_goal_async(g)
    t1 = time.time()
    while time.time() - t1 < 25:
        if n.vel and n.vel[-1][1] > 0.2:
            break
        time.sleep(0.02)
    v_antes = n.vel[-1][1] if n.vel else 0.0
    print(f"         velocidad antes del paro: {v_antes:.3f} rad/s")
    check("iba en marcha", v_antes > 0.2, True)

    t_press = time.monotonic()
    r = n.call(n.estop)
    check("estop aceptado", r.success if r else None, True)
    time.sleep(1.0)
    quieto = next((t - t_press for t, v in n.vel if t > t_press and v < 0.02), None)
    print(f"         quedo quieto a los {quieto and round(quieto, 3)} s")
    # Este es el hueco que se arreglo: antes el paro no surtia efecto hasta que
    # la meta terminaba sola.
    check("paro de inmediato (<0.5 s)", quieto is not None and quieto < 0.5, True)
    check("estado ESTOP", NAMES[n.st.mode], "ESTOP")
    check("origen software", n.st.estop_sw, True)
    check("origen fisico no", n.st.estop_hw, False)
    check("nada autorizado", (n.st.allow_jog, n.st.allow_goal, n.st.allow_route),
          (False, False, False))

    print("\n=== 2. Rearme normal ===")
    r = n.call(n.rearm)
    check("rearme aceptado", r.success if r else None, True)
    time.sleep(0.5)
    check("vuelve a IDLE", NAMES[n.st.mode], "IDLE")
    check("todo autorizado otra vez", n.st.allow_goal, True)

    print("\n=== 3. El boton fisico no se rearma desde ROS ===")
    n.press_button(True)
    check("estado ESTOP", NAMES[n.st.mode], "ESTOP")
    check("origen fisico", n.st.estop_hw, True)
    r = n.call(n.rearm)
    check("rearme RECHAZADO con el boton pulsado", r.success if r else None, False)
    print(f"         mensaje: {r.message if r else '-'}")
    check("sigue enclavado", n.st.estop_latched, True)

    print("\n=== 4. Soltar el boton no rearranca la maquina (ISO 13850) ===")
    n.press_button(False)
    check("el boton ya no esta pulsado", n.st.estop_hw, False)
    check("PERO sigue enclavado", n.st.estop_latched, True)
    check("sigue en ESTOP", NAMES[n.st.mode], "ESTOP")
    r = n.call(n.rearm)
    check("ahora si se rearma", r.success if r else None, True)
    time.sleep(0.5)
    check("vuelve a IDLE", NAMES[n.st.mode], "IDLE")

    print(f"\n=== RESUMEN: {ok_count} OK, {fail_count} fallas ===")
    rclpy.shutdown()
    return 1 if fail_count else 0


if __name__ == "__main__":
    sys.exit(main())
