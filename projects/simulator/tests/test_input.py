#!/usr/bin/env python3
"""El mando: armado, perfiles contextuales, jog y arbitraje.

No hace falta un mando fisico: se publica /joy directamente, que es exactamente
lo que joy_node hace. Lo unico que no se prueba asi es la ergonomia, que se
decide con el mando en la mano.

Lanza input_router con disarm_timeout corto para poder ver el desarme solo.
"""
import sys
import time
import threading

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, HistoryPolicy

from sensor_msgs.msg import Joy
from sim_interfaces.msg import ControllerBindings, JogStep, SystemState
from sim_interfaces.srv import LoadRoute, TriggerAction

BTN = {"A": 0, "B": 1, "X": 3, "Y": 4, "L1": 6, "R1": 7,
       "CAP": 10, "PLAY": 11, "L3": 13, "R3": 14, "HOME": 15}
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
        super().__init__("test_input")
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             history=HistoryPolicy.KEEP_LAST)
        self.bind = None
        self.st = None
        self.jogs = 0
        self.last_jog = None
        self.create_subscription(ControllerBindings, "/controller_bindings",
                                 self._on_bind, latched)
        self.create_subscription(SystemState, "/system_state", self._on_state, latched)
        self.create_subscription(JogStep, "/jog_step", self._on_jog, 10)
        self.joy = self.create_publisher(Joy, "/joy", 10)
        self.action = self.create_client(TriggerAction, "/input_router/ui_action")
        self.ui_jog = self.create_publisher(JogStep, "/input_router/ui_jog", 10)

    def _on_bind(self, m):
        self.bind = m

    def _on_state(self, m):
        self.st = m

    def _on_jog(self, m):
        self.jogs += 1
        self.last_jog = m

    def send(self, axes=None, buttons=None, hold=0.35):
        """Publica /joy de forma sostenida, como haria un mando real."""
        m = Joy()
        m.axes = list(axes or [0.0] * 8)
        m.buttons = [0] * 16
        for b in (buttons or []):
            m.buttons[BTN[b]] = 1
        t0 = time.monotonic()
        while time.monotonic() - t0 < hold:
            m.header.stamp = self.get_clock().now().to_msg()
            self.joy.publish(m)
            time.sleep(0.04)
        # soltar
        m.buttons = [0] * 16
        m.axes = [0.0] * 8
        for _ in range(3):
            self.joy.publish(m)
            time.sleep(0.04)
        time.sleep(0.2)

    def act(self, name, argument=""):
        r = TriggerAction.Request()
        r.action, r.argument = name, argument
        f = self.action.call_async(r)
        t0 = time.monotonic()
        while not f.done() and time.monotonic() - t0 < 5:
            time.sleep(0.02)
        return f.result()

    def labels(self):
        return {b.control: b.action for b in self.bind.bindings if b.action}

    def route_has_point(self, route, point):
        """Preguntar a route_manager, no leer el YAML: el servicio es el
        contrato, y el fichero podria estar escrito a medias."""
        cli = self.create_client(LoadRoute, "/route_manager/load_route")
        if not cli.wait_for_service(timeout_sec=5.0):
            return "route_manager no responde"
        req = LoadRoute.Request()
        req.route_name = route
        f = cli.call_async(req)
        t0 = time.monotonic()
        while not f.done() and time.monotonic() - t0 < 8:
            time.sleep(0.05)
        res = f.result()
        if res is None:
            return "sin respuesta de load_route"
        if not res.success:
            return res.message
        return any(s.point.name == point for s in res.steps)


def main():
    rclpy.init()
    n = T()
    threading.Thread(target=rclpy.spin, args=(n,), daemon=True).start()
    t0 = time.time()
    while (n.bind is None or n.st is None) and time.time() - t0 < 15:
        time.sleep(0.2)
    if n.bind is None:
        print("input_router no publica /controller_bindings")
        return 1
    if not n.action.wait_for_service(timeout_sec=10.0):
        print("ui_action no responde")
        return 1

    print("\n=== 1. Arranca desarmado ===")
    check("desarmado", n.bind.armed, False)
    check("perfil idle", n.bind.profile, "idle")

    print("\n=== 2. Desarmado, el stick no mueve nada ===")
    n.jogs = 0
    n.send(axes=[0.9, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
    check("no se emitio jog", n.jogs, 0)

    print("\n=== 3. PLAY arma el mando ===")
    n.send(buttons=["PLAY"], hold=0.15)
    time.sleep(0.5)
    check("armado", n.bind.armed, True)
    check("armar NO cambia el estado del brazo", NAMES[n.st.mode], "IDLE")

    print("\n=== 4. Armado, el stick si mueve ===")
    n.jogs = 0
    n.send(axes=[0.9, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0], hold=0.5)
    check("se emitieron jogs", n.jogs > 3, True)
    if n.last_jog:
        # El eje X del mando esta invertido: +0.9 debe dar -X.
        print(f"         ultimo jog: x={n.last_jog.linear.x:+.5f} "
              f"y={n.last_jog.linear.y:+.5f} z={n.last_jog.linear.z:+.5f}")
        check("eje X invertido como corresponde", n.last_jog.linear.x < 0, True)

    print("\n=== 5. Los gatillos no cuentan hasta moverse ===")
    n.jogs = 0
    # Un mando recien conectado reporta 0 en los gatillos: no debe dar Z.
    n.send(axes=[0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0], hold=0.4)
    check("gatillos en 0 no generan movimiento", n.jogs, 0)
    # Ahora se mueven de verdad: reposo +1, pisado -1.
    n.jogs = 0
    n.send(axes=[0.0, 0.0, 0.0, 0.0, 1.0, -1.0, 0.0, 0.0], hold=0.5)
    check("gatillo pisado si genera Z", n.jogs > 3, True)
    if n.last_jog:
        check("Z positiva con L2", n.last_jog.linear.z > 0, True)

    print("\n=== 6. El perfil sigue al estado ===")
    # Esperar a que el jog anterior expire: mientras el sistema reporta JOG,
    # mode_manager rechaza cambiar el estado base, y con razon.
    t1 = time.time()
    while n.st.mode != SystemState.MODE_IDLE and time.time() - t1 < 5:
        time.sleep(0.1)
    r = n.act("teach_toggle")
    check("teach_toggle aceptado", r.success if r else None, True)
    time.sleep(1.0)
    check("estado TEACH", NAMES[n.st.mode], "TEACH")
    check("perfil teach", n.bind.profile, "teach")
    check("A guarda punto en teach", n.labels().get("A"), "save_point")
    r = n.act("save_point")
    check("save_point despachado", r.success if r else None, True)
    # Comprobar el EFECTO, no el despacho: la respuesta de ui_action solo dice
    # que la peticion salio. Antes esto daba OK con la ruta sin crear.
    time.sleep(1.5)
    saved = n.route_has_point("ensenada", "p1")
    check("el punto existe de verdad en la ruta", saved, True)
    r = n.act("teach_toggle")
    time.sleep(1.0)
    check("vuelve a IDLE", NAMES[n.st.mode], "IDLE")
    check("perfil idle otra vez", n.bind.profile, "idle")
    check("A vuelve a ser reproducir", n.labels().get("A"), "play")

    print("\n=== 7. El paro funciona con el mando DESARMADO ===")
    n.send(buttons=["PLAY"], hold=0.15)     # desarmar
    time.sleep(0.5)
    check("desarmado", n.bind.armed, False)
    n.send(buttons=["HOME"], hold=0.15)     # HOME = estop en el perfil idle
    time.sleep(1.0)
    check("estado ESTOP", NAMES[n.st.mode], "ESTOP")
    check("origen software", n.st.estop_sw, True)
    check("perfil estop", n.bind.profile, "estop")
    # El mismo boton rearma, porque el boton es toggle aunque el servicio no.
    n.send(buttons=["HOME"], hold=0.15)
    time.sleep(1.0)
    check("el mismo boton rearma", NAMES[n.st.mode], "IDLE")

    print("\n=== 8. Se desarma solo por inactividad ===")
    n.send(buttons=["PLAY"], hold=0.15)
    time.sleep(0.5)
    check("armado", n.bind.armed, True)
    print(f"         esperando el desarme automatico...")
    t1 = time.time()
    while n.bind.armed and time.time() - t1 < 20:
        time.sleep(0.5)
    check("se desarmo solo", n.bind.armed, False)
    print(f"         tardo {time.time() - t1:.1f} s")

    print(f"\n=== RESUMEN: {ok_count} OK, {fail_count} fallas ===")
    rclpy.shutdown()
    return 1 if fail_count else 0


if __name__ == "__main__":
    sys.exit(main())
