"""Entry point: starts Qt, starts ROS, and keeps them apart.

The executor runs in a daemon thread and Qt owns the main one, because Qt insists
on the main thread and rclpy does not care. Everything crossing between them
goes through ros_bridge; nothing here does any work of its own.
"""

import sys
import threading

from PyQt5.QtWidgets import QApplication

import rclpy

from sim_gui.main_window import Ventana, icono_del_programa
from sim_gui.ros_bridge import Bridge


def main(args=None):
    rclpy.init(args=args)
    app = QApplication(sys.argv)
    app.setWindowIcon(icono_del_programa())

    bridge = Bridge()

    # La ventana se construye ANTES de que el executor eche a andar, y el orden
    # importa: /system_state esta enclavado, asi que el primer mensaje llega en
    # cuanto hay suscripcion. Con el hilo arrancado primero, ese mensaje --y con
    # el la linea "conectado al sistema"-- se emite a una ventana que todavia no
    # ha conectado nada, y se pierde. El panel acababa arrancando en blanco pese
    # a estar el sistema entero en pie.
    ventana = Ventana(bridge)
    ventana.show()

    # RViz se suelta salga la ventana por donde salga. `closeEvent` cubre la X y
    # Archivo -> Salir, pero no `app.quit()` -- que es justo por donde sale el
    # modo captura -- y ahi quedaba un RViz huerfano, vivo y sin sitio donde
    # dibujarse.
    app.aboutToQuit.connect(ventana._lienzo.cerrar)

    executor = rclpy.executors.MultiThreadedExecutor()
    executor.add_node(bridge)
    hilo = threading.Thread(target=executor.spin, daemon=True)
    hilo.start()

    # Retratarse a si misma. Sirve para las figuras de la documentacion y para
    # comprobar la maquetacion en una maquina sin herramienta de captura, que
    # es el caso de esta: instalar una en el equipo del usuario para mirar una
    # ventana propia seria desproporcionado.
    salida = bridge.get_parameter_or("screenshot_path", None)
    ruta = salida.value if salida is not None else ""
    if ruta:
        from PyQt5.QtCore import QTimer

        def retratar():
            ventana.grab().save(ruta)
            print(f"captura guardada en {ruta}")
            app.quit()

        QTimer.singleShot(int(bridge.get_parameter("screenshot_delay").value * 1000),
                          retratar)

    try:
        codigo = app.exec_()
    finally:
        # Parar el executor ANTES de destruir el nodo: al reves, un callback en
        # vuelo toca un nodo que ya no existe y el proceso muere en el cierre,
        # que es una forma fea de terminar bien.
        executor.shutdown()
        hilo.join(timeout=2.0)
        bridge.cerrar()
        bridge.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    sys.exit(codigo)


if __name__ == "__main__":
    main()
