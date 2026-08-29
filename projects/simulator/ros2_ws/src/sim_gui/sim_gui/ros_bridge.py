"""The ROS half of the GUI, and the only place the two worlds touch.

Qt and rclpy each own a thread and neither may reach into the other. Everything
crossing that line goes one of two ways and no other:

    ROS  -> Qt    a Qt signal, emitted from the ROS callback
    Qt   -> ROS   a request dropped in a queue, drained by a ROS timer

Signals are safe across threads by construction: Qt queues them onto the GUI
thread. The queue in the other direction exists for the same reason in reverse
-- every rclpy call happens on an executor thread, never on Qt's. Calling into
rclpy from the Qt thread appears to work and then wedges the node under load,
which is the same failure that has already cost this project two afternoons,
once in motion_controller's jog worker and once when a test spun the node's
executor from outside.

IT REPORTS WHAT THE SYSTEM SAYS, NOT WHAT IT ASKED FOR
  `ui_action` answers "dispatched", not "done": the calls behind it are not
  awaited, so a success means the request left. A screen that treated that as
  confirmation would show a route running that was refused, or -- the dangerous
  one -- show STOPPED because it sent an estop that never arrived.

  So nothing here updates a view from a command. Views change when a topic says
  so. The only thing a refusal produces is a line in the log.
"""

import math
import os
import queue

from PyQt5.QtCore import QObject, pyqtSignal

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, HistoryPolicy

from sensor_msgs.msg import JointState
from tf2_ros import Buffer, TransformListener, TransformException

from sim_common.heartbeat import Heartbeat
from sim_interfaces.msg import (ActiveAlarms, ArmFault, EventLog,
                               ExecutionState, SystemState)
from sim_interfaces.msg import Heartbeat as HeartbeatMsg
from sim_interfaces.srv import TriggerAction, Translate

from sim_gui.textos import IDIOMA_POR_DEFECTO, IDIOMAS


class Senales(QObject):
    """The signals, in a QObject of their own.

    Not a base class of Bridge, and that is not a style choice: inheriting from
    both QObject and Node makes Python's cooperative super() chain call
    Node.__init__ with no arguments, and the node dies on construction. PyQt and
    rclpy each expect to own the initialiser. Composition sidesteps it.
    """

    system_state = pyqtSignal(object)
    event_logged = pyqtSignal(object)
    # Emitted when nothing has been heard for a while. The GUI must be able to
    # say "I do not know" -- showing IDLE because no state arrived would be the
    # screen inventing the safest-looking answer it has.
    connection_changed = pyqtSignal(bool)
    # Las lineas propias de la interfaz viajan como CLAVE y argumentos, no como
    # texto: asi el panel las vuelve a redactar si se cambia de idioma. Las de
    # otros nodos no pueden hacer eso -- llegan ya redactadas -- y por eso van
    # por otra senal en vez de mezclarse aqui.
    local_logged = pyqtSignal(int, str, object)
    # Llegaron traducciones nuevas: lo que ya se pinto con el texto original
    # puede volver a pintarse. No dice cuales -- quien pinta ya sabe de donde
    # saca su texto, y una lista obligaria a los paneles a llevar cuentas.
    translations_ready = pyqtSignal()
    # Las lecturas numericas van por su cuenta y a su ritmo: llegan mucho mas
    # deprisa que los cambios de estado y no tienen nada que ver con ellos.
    joints_changed = pyqtSignal(object)
    tcp_changed = pyqtSignal(object)
    activity_changed = pyqtSignal(object)
    # La salud de los nodos va aparte del estado: son cosas distintas y llegan
    # a ritmos distintos.
    nodes_changed = pyqtSignal(object)
    # Todo lo que el vigilante ve mal, no solo lo que ha levantado. El estado
    # sigue llevando una sola alarma: la que decide si el brazo se mueve.
    alarms_changed = pyqtSignal(object)


class Bridge(Node):
    """A ROS node that speaks Qt."""

    def __init__(self):
        super().__init__("sim_gui")

        # Re-exported so callers write bridge.system_state.connect(...) and
        # never have to know the signals live somewhere else.
        self._senales = Senales()
        self.system_state = self._senales.system_state
        self.event_logged = self._senales.event_logged
        self.connection_changed = self._senales.connection_changed
        self.local_logged = self._senales.local_logged
        self.translations_ready = self._senales.translations_ready
        self.joints_changed = self._senales.joints_changed
        self.tcp_changed = self._senales.tcp_changed
        self.activity_changed = self._senales.activity_changed
        self.nodes_changed = self._senales.nodes_changed
        self.alarms_changed = self._senales.alarms_changed

        self.declare_parameter("action_service", "/input_router/ui_action")
        # What to run when an alarm's remedy is "restart the layer". Empty means
        # the button is not offered: a deployment that has not said how to
        # restart itself should not be guessed at.
        self.declare_parameter("restart_command", "")
        self.declare_parameter("state_timeout", 3.0)
        # Idioma de arranque de la interfaz. Se puede cambiar en caliente desde
        # el menu; esto solo decide con cual abre. No afecta a las lineas que
        # publican los demas nodos, que llegan ya redactadas.
        self.declare_parameter("language", IDIOMA_POR_DEFECTO)
        # Quien traduce lo que dicen los DEMAS nodos. Si no esta, se muestra su
        # texto tal cual: es la misma pantalla que habria sin traductor, asi
        # que su ausencia no es un fallo y no se reporta como tal.
        self.declare_parameter("translate_service", "/sim_translator/translate")
        # Contra que se esta hablando. "sim" -> el programa se llama BARC Sim;
        # vacio -> BARC, que es el nombre contra el brazo real. Es un parametro
        # y no una constante porque este MISMO programa es el que se lleva al
        # banco: escribir "simulador" en el codigo lo ataria a la mitad de su
        # vida util.
        self.declare_parameter("deployment", "")
        # Como se llama la red del brazo, para poder decirle al operador a que
        # conectarse. Es un parametro y no una constante porque el nombre de una
        # red es un dato de la instalacion, no del programa.
        self.declare_parameter("arm_network", "BrazoNet")
        # Como se apaga esta instalacion. Vacios = no se ofrece la opcion, por
        # lo mismo que `restart_command`: una instalacion que no ha dicho como
        # se apaga no debe ser adivinada.
        #
        # Son SCRIPTS y no algo que haga un nodo. Bajar procesos es de scripts:
        # el vigilante conoce nombres de nodo por sus latidos, no PIDs, y para
        # matarlos tendria que hacer pkill por patron desde dentro -- que es la
        # operacion que ya se llevo por delante una sesion ssh y a el mismo.
        self.declare_parameter("stop_command", "")
        self.declare_parameter("stop_gui_command", "")
        # La vista 3D. Vacio o inexistente: la ventana funciona igual y se queda
        # el aviso -- mirar el brazo es una comodidad, el estado y el paro no
        # dependen de ella.
        self.declare_parameter("rviz_config", self._config_por_defecto())
        self.declare_parameter("embed_rviz", True)
        # De donde a donde se mide el TCP. Parametros y no constantes: el dia
        # que haya pinza, la punta deja de ser la brida y esto es lo unico que
        # cambia.
        self.declare_parameter("base_frame", "base_link")
        self.declare_parameter("tcp_frame", "end_efector")
        # Las juntas llegan a cientos de hercios. Repintar una etiqueta a ese
        # ritmo no se lee y si se nota: se muestrea a esto y ya.
        self.declare_parameter("readout_rate", 10.0)
        # Cuanto aguanta un nodo sin latir antes de darlo por ausente. El mismo
        # criterio que usa el vigilante; aqui solo se MUESTRA, no se alarma.
        self.declare_parameter("heartbeat_timeout", 4.0)
        # Para documentacion: si se da, la ventana se retrata ahi y se cierra.
        self.declare_parameter("screenshot_path", "")
        self.declare_parameter("screenshot_delay", 6.0)

        self._restart_command = self.get_parameter("restart_command").value
        self._timeout = self.get_parameter("state_timeout").value
        self._deployment = self.get_parameter("deployment").value
        self._arm_network = self.get_parameter("arm_network").value
        self._stop_command = self.get_parameter("stop_command").value
        self._stop_gui_command = self.get_parameter("stop_gui_command").value
        self._rviz_config = self.get_parameter("rviz_config").value
        self._embed_rviz = self.get_parameter("embed_rviz").value
        self._language = self.get_parameter("language").value
        if self._language not in IDIOMAS:
            self.get_logger().warn(
                "idioma '%s' desconocido; se usa '%s'. Disponibles: %s"
                % (self._language, IDIOMA_POR_DEFECTO, ", ".join(IDIOMAS)))
            self._language = IDIOMA_POR_DEFECTO

        cb = ReentrantCallbackGroup()
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             history=HistoryPolicy.KEEP_LAST)

        self.create_subscription(SystemState, "/system_state",
                                 self._on_state, latched, callback_group=cb)
        self.create_subscription(EventLog, "/ui/event_log",
                                 self._on_log, 50, callback_group=cb)
        self.create_subscription(ExecutionState, "/execution_state",
                                 self._on_activity, 10, callback_group=cb)
        # Se escucha lo mismo que escucha el vigilante. Esto NO lo convierte en
        # un segundo vigilante: aqui no se juzga ni se alarma, solo se ensena.
        # Quien decide si un nodo ausente es un problema sigue siendo el otro.
        self.create_subscription(HeartbeatMsg, "/node_heartbeat",
                                 self._on_heartbeat, 20, callback_group=cb)
        self.create_subscription(ActiveAlarms, "/active_alarms",
                                 self._on_alarms, latched, callback_group=cb)
        # Lo que el brazo dice de si mismo. En el simulador no habla nunca, asi
        # que no hay fallos y las juntas salen sin nada reportado.
        self.create_subscription(ArmFault, "/arm_fault",
                                 self._on_arm_fault, 10, callback_group=cb)

        self._action = self.create_client(TriggerAction,
                                          self.get_parameter("action_service").value,
                                          callback_group=cb)

        self._translate = self.create_client(
            Translate, self.get_parameter("translate_service").value,
            callback_group=cb)

        # Cache por (texto original, idioma). El estado se republica en cada
        # latido pero repite las MISMAS frases, asi que en regimen no se pide
        # nada: se pide una vez por frase y por idioma, y ya.
        self._traducciones = {}
        self._por_traducir = set()
        self._traduciendo = False

        self._base_frame = self.get_parameter("base_frame").value
        self._tcp_frame = self.get_parameter("tcp_frame").value

        # SOLO POSICION. /joint_states trae tambien velocidad y esfuerzo porque
        # Gazebo los sabe; el brazo real no tiene como reportarlos. Ensenarlos
        # daria una pantalla que se llena en simulacion y se vacia en el banco,
        # que es una pantalla disenada contra la maquina equivocada.
        self._joints = None
        self._latidos = {}
        # EL ULTIMO fallo, no una lista: el contrato de /arm_fault lleva uno
        # solo, y FAULT_NONE lo retira. El brazo no puede decir hoy que se
        # hayan ido dos encoders a la vez, asi que esta pantalla tampoco lo
        # dira. Cuando exista el firmware, la salud por junta merece un mensaje
        # propio -- la interfaz ya la esta pidiendo.
        self._fallo_brazo = None
        self._hb_timeout = self.get_parameter("heartbeat_timeout").value
        self.create_subscription(JointState, "/joint_states",
                                 self._on_joints, 10, callback_group=cb)

        # El TCP se saca de TF, no se calcula aqui: asi el numero de la pantalla
        # sale de la misma transformada que usa el planificador, y no pueden
        # discrepar sobre donde esta el brazo.
        self._tf = Buffer()
        self._tf_listener = TransformListener(self._tf, self)

        self._pending = queue.Queue()
        self._connected = False
        # Distinto de _connected: separa "todavia no ha hablado nadie" de "hablo
        # y dejo de hacerlo". La barra de estado dice cosas distintas para cada
        # uno, y son cosas distintas.
        self._ever_connected = False
        self._last_state = 0.0

        self.create_timer(0.05, self._drain, callback_group=cb)
        self.create_timer(0.2, self._drain_translations, callback_group=cb)
        periodo = 1.0 / max(1.0, self.get_parameter("readout_rate").value)
        self.create_timer(periodo, self._emit_readout, callback_group=cb)
        self.create_timer(0.5, self._watch_connection, callback_group=cb)
        self._hb = Heartbeat(self, callback_group=cb)

    # ------------------------------------------------------------------
    # ROS -> Qt
    # ------------------------------------------------------------------
    def _on_state(self, msg):
        self._last_state = self.get_clock().now().nanoseconds / 1e9
        if not self._connected:
            self._connected = True
            self._ever_connected = True
            self.connection_changed.emit(True)
            # Una linea propia al conectar. /ui/event_log no esta enclavado, asi
            # que una GUI que abre despues del sistema encuentra el panel en
            # blanco y no sabe si es que no hay nada o que no llega nada. Que
            # haya conexion es un hecho, y se reporta como tal.
            self._local_log(EventLog.LEVEL_INFO, "log_conectado")
        self.system_state.emit(msg)

    def _on_log(self, msg):
        self.event_logged.emit(msg)

    def _watch_connection(self):
        """Notice when the system stops talking.

        /system_state is republished on a heartbeat precisely so that its
        absence is detectable. Without this the last message would stay on
        screen for ever and the operator would be reading a machine that is no
        longer there.
        """
        if not self._connected:
            return
        now = self.get_clock().now().nanoseconds / 1e9
        if now - self._last_state > self._timeout:
            self._connected = False
            self._local_log(EventLog.LEVEL_ERROR, "log_sin_estado")
            self.connection_changed.emit(False)

    # ------------------------------------------------------------------
    # Lecturas: donde esta el brazo
    # ------------------------------------------------------------------
    def _on_joints(self, msg):
        self._joints = msg

    def _on_activity(self, msg):
        self.activity_changed.emit(msg)

    def _on_alarms(self, msg):
        self.alarms_changed.emit(msg)

    def _on_arm_fault(self, msg):
        self._fallo_brazo = msg if msg.fault != ArmFault.FAULT_NONE else None

    def _on_heartbeat(self, msg):
        self._latidos[msg.node] = (self._ahora(), msg.status, msg.detail)

    def _ahora(self):
        return self.get_clock().now().nanoseconds / 1e9

    def _emit_readout(self):
        self.joints_changed.emit(self._lectura_juntas())
        self.tcp_changed.emit(self._lectura_tcp())
        self.nodes_changed.emit(self._lectura_nodos())

    def _lectura_nodos(self):
        """[(nombre, estado, detalle, vivo), ...] ordenado por nombre.

        Un nodo que ya latio y dejo de hacerlo se queda en la lista, marcado
        como ausente: quitarlo lo haria desaparecer de la pantalla justo cuando
        empieza a importar.
        """
        ahora = self._ahora()
        return [(nombre, estado, detalle, ahora - visto <= self._hb_timeout)
                for nombre, (visto, estado, detalle) in sorted(self._latidos.items())]

    def _lectura_juntas(self):
        msg = self._joints
        if msg is None or not msg.name:
            return None
        # zip corta por el mas corto: si por lo que sea llegasen menos
        # posiciones que nombres, se muestran las que hay en vez de reventar.
        # Y con lo que el brazo haya dicho de cada una. `None` no es "buena":
        # es "nadie ha dicho nada de ella", que es lo unico que se sabe.
        fallo = self._fallo_brazo
        return [(nombre, math.degrees(pos),
                 fallo.fault if (fallo is not None and fallo.joint == nombre)
                 else None)
                for nombre, pos in zip(msg.name, msg.position)]

    def _lectura_tcp(self):
        try:
            tr = self._tf.lookup_transform(self._base_frame, self._tcp_frame,
                                           Time())
        except TransformException:
            # Normal al arrancar, mientras el buffer se llena, y normal tambien
            # si nadie publica TF. No es un fallo que reportar: la pantalla
            # ensena guiones y ya se ve.
            return None
        p = tr.transform.translation
        r = tr.transform.rotation
        rx, ry, rz = self._euler(r.x, r.y, r.z, r.w)
        return (self._base_frame,
                p.x * 1000.0, p.y * 1000.0, p.z * 1000.0,
                math.degrees(rx), math.degrees(ry), math.degrees(rz))

    @staticmethod
    def _euler(x, y, z, w):
        """Cuaternion a roll/pitch/yaw. A mano, para no arrastrar otra libreria."""
        sinr = 2.0 * (w * x + y * z)
        cosr = 1.0 - 2.0 * (x * x + y * y)
        roll = math.atan2(sinr, cosr)
        # Se acota antes del asin: por redondeo el seno puede salir 1.0000001,
        # y entonces el asin no da un angulo raro, da una excepcion.
        sinp = max(-1.0, min(1.0, 2.0 * (w * y - z * x)))
        pitch = math.asin(sinp)
        siny = 2.0 * (w * z + x * y)
        cosy = 1.0 - 2.0 * (y * y + z * z)
        yaw = math.atan2(siny, cosy)
        return roll, pitch, yaw

    # ------------------------------------------------------------------
    # Traduccion de lo que dicen los demas
    # ------------------------------------------------------------------
    def texto(self, original):
        """Como se muestra `original` en el idioma de ahora.

        Se llama desde el hilo de Qt, al pintar, asi que NO habla con ROS: mira
        la cache y, si no esta, apunta la frase y devuelve el original. Cuando
        llegue la traduccion se emite `translations_ready` y quien pinta vuelve
        a pintar. Esperar aqui congelaria la ventana cada vez que el sistema
        dijese algo nuevo.
        """
        if not original:
            return original
        clave = (original, self._language)
        hecho = self._traducciones.get(clave)
        if hecho is not None:
            return hecho
        self._por_traducir.add(original)
        return original

    def set_language(self, idioma):
        self._language = idioma

    def _drain_translations(self):
        if self._traduciendo or not self._por_traducir:
            return
        if not self._translate.service_is_ready():
            # Sin traductor no hay nada que esperar. Se sueltan las frases en
            # vez de acumularlas: si el nodo aparece mas tarde, la proxima
            # pintada las vuelve a pedir sola.
            self._por_traducir.clear()
            return

        idioma = self._language
        lote = sorted(self._por_traducir)
        self._por_traducir.clear()
        self._traduciendo = True

        req = Translate.Request()
        req.texts = lote
        req.language = idioma

        def listo(fut):
            self._traduciendo = False
            res = fut.result()
            if res is None or len(res.texts) != len(lote):
                return
            for original, traducido in zip(lote, res.texts):
                self._traducciones[(original, idioma)] = traducido
            self.translations_ready.emit()

        self._translate.call_async(req).add_done_callback(listo)

    # ------------------------------------------------------------------
    # Qt -> ROS
    # ------------------------------------------------------------------
    def request(self, action: str, argument: str = ""):
        """Ask for something. Called from the Qt thread; runs on the ROS one.

        Returns nothing on purpose. There is no answer worth showing: a
        refusal reaches the operator through the log, and a success reaches
        them by the state changing.
        """
        self._pending.put((action, argument))

    def _drain(self):
        while True:
            try:
                action, argument = self._pending.get_nowait()
            except queue.Empty:
                return
            self._send(action, argument)

    def _send(self, action, argument):
        if not self._action.service_is_ready():
            self._local_log(EventLog.LEVEL_ERROR, "log_sin_router")
            return
        req = TriggerAction.Request()
        req.action = action
        req.argument = argument

        def done(fut):
            res = fut.result()
            if res is None:
                self._local_log(EventLog.LEVEL_WARN, "log_sin_respuesta",
                                accion=action)
            elif not res.success:
                # El motivo lo redacta input_router, que es quien sabe por que
                # dijo que no. Aqui solo se enmarca.
                self._local_log(EventLog.LEVEL_WARN, "log_rechazo",
                                accion=action, motivo=res.message)

        self._action.call_async(req).add_done_callback(done)

    def _local_log(self, level, clave, **fmt):
        """A line for the operator that never went on the bus.

        Refusals of our own requests belong on this screen and nowhere else:
        publishing them to /ui/event_log would put one interface's problems in
        front of every other interface's operator.

        It travels as a key, not as text, so the pane can render it again in the
        other language. Rendering it here would freeze it in whatever language
        was selected at the moment it happened.
        """
        self.local_logged.emit(level, clave, fmt)

    def cerrar(self):
        """Soltar TF antes de que el nodo se destruya.

        TransformListener se suscribe a /tf y /tf_static por su cuenta, y si el
        nodo se destruye con esas suscripciones puestas, rclpy escupe tres
        "cannot use Destroyable because destruction was requested" al salir. No
        rompe nada -- ya se esta cerrando -- pero es ruido en cada cierre, y el
        ruido en el cierre es donde se esconden los cierres que si fallan.
        """
        try:
            self._tf_listener.unregister()
        except Exception:
            # Cerrando: que falle el soltar no puede impedir el cierre.
            pass

    @property
    def restart_command(self):
        return self._restart_command

    def segundos_sin_estado(self):
        """Cuanto hace que no llega /system_state.

        Se pregunta en vez de emitirse porque solo importa cuando NO llega
        nada: mientras el sistema habla, la respuesta es siempre el periodo de
        publicacion y no dice nada.
        """
        if not self._ever_connected:
            return None
        return max(0.0, self._ahora() - self._last_state)

    @property
    def deployment(self):
        return self._deployment

    @property
    def arm_network(self):
        return self._arm_network

    @staticmethod
    def _config_por_defecto():
        """La configuracion que se instala con el paquete, si esta."""
        try:
            from ament_index_python.packages import get_package_share_directory
            return os.path.join(get_package_share_directory("sim_gui"),
                                "config", "barc.rviz")
        except Exception:
            return ""

    @property
    def rviz_config(self):
        return self._rviz_config

    @property
    def embed_rviz(self):
        return self._embed_rviz

    @property
    def stop_command(self):
        return self._stop_command

    @property
    def stop_gui_command(self):
        return self._stop_gui_command

    @property
    def language(self):
        return self._language

    @property
    def ever_connected(self):
        return self._ever_connected
