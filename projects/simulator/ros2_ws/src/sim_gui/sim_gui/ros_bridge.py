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

import queue

from PyQt5.QtCore import QObject, pyqtSignal

import rclpy
from rclpy.node import Node
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, HistoryPolicy

from sim_common.heartbeat import Heartbeat
from sim_interfaces.msg import EventLog, SystemState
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
        # Para documentacion: si se da, la ventana se retrata ahi y se cierra.
        self.declare_parameter("screenshot_path", "")
        self.declare_parameter("screenshot_delay", 6.0)

        self._restart_command = self.get_parameter("restart_command").value
        self._timeout = self.get_parameter("state_timeout").value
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

        self._pending = queue.Queue()
        self._connected = False
        # Distinto de _connected: separa "todavia no ha hablado nadie" de "hablo
        # y dejo de hacerlo". La barra de estado dice cosas distintas para cada
        # uno, y son cosas distintas.
        self._ever_connected = False
        self._last_state = 0.0

        self.create_timer(0.05, self._drain, callback_group=cb)
        self.create_timer(0.2, self._drain_translations, callback_group=cb)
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

    @property
    def restart_command(self):
        return self._restart_command

    @property
    def language(self):
        return self._language

    @property
    def ever_connected(self):
        return self._ever_connected
