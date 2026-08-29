"""The window: what the operator sees, and only what the system reported.

Laid out after bCNC, which is the interface this project reasons in:

    columna izquierda   el ribbon de contextos, el paro, el registro y la linea
                        de comando -- todo a un mismo ancho
    lienzo              RViz, cuando llegue, ocupando el resto
    barra de estado     el marco de trabajo

EL PARO NO PERTENECE A NINGUNA PESTANA. Vive fuera del ribbon, encima del
registro, porque no es una funcion del contexto en el que estes: es global. Un
paro que hay que ir a buscar a una pestana no es un paro.

NOTHING HERE IS DRAWN FROM A BUTTON PRESS. Every widget is filled from a topic.
Pressing a button sends a request and changes nothing on screen; the screen
changes when the system says something changed. It feels less responsive, and it
is the difference between a display and one that can be trusted.

EVERY VISIBLE STRING COMES FROM `textos.py`, and what OTHER nodes say goes
through `sim_translator`. Each widget that shows text implements `retraducir()`,
and the ones that render from state keep the last message they were given so
they can render it again in the other language -- a panel that goes blank on a
language change is a panel that stopped reporting.

POSITIONS ONLY, NEVER VELOCITY OR EFFORT. Gazebo publishes all three and the
real arm can report none but the first. A screen that shows a number in
simulation and a dash on the bench is a screen that was designed against the
simulator instead of against the machine.
"""

import math
import os
import subprocess

from PyQt5.QtCore import QSize, Qt, QTimer, pyqtSignal
from PyQt5.QtGui import QFont, QFontMetrics, QIcon
from PyQt5.QtWidgets import (QAction, QActionGroup, QCheckBox, QComboBox,
                             QFrame, QGridLayout, QGroupBox, QHBoxLayout,
                             QLabel, QLineEdit, QMainWindow, QMessageBox,
                             QPushButton, QScrollArea, QSizePolicy, QSplitter,
                             QTabWidget, QTextEdit, QVBoxLayout, QWidget,
                             QDialog)

from sim_interfaces.msg import (Alarm, ArmFault, EventLog, Heartbeat,
                                SystemState)

from sim_gui.textos import IDIOMAS, NOMBRE_IDIOMA, t

# El modo y su color. El texto sale del traductor; el color no es idioma.
MODOS = {
    SystemState.MODE_IDLE:  ("modo_idle", "#2d6a4f"),
    SystemState.MODE_JOG:   ("modo_jog", "#1d4e89"),
    SystemState.MODE_MOVE:  ("modo_move", "#1d4e89"),
    SystemState.MODE_AUTO:  ("modo_auto", "#1d4e89"),
    SystemState.MODE_TEACH: ("modo_teach", "#9c6f19"),
    SystemState.MODE_ESTOP: ("modo_estop", "#a4161a"),
    SystemState.MODE_ALARM: ("modo_alarm", "#a4161a"),
}

ALARMAS = {
    SystemState.ALARM_TILT: "al_tilt",
    SystemState.ALARM_JOINT_LIMIT: "al_limite",
    SystemState.ALARM_ENCODER_MISMATCH: "al_encoder",
    SystemState.ALARM_HOMING_FAILED: "al_homing",
    SystemState.ALARM_ROUTE_INVALID: "al_ruta",
    SystemState.ALARM_OTHER: "al_otro",
    SystemState.ALARM_ENCODER_LOST: "al_enc_perdido",
    SystemState.ALARM_ENCODER_BUS: "al_enc_bus",
    SystemState.ALARM_DRIVER_FAULT: "al_driver",
}

# Lo que el brazo dice del encoder de una junta. None -- nadie ha dicho nada --
# sale como "ok" en gris, NO en verde: gris es "sin noticias", verde afirmaria
# una comprobacion que no existe.
ENCODER = {
    ArmFault.FAULT_ENCODER_LOST: ("enc_perdido", "#a4161a"),
    ArmFault.FAULT_ENCODER_BUS: ("enc_bus", "#a4161a"),
    ArmFault.FAULT_DRIVER: ("enc_driver", "#a06000"),
}

# La severidad y su color. Los numeros NO van ordenados por gravedad -- HALT es
# cero para que un campo sin rellenar pare el brazo -- asi que nunca se comparan
# con < ni >: se miran por nombre.
SEVERIDADES = {
    SystemState.SEVERITY_NOTICE: ("sev_aviso", "#d9a520"),
    SystemState.SEVERITY_BLOCK: ("sev_bloqueante", "#a4161a"),
    SystemState.SEVERITY_HALT: ("sev_parada", "#a4161a"),
    SystemState.SEVERITY_DEENERGISE: ("sev_corte", "#6a040f"),
}

ESTADOS_NODO = {
    Heartbeat.STATUS_OK: ("nodo_ok", "#2d6a4f"),
    Heartbeat.STATUS_BUSY: ("nodo_ocupado", "#1d4e89"),
    Heartbeat.STATUS_DEGRADED: ("nodo_degradado", "#a06000"),
}

# Los tres sistemas son los que definen JogStep y Waypoint. Si aqui se leyesen
# de otra manera, la pantalla y el brazo estarian hablando de puntos distintos.
CARTESIANO, CILINDRICO, ESFERICO = range(3)


def _coordenadas(xyz, origen, relativo, sistema):
    """De la posicion absoluta a lo que toca mostrar.

    Entra y sale en mm y grados. `origen` es el cero de trabajo, que lo pone el
    SISTEMA y no esta ventana: aqui solo se resta.
    """
    x, y, z = xyz
    if relativo:
        x -= origen[0]
        y -= origen[1]
        z -= origen[2]
    if sistema == CILINDRICO:
        return [("rho", math.hypot(x, y), "mm"),
                ("phi", math.degrees(math.atan2(y, x)), "°"),
                ("Z", z, "mm")]
    if sistema == ESFERICO:
        return [("r", math.sqrt(x * x + y * y + z * z), "mm"),
                ("theta", math.degrees(math.atan2(math.hypot(x, y), z)), "°"),
                ("phi", math.degrees(math.atan2(y, x)), "°")]
    return [("X", x, "mm"), ("Y", y, "mm"), ("Z", z, "mm")]


NIVELES = {EventLog.LEVEL_INFO: ("niv_info", "#444444"),
           EventLog.LEVEL_WARN: ("niv_aviso", "#a06000"),
           EventLog.LEVEL_ERROR: ("niv_error", "#a4161a")}

# Enough to follow what happened, few enough that the widget stays quick. Six
# nodes publish here and some repeat while a condition holds, so an unbounded
# log becomes unreadable long before it becomes slow.
LOG_MAX = 500
CMD_MAX = 100

ANCHO_COLUMNA = 340
# El icono va en la barra de menus, asi que se mide contra ella y no contra el
# gusto de nadie: mas alto la estiraria, y una barra de menus mas alta por un
# adorno es sitio robado a lo que si se usa.
ALTO_ICONO_MENU = 18
# El registro se mide en LINEAS, no en pixeles: ocho lineas siguen siendo ocho
# en otra pantalla o con otro DPI, y un numero de pixeles no. Ocho bastan para
# seguir lo que acaba de pasar; lo anterior no se pierde -- se desplaza, y el
# registro entero sigue ahi. Todo lo que no ocupa esto se lo queda la pestana,
# que es donde de verdad hace falta el sitio.
LINEAS_REGISTRO = 8


# Donde va la salida de lo que esta ventana le pide al sistema -- reiniciar la
# capa, apagarlo. A un archivo y no a /dev/null: son ordenes que pueden fallar,
# y una que falla en silencio deja al operador con la capa muerta y sin una
# linea que explique por que.
REGISTRO_ORDENES = "/tmp/barc_ordenes.log"


def icono_del_programa():
    """El icono del programa, en todos los tamanos que hay.

    Se cargan TODOS y Qt elige el que le toque para cada sitio -- barra de
    titulo, lista de ventanas, cambiador de aplicacion. Darle uno solo y dejar
    que lo escale ensucia los bordes justo en los tamanos pequenos, que son los
    que mas se miran.

    Si falta el directorio, se devuelve un icono vacio y ya: quedarse sin icono
    es cosmetico, y una interfaz que no arranca por eso lo seria mucho menos.
    """
    icono = QIcon()
    try:
        from ament_index_python.packages import get_package_share_directory
        carpeta = os.path.join(get_package_share_directory("sim_gui"), "icons")
        for tamano in (16, 32, 48, 64, 128, 256, 512):
            ruta = os.path.join(carpeta, "brazo6dof_%d.png" % tamano)
            if os.path.exists(ruta):
                icono.addFile(ruta, QSize(tamano, tamano))
    except Exception:
        pass
    return icono


class SinRueda(QComboBox):
    """Un desplegable al que la rueda del raton no le cambia el valor.

    AHORA MISMO NO LO USA NADIE, y esta aqui a proposito. Los selectores de
    marco y sistema de coordenadas se van al menu de movimiento, que es quien
    los va a usar; esta clase se va con ellos. Borrarla mientras tanto seria
    tirar la leccion y volver a aprenderla con el primer QSpinBox del jog.

    Dentro de un area que se desplaza, la rueda sobre un desplegable cambia SU
    valor en vez de mover el panel. Aqui eso es cambiar de marco de referencia
    sin querer -- y con el, el significado de todos los numeros de al lado --
    por tener el raton encima mientras se busca otra cosa mas abajo.

    No es un riesgo teorico: paso usandolo, y por eso esta esto.

    El evento se IGNORA, no se consume: asi sube al area de scroll y el panel se
    mueve, que es lo que se estaba pidiendo. Para cambiar el valor se abre el
    desplegable y se elige, que es un gesto que nadie hace sin querer.

    Lo mismo hara falta en la fase 2 para las casillas numericas del jog: un
    QSpinBox tiene exactamente el mismo comportamiento con la rueda.
    """

    def wheelEvent(self, evento):
        evento.ignore()


def _mono(punto=9):
    f = QFont("monospace", punto)
    f.setStyleHint(QFont.TypeWriter)
    return f


class Modo(QGroupBox):
    """What the arm is doing, and what it will accept.

    The banner is deliberately smaller than the stop button. Both are coloured
    strips in the same column, and if they compete for the eye the one that
    matters in a hurry loses.

    Con una alarma bloqueante el banner dice ALARMA y su codigo, y se puede
    pulsar para ver de que va. Solo esa: es la que esta impidiendo mover, y las
    demas -- si las hay -- estan en su recuadro.
    """

    pulsado = pyqtSignal()

    def __init__(self, ajeno):
        super().__init__()
        self._ultimo = None
        self._ajeno = ajeno

        col = QVBoxLayout(self)
        col.setSpacing(4)

        self._banner = Pulsable()
        self._banner.clicked.connect(self._al_pulsar)
        self._banner.setAlignment(Qt.AlignCenter)
        f = QFont()
        f.setPointSize(11)
        f.setBold(True)
        self._banner.setFont(f)
        self._banner.setMinimumHeight(32)
        col.addWidget(self._banner)

        self._detalle = QLabel()
        self._detalle.setWordWrap(True)
        col.addWidget(self._detalle)

        self._permisos = QLabel()
        self._permisos.setStyleSheet("color: #666;")
        self._permisos.setWordWrap(True)
        col.addWidget(self._permisos)

        self.retraducir()

    def _bloqueante(self):
        st = self._ultimo
        return (st is not None and st.mode == SystemState.MODE_ALARM)

    def _al_pulsar(self):
        if self._bloqueante():
            self.pulsado.emit()

    def _pintar(self, texto, color):
        self._banner.setText(texto)
        self._banner.setStyleSheet(
            "background: %s; color: white; border-radius: 3px;" % color)

    def desconectado(self):
        self._ultimo = None
        self.retraducir()

    def actualizar(self, st):
        self._ultimo = st
        clave, color = MODOS.get(st.mode, (None, "#6c757d"))
        nombre = t(clave) if clave else t("modo_desconocido", n=st.mode)
        if st.mode == SystemState.MODE_ALARM:
            # El codigo va en el banner porque en ALARMA la pregunta deja de
            # ser "que hace" y pasa a ser "cual".
            nombre = t("modo_alarm_codigo", n=st.alarm_cause)
        self._banner.setCursor(Qt.PointingHandCursor if self._bloqueante()
                               else Qt.ArrowCursor)
        # TEACH sobrevive a un jog: el estado dice JOG y la sesion sigue
        # abierta, asi que se muestran los dos en vez de esconder uno.
        if st.base_mode == SystemState.MODE_TEACH and st.mode != SystemState.MODE_TEACH:
            nombre = "%s  ·  %s" % (nombre, t("ensenando_sufijo"))
        self._pintar(nombre, color)
        self._detalle.setText(self._ajeno(st.status_message))
        permitido = [t(c) for c, v in (("perm_jog", st.allow_jog),
                                       ("perm_metas", st.allow_goal),
                                       ("perm_rutas", st.allow_route)) if v]
        self._permisos.setText(t("permitido", que=", ".join(permitido)
                                 or t("permitido_nada")))

    def retraducir(self):
        self.setTitle(t("grupo_modo"))
        if self._ultimo is not None:
            self.actualizar(self._ultimo)
            return
        self._pintar(t("sin_conexion"), "#6c757d")
        self._detalle.setText(t("sin_conexion_det"))
        self._permisos.setText(t("permitido", que=t("permitido_scd")))


class Posicion(QGroupBox):
    """Donde esta la punta. Una linea, y en coordenadas de maquina.

    Compacta a proposito: en este menu interesa saber DONDE esta, no operar con
    ello. Elegir marco y sistema de coordenadas es del menu de movimiento, que
    es quien va a usarlos -- tenerlos aqui invitaba a cambiarlos sin querer y
    dejaba los numeros significando otra cosa sin que nada lo anunciase.

    Se lee de TF y no se calcula aqui: el numero de la pantalla sale de la misma
    transformada que usa el planificador, y no pueden discrepar sobre donde esta
    el brazo.
    """

    def __init__(self):
        super().__init__()
        self._referencia = ""

        col = QVBoxLayout(self)
        col.setSpacing(2)

        self._linea = QLabel()
        self._linea.setFont(_mono(10))
        col.addWidget(self._linea)

        self._nota = QLabel()
        self._nota.setStyleSheet("color: #888; font-size: 8pt;")
        col.addWidget(self._nota)

        self.retraducir()

    def mostrar(self, filas, nota):
        """filas: [(etiqueta, valor, unidad)] o None si no hay lectura."""
        if filas is None:
            self._linea.setText(t("sin_dato"))
            self._nota.setText(nota)
            return
        self._linea.setText("  ".join(
            "%s %7.1f" % (nombre, numero) for nombre, numero, _ in filas)
            + " " + filas[0][2])
        self._nota.setText(nota)

    def retraducir(self):
        self.setTitle(t("grupo_posicion"))
        if not self._linea.text():
            self._linea.setText(t("sin_dato"))
            self._nota.setText(t("sin_transformada"))


class Juntas(QGroupBox):
    """Donde esta cada junta, y que dice el brazo de su encoder.

    POSICION, NO VELOCIDAD NI ESFUERZO. Gazebo publica las tres y el brazo real
    solo puede reportar la primera; un panel que se llena en simulacion y se
    vacia en el banco esta disenado contra la maquina equivocada.

    Y el estado del encoder al lado, porque en el brazo real se puede
    desconectar uno solo. En el simulador nadie reporta nada, asi que salen
    todas iguales -- por el mismo motivo por el que el enlace no se cae si
    Gazebo esta en pie.

    «ok» SIGNIFICA QUE NADIE HA DICHO NADA. No que se haya comprobado. Y hoy el
    brazo solo puede hablar de UNA junta a la vez: `/arm_fault` lleva un fallo,
    no una lista. Cuando exista el firmware, la salud por junta merece un
    mensaje propio; esta pantalla ya lo esta pidiendo.
    """

    def __init__(self):
        super().__init__()
        self._filas = {}
        self._orden = []

        col = QVBoxLayout(self)
        col.setSpacing(2)
        self._rejilla = QGridLayout()
        self._rejilla.setHorizontalSpacing(6)
        self._rejilla.setVerticalSpacing(1)
        col.addLayout(self._rejilla)

        self._nota = QLabel()
        self._nota.setStyleSheet("color: #888; font-size: 8pt;")
        self._nota.setWordWrap(True)
        col.addWidget(self._nota)

        self.retraducir()

    def _fila(self, nombre, indice):
        """Se crean segun llegan: los nombres los pone /joint_states, no esto."""
        etiqueta = QLabel(nombre.replace("joint_", "J"))
        etiqueta.setStyleSheet("color: #666;")
        etiqueta.setFont(_mono())
        valor = QLabel()
        valor.setFont(_mono(10))
        valor.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
        grados = QLabel("°")
        grados.setStyleSheet("color: #666;")
        grados.setFont(_mono())
        estado = QLabel()
        estado.setFont(_mono(8))
        self._rejilla.addWidget(etiqueta, indice, 0)
        self._rejilla.addWidget(valor, indice, 1)
        self._rejilla.addWidget(grados, indice, 2)
        self._rejilla.addWidget(estado, indice, 3)
        self._rejilla.setColumnStretch(1, 1)
        self._rejilla.setColumnStretch(3, 1)
        self._filas[nombre] = (valor, estado)
        self._orden.append(nombre)
        return self._filas[nombre]

    def actualizar(self, lecturas):
        """lecturas: [(nombre, grados, fallo_o_None), ...] o None."""
        if not lecturas:
            self._nota.setText(t("sin_juntas"))
            for valor, estado in self._filas.values():
                valor.setText(t("sin_dato"))
                estado.setText("")
            return
        self._nota.setText(t("juntas_nota"))
        for nombre, grados, fallo in lecturas:
            fila = self._filas.get(nombre)
            if fila is None:
                fila = self._fila(nombre, len(self._orden))
            valor, estado = fila
            valor.setText("%7.2f" % grados)
            clave, color = ENCODER.get(fallo, ("enc_ok", "#888888"))
            estado.setText(t(clave))
            estado.setStyleSheet("color: %s;" % color)

    def retraducir(self):
        self.setTitle(t("grupo_juntas"))
        if not self._filas:
            self._nota.setText(t("sin_juntas"))


class Nodos(QGroupBox):
    """Quien esta vivo. Detras del interruptor de avanzado.

    Escuchar los latidos NO convierte esto en un segundo vigilante: aqui no se
    juzga ni se alarma, solo se ensena. Quien decide si un nodo ausente es un
    problema -- y con que severidad -- sigue siendo system_watchdog, y esta
    ventana se entera por la alarma como todo el mundo.
    """

    def __init__(self):
        super().__init__()
        self._lineas = QLabel()
        self._lineas.setFont(_mono(8))
        self._lineas.setTextFormat(Qt.RichText)
        col = QVBoxLayout(self)
        col.setSpacing(2)
        col.addWidget(self._lineas)
        self.retraducir()

    def actualizar(self, nodos):
        if not nodos:
            self._lineas.setText(t("sin_dato"))
            return
        fuera = []
        for nombre, estado, detalle, vivo in nodos:
            if vivo:
                clave, color = ESTADOS_NODO.get(estado, ("nodo_ok", "#444444"))
            else:
                clave, color = "nodo_ausente", "#a4161a"
            texto = "%s <span style='color:%s'>%s</span>" % (nombre, color, t(clave))
            if vivo and detalle:
                texto += " <span style='color:#888'>%s</span>" % detalle
            fuera.append(texto)
        self._lineas.setText("<br>".join(fuera))

    def retraducir(self):
        self.setTitle(t("grupo_nodos"))


class Enlace(QGroupBox):
    """Si el brazo contesta, bajo que marco se conduce, y que hacer si no.

    Sin enlace el sistema ya no autoriza nada -- de eso se encarga mode_manager,
    no esta ventana -- asi que aqui no hace falta bloquear nada: hace falta
    DECIR COMO ARREGLARLO. En el brazo real es normal empezar sin enlace, y no
    pide mas accion que conectarse a su red y esperar.

    El texto depende de contra que se este hablando. En el simulador un enlace
    caido significa que Gazebo se fue, y mandar ahi al operador a buscar un WiFi
    seria mandarle a por algo que no existe.
    """

    def __init__(self, deployment, red):
        super().__init__()
        self._ultimo = None
        self._deployment = deployment
        self._red = red
        col = QVBoxLayout(self)
        col.setSpacing(2)

        self._enlace = QLabel()
        col.addWidget(self._enlace)
        self._boton = QLabel()
        self._boton.setStyleSheet("color: #a4161a; font-weight: bold;")
        self._boton.setVisible(False)
        col.addWidget(self._boton)
        self._marco = QLabel()
        self._marco.setStyleSheet("color: #666;")
        col.addWidget(self._marco)

        self._edad = QLabel()
        self._edad.setStyleSheet("color: #888; font-size: 8pt;")
        col.addWidget(self._edad)

        self._como = QLabel()
        self._como.setWordWrap(True)
        self._como.setStyleSheet(
            "background: #fff3cd; color: #5c4400; border: 1px solid #d9a520;"
            " border-radius: 3px; padding: 4px;")
        self._como.setVisible(False)
        col.addWidget(self._como)

        self.retraducir()

    def desconectado(self):
        self._ultimo = None
        self.retraducir()

    def edad(self, segundos):
        """Cuanto hace del ultimo estado. Solo se escribe si ya se noto tarde.

        Mientras el sistema publica, esto vale siempre lo mismo -- el periodo --
        y una linea que dice lo mismo a todas horas se deja de leer. Aparece
        cuando empieza a significar algo.
        """
        if segundos is None or segundos < 1.5:
            self._edad.setVisible(False)
            return
        self._edad.setText(t("enlace_desde", s="%.0f s" % segundos))
        self._edad.setVisible(True)

    def actualizar(self, st):
        self._ultimo = st
        self._enlace.setText(t("enlace_ok") if st.link_ok else t("enlace_no"))
        self._enlace.setStyleSheet("color: #2d6a4f;" if st.link_ok
                                   else "color: #a4161a; font-weight: bold;")
        # Solo cuando esta pulsado: una linea que dice "no pulsado" a todas
        # horas es una linea que se deja de leer.
        # Se esconde, no se vacia: una etiqueta vacia sigue ocupando su linea y
        # deja un hueco que parece que falta algo.
        self._boton.setText(t("paro_fisico"))
        self._boton.setVisible(st.estop_hw)
        # Solo cuando falta: unas instrucciones de conexion permanentes son
        # ruido el 99 % del tiempo y dejan de leerse para el 1 % que importa.
        self._como.setText(self._como_conectar())
        self._como.setVisible(not st.link_ok)
        self._marco.setText(t("marco_activo", f=st.active_frame))

    def _como_conectar(self):
        if self._deployment == "sim":
            return t("enlace_como_sim")
        return t("enlace_como_real", red=self._red)

    def retraducir(self):
        self.setTitle(t("grupo_enlace"))
        self._como.setText(self._como_conectar())
        if self._ultimo is not None:
            self.actualizar(self._ultimo)
            return
        self._enlace.setText(t("sin_conexion"))
        self._enlace.setStyleSheet("color: #6c757d;")
        self._boton.setVisible(False)
        self._marco.setText("")
        self._edad.setVisible(False)
        # Sin estado tampoco se sabe si hay enlace, asi que no se afirma que
        # falte: se calla hasta que alguien lo diga.
        self._como.setVisible(False)


class Pulsable(QLabel):
    """Una etiqueta que avisa cuando la pulsan."""

    clicked = pyqtSignal()

    def mousePressEvent(self, evento):
        self.clicked.emit()
        super().mousePressEvent(evento)


class DialogoAlarmas(QDialog):
    """La burbuja: que hay levantado, con codigo, causa y remedio.

    NO ES MODAL, y no por comodidad. Un dialogo modal -- o uno con `Qt.Popup`,
    que agarra el raton -- se come el primer clic que le llegue: el operador
    pulsaria el paro y solo conseguiria cerrar esta ventana. Un paro a dos
    clics no es un paro. Asi que esta se queda abierta, se puede mover, y no le
    quita el primer clic a nadie.
    """

    def __init__(self, padre, al_borrar, al_reiniciar, hay_reinicio, ajeno):
        super().__init__(padre)
        self._ajeno = ajeno
        self.setWindowFlags(Qt.Tool | Qt.WindowTitleHint | Qt.WindowCloseButtonHint)
        self.setModal(False)
        self.resize(420, 320)

        col = QVBoxLayout(self)

        self._scroll = QScrollArea()
        self._scroll.setWidgetResizable(True)
        self._cuerpo = QLabel()
        self._cuerpo.setWordWrap(True)
        self._cuerpo.setTextFormat(Qt.RichText)
        self._cuerpo.setAlignment(Qt.AlignTop)
        self._cuerpo.setMargin(6)
        self._scroll.setWidget(self._cuerpo)
        col.addWidget(self._scroll, 1)

        fila = QHBoxLayout()
        self._borrar = QPushButton()
        self._borrar.clicked.connect(al_borrar)
        fila.addWidget(self._borrar)
        self._reiniciar = QPushButton()
        self._reiniciar.clicked.connect(al_reiniciar)
        self._reiniciar.setVisible(hay_reinicio)
        fila.addWidget(self._reiniciar)
        fila.addStretch(1)
        self._cerrar = QPushButton()
        self._cerrar.clicked.connect(self.hide)
        fila.addWidget(self._cerrar)
        col.addLayout(fila)

        self._alarmas = []
        self.retraducir()

    def mostrar(self, alarmas):
        """alarmas: lista de sim_interfaces/Alarm. Se guarda para repintar."""
        self._alarmas = list(alarmas)
        self._pintar()

    def _pintar(self):
        if not self._alarmas:
            self._cuerpo.setText("<i>%s</i>" % t("alarmas_ninguna"))
            return
        trozos = []
        for a in self._alarmas:
            clave_sev, color = SEVERIDADES.get(a.severity, ("sev_bloqueante", "#a4161a"))
            causa = t(ALARMAS.get(a.cause, "al_otro"))
            bloque = ["<b>%s</b> &mdash; %s "
                      "<span style='color:%s'>[%s]</span>"
                      % (t("alarma_cabecera", n=a.cause), causa, color,
                         t(clave_sev))]
            # detalle y accion los redacta quien levanto la alarma; se traducen
            # por el traductor del sistema, no por textos.py.
            if a.detail:
                bloque.append(self._ajeno(a.detail))
            if a.action:
                bloque.append("<i>%s</i>" % self._ajeno(a.action))
            trozos.append("<br>".join(bloque))
        self._cuerpo.setText("<hr>".join(trozos))

    def retraducir(self):
        self.setWindowTitle(t("dialogo_alarmas"))
        self._borrar.setText(t("alarma_borrar"))
        self._reiniciar.setText(t("alarma_reiniciar"))
        self._cerrar.setText(t("boton_cerrar"))
        self._pintar()


class Alarmas(QGroupBox):
    """Cuantas hay y de que gravedad. El detalle, al pulsar.

    Ocupa SIEMPRE el mismo sitio, tenga o no algo que decir. El bloque que habia
    antes aparecia y desaparecia, y con el crecia la ventana hasta salirse de la
    pantalla justo cuando algo iba mal -- que es cuando menos falta hace ir
    persiguiendo bordes.
    """

    pulsada = pyqtSignal()

    def __init__(self):
        super().__init__()
        self._alarmas = []
        col = QVBoxLayout(self)
        col.setSpacing(2)

        self._cuenta = Pulsable()
        self._cuenta.setAlignment(Qt.AlignCenter)
        self._cuenta.setMinimumHeight(30)
        self._cuenta.setCursor(Qt.PointingHandCursor)
        self._cuenta.clicked.connect(self.pulsada)
        f = QFont()
        f.setBold(True)
        self._cuenta.setFont(f)
        col.addWidget(self._cuenta)

        self._pista = QLabel()
        self._pista.setStyleSheet("color: #888; font-size: 8pt;")
        self._pista.setAlignment(Qt.AlignCenter)
        col.addWidget(self._pista)

        self.retraducir()

    def actualizar(self, alarmas):
        self._alarmas = list(alarmas)
        self._pintar()

    def _pintar(self):
        n = len(self._alarmas)
        if n == 0:
            self._cuenta.setText(t("alarmas_ninguna"))
            self._cuenta.setStyleSheet("color: #888;")
            self._pista.setText("")
            return
        # El color lo manda la PEOR: una lista con un aviso y un bloqueo no es
        # amarilla, porque hay algo que esta impidiendo mover el brazo.
        if any(a.severity == SystemState.SEVERITY_DEENERGISE for a in self._alarmas):
            fondo = "#6a040f"
        elif all(a.severity == SystemState.SEVERITY_NOTICE for a in self._alarmas):
            fondo = "#d9a520"
        else:
            fondo = "#a4161a"
        letra = "#000000" if fondo == "#d9a520" else "#ffffff"
        self._cuenta.setText(t("alarmas_hay", n=n))
        self._cuenta.setStyleSheet(
            "background: %s; color: %s; border-radius: 3px;" % (fondo, letra))
        self._pista.setText(t("alarmas_ver"))

    def retraducir(self):
        self.setTitle(t("grupo_alarmas"))
        self._pintar()


class Paro(QPushButton):
    """Global. Not part of any tab, never disabled by anything.

    A stop you have to go and find in a tab is not a stop, and one that can be
    greyed out is not one either. It is also the only control here whose LABEL
    comes from state rather than from what it does: engaged, it becomes the way
    back.
    """

    ROJO = ("QPushButton { background: #a4161a; color: white; font-size: 14pt;"
            " font-weight: bold; border: none; border-radius: 4px; }"
            "QPushButton:hover { background: #c1272d; }")
    VERDE = ("QPushButton { background: #2d6a4f; color: white; font-size: 14pt;"
             " font-weight: bold; border: none; border-radius: 4px; }"
             "QPushButton:hover { background: #3d8a66; }")

    def __init__(self, al_pulsar):
        super().__init__()
        self.setMinimumHeight(56)
        self.clicked.connect(al_pulsar)
        self._enclavado = False
        self.retraducir()

    def actualizar(self, st):
        if st.estop_latched == self._enclavado:
            return
        self._enclavado = st.estop_latched
        self.retraducir()

    def retraducir(self):
        self.setText(t("rearmar") if self._enclavado else t("paro"))
        self.setStyleSheet(self.VERDE if self._enclavado else self.ROJO)


class Registro(QWidget):
    """What the system has been saying. Six nodes publish here.

SE MUESTRA TODO, SIEMPRE. No hay filtro: ocho lineas caben de sobra en la
    memoria de nadie, el resto se desplaza, y un selector que se queda puesto en
    "solo errores" esconde justo la linea que explicaba el error.

    Two kinds of line land here and they are kept apart on purpose:

      de otro nodo   llega ya redactada y se guarda EL ORIGINAL, nunca lo que
                     se mostro: al cambiar de idioma se vuelve a traducir
                     entera, incluido lo que ya estaba escrito.
      propia         se guarda como clave y argumentos. Misma idea, otra
                     fuente: esta se redacta aqui y aquella la redacta un nodo.

    Guardar lo mostrado en vez del original dejaria medio panel en el idioma
    anterior, que es exactamente lo que parece un fallo aunque no lo sea.
    """

    def __init__(self, ajeno):
        super().__init__()
        self._ajeno = ajeno
        col = QVBoxLayout(self)
        col.setContentsMargins(0, 0, 0, 0)
        col.setSpacing(2)

        self._vista = QTextEdit()
        self._vista.setReadOnly(True)
        # Ajusta en vez de desplazar en horizontal: en una columna estrecha, un
        # registro que hay que arrastrar de lado no se lee.
        self._vista.setLineWrapMode(QTextEdit.WidgetWidth)
        fuente = _mono(8)
        self._vista.setFont(fuente)
        # Alto fijo, calculado de la fuente: el interlineado por las lineas que
        # se quieren ver, mas lo que el marco y el margen se comen.
        marco = 2 * (self._vista.frameWidth() + int(self._vista.document().documentMargin()))
        self._vista.setFixedHeight(
            QFontMetrics(fuente).lineSpacing() * LINEAS_REGISTRO + marco)
        col.addWidget(self._vista)

        self._lineas = []
        self.retraducir()

    # ---- entradas ----------------------------------------------------
    def anadir(self, msg):
        self._guardar((msg.level, msg.source, msg.text, None, None))

    def anadir_propia(self, nivel, clave, fmt):
        self._guardar((nivel, "gui", None, clave, fmt or {}))

    def _guardar(self, linea):
        self._lineas.append(linea)
        if len(self._lineas) > LOG_MAX:
            del self._lineas[:len(self._lineas) - LOG_MAX]
        self._escribir(*linea)

    # ---- pintado -----------------------------------------------------
    def _escribir(self, nivel, fuente, texto, clave, fmt):
        etiqueta, color = NIVELES.get(nivel, ("niv_info", "#444444"))
        cuerpo = t(clave, **fmt) if clave else self._ajeno(texto)
        # El nivel solo se escribe en avisos y errores. La informativa es el
        # caso comun y etiquetarla gasta un ancho que en esta columna no sobra;
        # pero dejar la distincion SOLO en el color la pierde en cuanto alguien
        # no lo distingue o mira de reojo.
        marca = "" if nivel == EventLog.LEVEL_INFO else " " + t(etiqueta)
        barra = self._vista.verticalScrollBar()
        pegado = barra.value() >= barra.maximum() - 4
        self._vista.append(
            '<span style="color:#888">%s</span>'
            '<span style="color:%s"><b>%s</b>  %s</span>'
            % (fuente, color, marca, cuerpo))
        # Solo seguir el final si el operador ya estaba en el final: si esta
        # leyendo algo mas arriba, arrastrarlo es quitarle lo que miraba.
        if pegado:
            barra.setValue(barra.maximum())

    def _repintar(self):
        self._vista.clear()
        for linea in self._lineas:
            self._escribir(*linea)

    def vaciar(self):
        """Vaciarlo es una orden de la ventana (`/clear`), no un boton.

        Un boton ahi arriba se pulsa sin querer y se lleva por delante lo que
        acababa de pasar. Escribir /clear no se hace sin querer.
        """
        self._lineas = []
        self._vista.clear()

    def retraducir(self):
        self._repintar()


class _Linea(QLineEdit):
    """La caja de texto, con historial en las flechas."""

    def __init__(self, historial):
        super().__init__()
        self._historial = historial
        self._i = None

    def keyPressEvent(self, evento):
        if evento.key() == Qt.Key_Up and self._historial:
            self._i = len(self._historial) - 1 if self._i is None else max(0, self._i - 1)
            self.setText(self._historial[self._i])
            return
        if evento.key() == Qt.Key_Down and self._historial:
            if self._i is None:
                return
            self._i += 1
            if self._i >= len(self._historial):
                self._i = None
                self.clear()
            else:
                self.setText(self._historial[self._i])
            return
        self._i = None
        super().keyPressEvent(evento)


class Comando(QWidget):
    """La linea de comando, como la de bCNC.

    Da acceso al vocabulario ENTERO de input_router sin tener que haber
    construido antes su panel: escribir `goto ruta/p1` es lo mismo que pulsar el
    boton que algun dia habra, y hoy el boton no existe.

    NO COMPLETA NI VALIDA. La lista de ordenes que existen la tiene
    input_router, y tenerla tambien aqui seria una segunda copia que se queda
    vieja en silencio: la interfaz acabaria ofreciendo una orden retirada, o
    escondiendo una nueva. Lo que se escribe se manda tal cual, y si no existe,
    el motivo aparece en el registro. Que input_router publique su vocabulario
    es lo que haria posible completar sin mentir.

    LO QUE EMPIEZA POR / ES DE ESTA VENTANA y no sale de aqui. Son cosas de la
    pantalla, no del brazo -- /clear vacia el registro -- y separarlas por el
    prefijo evita la duda de si `clear` iba a borrar el log o una alarma.
    """

    def __init__(self, enviar, local):
        super().__init__()
        self._enviar = enviar
        self._local = local
        self._historial = []

        col = QVBoxLayout(self)
        col.setContentsMargins(0, 0, 0, 0)
        col.setSpacing(2)

        self._linea = _Linea(self._historial)
        self._linea.setFont(_mono())
        self._linea.returnPressed.connect(self._mandar)
        col.addWidget(self._linea)
        self.retraducir()

    def _mandar(self):
        texto = self._linea.text().strip()
        if not texto:
            return
        self._historial.append(texto)
        if len(self._historial) > CMD_MAX:
            del self._historial[:len(self._historial) - CMD_MAX]
        # La caja se vacia porque el texto se fue, que es lo unico que esta
        # ventana sabe de verdad. Si la orden se acepta se vera en el estado, y
        # si se rechaza, en el registro: aqui no se anuncia ninguna de las dos.
        self._linea.clear()
        # La barra es de la ventana. Se mira ANTES de mandar nada, para que un
        # /loquesea mal escrito no acabe pidiendole al brazo una orden que no
        # existe: seria un rechazo correcto y una explicacion confusa.
        if self._local(texto):
            return
        accion, _, argumento = texto.partition(" ")
        self._enviar(accion, argumento.strip())

    def retraducir(self):
        self._linea.setPlaceholderText(t("cmd_pista"))
        self._linea.setToolTip(t("cmd_ayuda"))


class Lienzo(QFrame):
    """El hueco de la vista 3D. En esta version, RViz va en ventana APARTE.

    Empotrarlo desde Python no se puede, y esta medido: RViz2 no tiene bindings
    -- `rviz_common` es C++ -- asi que solo quedaba reparentar su ventana X, y
    el gestor se la lleva de vuelta a su propio marco en cuanto la sesion esta
    sana. Parecio funcionar un rato porque mutter estaba averiado ese dia.

    La otra via, un servidor X anidado (Xephyr), si empotra, pero cuesta ~150 %
    de CPU y 20 fps contra los 12 % y 30 fps de RViz nativo: pierde la
    aceleracion por hardware.

    Lo correcto es un RenderPanel de rviz_common dentro de la ventana, y eso
    exige C++. Probado: 8-12 % de CPU, hardware, y control sobre los displays
    -- se puede apagar el arbol TF, cosa imposible con RViz en otro proceso.
    Ese es el motivo de que esta GUI se este migrando y de que este modulo sea
    temporal.

    Mientras tanto: se lanza RViz al lado y se dice que va aparte, en vez de
    fingir un empotrado que no ocurre.
    """

    def __init__(self, config, lanzar):
        super().__init__()
        self._config = config
        self._proc = None

        self.setFrameShape(QFrame.StyledPanel)
        self.setStyleSheet("QFrame { background: #2b2b2b; }")
        col = QVBoxLayout(self)
        self._aviso = QLabel()
        self._aviso.setAlignment(Qt.AlignCenter)
        self._aviso.setStyleSheet("color: #777;")
        col.addWidget(self._aviso)
        self.retraducir()

        if lanzar and config and os.path.exists(config):
            try:
                self._proc = subprocess.Popen(
                    ["rviz2", "-d", config],
                    stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            except OSError:
                # No esta instalado. La ventana funciona igual: mirar el brazo
                # es una comodidad, el estado y el paro no dependen de ella.
                self._proc = None

    def cerrar(self):
        """RViz se lanzo desde aqui, asi que se va con esta ventana."""
        if self._proc is not None and self._proc.poll() is None:
            self._proc.terminate()

    def retraducir(self):
        self._aviso.setText("%s\n\n%s" % (t("lienzo_titulo"), t("lienzo_aparte")))


class Ventana(QMainWindow):

    def __init__(self, bridge):
        super().__init__()
        self._bridge = bridge
        self._ultimo = None
        self._tcp = None

        # Antes de construir nada: los widgets piden su texto al nacer.
        t.cambiar(bridge.language)

        self.resize(1180, 780)
        self._menus()

        partido = QSplitter(Qt.Horizontal)
        partido.addWidget(self._columna())
        self._lienzo = Lienzo(self._bridge.rviz_config, self._bridge.embed_rviz)
        partido.addWidget(self._lienzo)
        partido.setStretchFactor(1, 1)
        partido.setSizes([ANCHO_COLUMNA, 800])
        self.setCentralWidget(partido)

        # Como en bCNC: la lectura sigue ahi cuando cambias de pestana, que es
        # justo cuando el panel deja de verse.
        self._esquina = QLabel()
        self._esquina.setFont(_mono(9))
        self.statusBar().addPermanentWidget(self._esquina)

        bridge.system_state.connect(self._on_state)
        bridge.event_logged.connect(self._registro.anadir)
        bridge.local_logged.connect(self._registro.anadir_propia)
        bridge.connection_changed.connect(self._on_connection)
        bridge.translations_ready.connect(self._repintar_ajeno)
        bridge.joints_changed.connect(self._juntas.actualizar)
        bridge.tcp_changed.connect(self._on_tcp)
        bridge.nodes_changed.connect(self._on_nodes)
        bridge.alarms_changed.connect(self._on_alarms)

        # Se construye una vez y se esconde: crearlo en cada clic perderia el
        # sitio al que el operador lo haya movido.
        self._condiciones = []
        self._dialogo = DialogoAlarmas(self,
                                       lambda: self._bridge.request("clear_alarm"),
                                       self._reiniciar_capa,
                                       bool(self._bridge.restart_command),
                                       self._bridge.texto)
        self._activas = []

        self.retraducir()

    # ------------------------------------------------------------------
    def _menus(self):
        # El icono, a la izquierda de los menus y en su misma fila. El nombre no
        # se repite aqui: ya lo lleva la barra de titulo, y decir dos veces lo
        # mismo a dos centimetros gasta sitio sin anadir nada.
        marca = QLabel()
        marca.setContentsMargins(6, 0, 6, 0)
        pixmap = icono_del_programa().pixmap(QSize(ALTO_ICONO_MENU, ALTO_ICONO_MENU))
        if not pixmap.isNull():
            marca.setPixmap(pixmap)
        self.menuBar().setCornerWidget(marca, Qt.TopLeftCorner)

        self._m_archivo = self.menuBar().addMenu("")
        self._a_salir = QAction(self)
        self._a_salir.setShortcut("Ctrl+Q")
        self._a_salir.triggered.connect(self.close)

        self._m_idioma = self._m_archivo.addMenu("")
        grupo = QActionGroup(self)
        grupo.setExclusive(True)
        self._a_idiomas = {}
        for codigo in IDIOMAS:
            accion = QAction(NOMBRE_IDIOMA[codigo], self, checkable=True)
            accion.setChecked(codigo == t.idioma)
            # `codigo=codigo` ata el valor de ESTA vuelta. Sin eso, las dos
            # acciones comparten la ultima y las dos cambian al mismo idioma.
            accion.triggered.connect(
                lambda _, codigo=codigo: self._cambiar_idioma(codigo))
            grupo.addAction(accion)
            self._m_idioma.addAction(accion)
            self._a_idiomas[codigo] = accion

        self._m_archivo.addSeparator()
        self._m_archivo.addAction(self._a_salir)

        self._m_ayuda = self.menuBar().addMenu("")
        self._a_acerca = QAction(self)
        self._a_acerca.triggered.connect(self._acerca)
        self._m_ayuda.addAction(self._a_acerca)

    def _columna(self):
        """El ribbon, el paro, el registro y la linea de comando. Un solo ancho.

        El paro va FUERA del ribbon a proposito: no depende del contexto en el
        que estes trabajando, y tener que cambiar de pestana para pararlo seria
        exactamente el fallo que un paro existe para no tener.
        """
        w = QWidget()
        w.setMaximumWidth(ANCHO_COLUMNA)
        w.setSizePolicy(QSizePolicy.Fixed, QSizePolicy.Preferred)
        col = QVBoxLayout(w)
        col.setContentsMargins(2, 2, 2, 2)
        col.setSpacing(6)

        self._ribbon = QTabWidget()
        self._ribbon.setDocumentMode(True)
        self._ribbon.addTab(self._con_scroll(self._pestana_estado()), "")
        col.addWidget(self._ribbon, 1)

        # Todo lo que va debajo de esta linea es permanente: no cambia al
        # cambiar de pestana y no se desplaza con el scroll. La raya lo dice
        # sin tener que explicarlo -- un hueco solo se lee como un hueco.
        raya = QFrame()
        raya.setFrameShape(QFrame.HLine)
        raya.setFrameShadow(QFrame.Sunken)
        col.addSpacing(2)
        col.addWidget(raya)
        col.addSpacing(2)

        # Encima del paro y fuera del ribbon, por lo mismo que el paro: son
        # ordenes de la maquina, no de la pestana en la que estes.
        botones = QHBoxLayout()
        botones.setSpacing(4)
        self._b_home = QPushButton()
        self._b_home.clicked.connect(lambda: self._bridge.request("home"))
        botones.addWidget(self._b_home)
        self._b_cero = QPushButton()
        self._b_cero.clicked.connect(self._cero_pulsado)
        botones.addWidget(self._b_cero)
        col.addLayout(botones)

        self._paro = Paro(self._paro_pulsado)
        col.addWidget(self._paro)

        self._registro = Registro(self._bridge.texto)
        col.addWidget(self._registro)

        self._comando = Comando(self._bridge.request, self._comando_local)
        col.addWidget(self._comando)
        return w

    @staticmethod
    def _con_scroll(contenido):
        """El contenido de una pestana se desplaza; el marco no crece.

        Sin esto, un panel que aparece -- una alarma, mas juntas, lo que sea --
        estira la ventana, y la ventana acaba saliendose de la pantalla justo
        cuando algo va mal. La ventana manda sobre su contenido, no al reves.
        """
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setFrameShape(QFrame.NoFrame)
        scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        scroll.setWidget(contenido)
        return scroll

    def _pestana_estado(self):
        w = QWidget()
        col = QVBoxLayout(w)
        col.setContentsMargins(4, 6, 4, 4)
        col.setSpacing(6)

        self._modo = Modo(self._bridge.texto)
        self._modo.pulsado.connect(self._ver_alarma_bloqueante)
        col.addWidget(self._modo)

        self._alarmas = Alarmas()
        self._alarmas.pulsada.connect(self._ver_alarmas)
        col.addWidget(self._alarmas)

        # El enlace y la actividad van antes que la posicion: este menu dice
        # como esta el brazo, y donde esta es secundario aqui.
        self._enlace = Enlace(self._bridge.deployment, self._bridge.arm_network)
        col.addWidget(self._enlace)

        self._posicion = Posicion()
        col.addWidget(self._posicion)

        self._juntas = Juntas()
        col.addWidget(self._juntas)

        # Los nodos son diagnostico: util cuando algo va mal, ruido el resto
        # del tiempo. Detras de un interruptor en vez de fuera del programa.
        self._avanzado = QCheckBox()
        self._avanzado.toggled.connect(self._mostrar_avanzado)
        col.addWidget(self._avanzado)

        self._nodos = Nodos()
        self._nodos.setVisible(False)
        col.addWidget(self._nodos)

        col.addStretch(1)
        return w

    def _mostrar_avanzado(self, visible):
        self._nodos.setVisible(visible)

    # ------------------------------------------------------------------
    def _cambiar_idioma(self, codigo):
        if not t.cambiar(codigo):
            return
        # El puente tiene que saberlo antes de repintar: la cache va por
        # (texto, idioma), asi que la primera pasada pide lo que le falte y
        # `translations_ready` trae la segunda.
        self._bridge.set_language(codigo)
        self.retraducir()

    def retraducir(self):
        # Contra el simulador el programa se llama BARC Sim. No esta escrito
        # aqui: lo dice `deployment`, porque este mismo programa es el que va a
        # correr contra el brazo real.
        clave = "titulo_sim" if self._bridge.deployment == "sim" else "titulo"
        self.setWindowTitle(t(clave))
        self._m_archivo.setTitle(t("menu_archivo"))
        self._m_idioma.setTitle(t("menu_idioma"))
        self._a_salir.setText(t("menu_salir"))
        self._m_ayuda.setTitle(t("menu_ayuda"))
        self._a_acerca.setText(t("menu_acerca"))
        self._a_idiomas[t.idioma].setChecked(True)
        self._ribbon.setTabText(0, t("pestana_estado"))

        self._b_home.setText(t("boton_home"))
        self._b_home.setToolTip(t("home_ayuda"))
        self._b_cero.setText(t("boton_cero"))
        self._b_cero.setToolTip(t("cero_ayuda"))
        self._avanzado.setText(t("avanzado"))

        for hijo in (self._modo, self._alarmas, self._enlace,
                     self._posicion, self._juntas, self._nodos, self._paro,
                     self._registro, self._comando, self._lienzo,
                     self._dialogo):
            hijo.retraducir()

        self._barra_estado()

    def _barra_estado(self):
        if self._ultimo is None:
            self.statusBar().showMessage(
                t("sin_estado") if self._bridge.ever_connected else t("esperando"))
            return
        # Vacia cuando hay estado: el marco lo dice el panel de Enlace, y
        # repetirlo aqui solo ensena a no mirar ninguno de los dos.
        self.statusBar().clearMessage()

    # ------------------------------------------------------------------
    def _on_tcp(self, lectura):
        self._tcp = lectura
        self._refrescar_posicion()

    def _on_alarms(self, msg):
        self._condiciones = list(msg.alarms)
        self._refrescar_alarmas()

    def _refrescar_alarmas(self):
        """Lo que hay que atender: lo que pasa AHORA y lo que queda por borrar.

        Son dos cosas distintas y hacen falta las dos. `/active_alarms` dice que
        condiciones se ven en este instante; SystemState dice cual esta
        LEVANTADA. Cuando una condicion se va -- se relanza el nodo que faltaba
        -- la lista se vacia pero la alarma sigue en pie esperando un
        clear_alarm, porque este sistema no da por visto un fallo solo porque
        haya dejado de ocurrir.
        
        Alimentar el recuadro de la lista a secas hacia que dijese "sin
        alarmas" con una alarma puesta y el brazo esperando que alguien la
        borrase. Se muestran las dos, sin repetir la que este en ambas.
        """
        mostrar = list(self._condiciones)
        st = self._ultimo
        if st is not None and st.alarm_cause != SystemState.ALARM_NONE:
            if not any(a.cause == st.alarm_cause for a in mostrar):
                levantada = Alarm()
                levantada.cause = st.alarm_cause
                levantada.severity = st.alarm_severity
                levantada.detail = st.alarm_detail
                levantada.action = st.alarm_action
                mostrar.append(levantada)
        self._activas = mostrar
        self._alarmas.actualizar(mostrar)
        # Si ya esta abierto, se refresca solo: una burbuja abierta que no se
        # entera de que la alarma cambio es peor que no tenerla.
        if self._dialogo.isVisible():
            self._dialogo.mostrar(mostrar)

    def _ver_alarmas(self):
        self._dialogo.mostrar(self._activas)
        self._dialogo.show()
        self._dialogo.raise_()

    def _ver_alarma_bloqueante(self):
        """Desde el banner: solo la que esta impidiendo mover.

        Las demas, si las hay, estan en su recuadro. Meterlas todas aqui
        confundiria "por que no se mueve" con "que mas pasa".
        """
        bloqueantes = [a for a in self._activas
                       if a.severity != SystemState.SEVERITY_NOTICE]
        self._dialogo.mostrar(bloqueantes or self._activas)
        self._dialogo.show()
        self._dialogo.raise_()

    def _on_nodes(self, nodos):
        self._nodos.actualizar(nodos)
        self._enlace.edad(self._bridge.segundos_sin_estado())

    def _refrescar_posicion(self):
        """Se cuenta una vez y se pinta en los dos sitios.

        El panel y la esquina tienen que decir lo mismo; calcularlo dos veces
        es como acaban diciendo cosas distintas.
        """
        # Absoluto y cartesiano, siempre. Elegir marco y sistema es del menu de
        # movimiento, que es quien va a usarlos; aqui solo se dice donde esta.
        # La maquinaria de convertir sigue existiendo -- `_coordenadas` -- y la
        # usara ese menu cuando llegue.
        relativo, sistema = False, CARTESIANO

        if self._tcp is None:
            self._posicion.mostrar(None, t("sin_transformada"))
            self._esquina.setText(t("sin_dato"))
            return

        referencia, x, y, z = self._tcp[0], self._tcp[1], self._tcp[2], self._tcp[3]
        filas = _coordenadas((x, y, z), [0, 0, 0], relativo, sistema)
        nota = t("referido_a", f=referencia)

        self._posicion.mostrar(filas, nota)
        self._esquina.setText("  ".join(
            "%s %8.1f %s" % (nombre, numero, unidad) for nombre, numero, unidad in filas))

    def _comando_local(self, texto):
        """Las ordenes de la ventana. Devuelve True si la atendio ella.

        No se reenvia lo que no reconoce: el prefijo / dice "esto es de la
        pantalla", y mandarlo al brazo de todas formas convertiria una errata
        en un rechazo de input_router, que explica otra cosa.
        """
        if not texto.startswith("/"):
            return False
        nombre = texto[1:].strip().lower()
        if nombre == "clear":
            self._registro.vaciar()
            return True
        self._registro.anadir_propia(EventLog.LEVEL_WARN, "cmd_local_no",
                                     {"cmd": texto})
        return True

    def _cero_pulsado(self):
        # Siempre poner, nunca quitar. Marcarlo otra vez lo redefine, que es lo
        # que se hace de verdad; deshacerlo se pide por la linea de comando.
        self._bridge.request("set_zero")

    def _on_state(self, st):
        self._ultimo = st
        self._modo.actualizar(st)
        self._enlace.actualizar(st)
        self._paro.actualizar(st)
        # El cero puede haber cambiado, y con el lo que toca mostrar.
        self._refrescar_posicion()
        # Y la alarma levantada es parte de lo que hay que atender.
        self._refrescar_alarmas()
        self._barra_estado()

    def _on_connection(self, conectado):
        if not conectado:
            self._ultimo = None
            self._modo.desconectado()
            self._enlace.desconectado()
            self._refrescar_posicion()
            self._barra_estado()

    def _repintar_ajeno(self):
        """Llegaron traducciones de lo que dicen otros nodos."""
        if self._ultimo is not None:
            self._modo.actualizar(self._ultimo)
        self._dialogo.mostrar(self._activas)
        self._registro._repintar()

    def _paro_pulsado(self):
        # Un solo comando para las dos cosas: input_router mira el estado y
        # decide si esto es un paro o un rearme. Que lo decidiera la GUI seria
        # una segunda opinion sobre algo ya decidido en otro sitio.
        self._bridge.request("estop")

    def _reiniciar_capa(self):
        cmd = self._bridge.restart_command
        if not cmd:
            return
        # Construido a mano en vez de QMessageBox.question: los botones que pone
        # Qt salen en ingles pase lo que pase, porque su catalogo es un .qm que
        # aqui no se instala.
        aviso = QMessageBox(self)
        aviso.setWindowTitle(t("reinicio_titulo"))
        aviso.setText(t("reinicio_texto", cmd=cmd))
        aviso.setIcon(QMessageBox.Question)
        si = aviso.addButton(t("boton_si"), QMessageBox.YesRole)
        aviso.addButton(t("boton_no"), QMessageBox.NoRole)
        aviso.setDefaultButton(aviso.buttons()[-1])
        aviso.exec_()
        if aviso.clickedButton() is not si:
            return
        # A un archivo, NO a /dev/null. Esto es el remedio de una alarma: si
        # falla, tirar su salida deja al operador con la capa muerta y sin una
        # sola linea que diga por que. El fichero se sobreescribe en cada
        # intento, que es el que interesa.
        self._lanzar_desapegado(cmd)

    def closeEvent(self, evento):
        """Cerrar la ventana no es una sola cosa, asi que se pregunta.

        Pasan por aqui la X y Archivo -> Salir, porque las dos acaban en
        `close()`: una sola puerta, y no dos comportamientos segun por donde se
        salga.

        Cerrar TODO es lo normal al terminar de trabajar, asi que es la opcion
        que arranca marcada. Pero el foco empieza en Cancelar: un Enter de mas
        no debe apagar un sistema.
        """
        if not self._bridge.stop_command and not self._bridge.stop_gui_command:
            # La instalacion no ha dicho como se apaga. Se cierra la ventana y
            # ya: adivinar como bajar un sistema es peor que no ofrecerlo.
            self._lienzo.cerrar()
            evento.accept()
            return

        eleccion = self._preguntar_cierre()
        if eleccion is None:
            evento.ignore()
            return
        self._lienzo.cerrar()
        if eleccion == "todo":
            self._lanzar_desapegado(self._bridge.stop_command)
        else:
            self._lanzar_desapegado(self._bridge.stop_gui_command)
        evento.accept()

    def _preguntar_cierre(self):
        """-> "todo", "gui", o None si se arrepiente."""
        aviso = QMessageBox(self)
        aviso.setWindowTitle(t("salir_titulo"))
        aviso.setIcon(QMessageBox.Question)

        texto = [t("salir_pregunta")]
        st = self._ultimo
        if st is not None and st.mode in (SystemState.MODE_JOG,
                                          SystemState.MODE_MOVE,
                                          SystemState.MODE_AUTO):
            # Se avisa de lo que se sabe: el brazo esta haciendo algo. No se
            # impide -- puede ser justo por eso por lo que se quiere cerrar --
            # pero cerrar a ciegas encima de un movimiento en curso no.
            texto.append("")
            texto.append(t("salir_moviendo"))
        aviso.setText("\n".join(texto))
        aviso.setInformativeText("%s\n\n%s" % (t("salir_todo_que"),
                                               t("salir_solo_que")))

        botones = {}
        if self._bridge.stop_command:
            botones["todo"] = aviso.addButton(t("salir_todo"),
                                              QMessageBox.AcceptRole)
        if self._bridge.stop_gui_command:
            botones["gui"] = aviso.addButton(t("salir_solo"),
                                             QMessageBox.DestructiveRole)
        cancelar = aviso.addButton(t("salir_cancelar"), QMessageBox.RejectRole)
        # El foco arranca en Cancelar a proposito: la opcion por defecto es
        # cerrar todo, pero por defecto no quiere decir que la dispare un Enter
        # que iba a otra cosa.
        aviso.setDefaultButton(cancelar)
        aviso.exec_()

        pulsado = aviso.clickedButton()
        for clave, boton in botones.items():
            if pulsado is boton:
                return clave
        return None

    def _lanzar_desapegado(self, cmd):
        """Arranca algo que va a matar a quien lo arranco.

        `start_new_session` lo saca del grupo de procesos de esta ventana. Sin
        eso, el script que viene a cerrar el sistema muere a la mitad cuando
        muere su padre -- que es lo primero que el script hace.
        """
        try:
            registro = open(REGISTRO_ORDENES, "w")
        except OSError:
            registro = subprocess.DEVNULL
        subprocess.Popen(["bash", "-lc", cmd], stdout=registro,
                         stderr=subprocess.STDOUT, start_new_session=True)

    def _acerca(self):
        # Lo mismo que arriba: `QMessageBox.about` trae un "OK" en ingles.
        acerca = QMessageBox(self)
        acerca.setWindowTitle(t("acerca_titulo"))
        acerca.setTextFormat(Qt.RichText)
        acerca.setText(t("acerca_texto"))
        acerca.addButton(t("boton_cerrar"), QMessageBox.AcceptRole)
        acerca.exec_()
