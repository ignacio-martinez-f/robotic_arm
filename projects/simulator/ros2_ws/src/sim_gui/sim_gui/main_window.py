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
import subprocess

from PyQt5.QtCore import Qt, pyqtSignal
from PyQt5.QtGui import QFont, QFontMetrics
from PyQt5.QtWidgets import (QAction, QActionGroup, QCheckBox, QComboBox,
                             QFrame, QGridLayout, QGroupBox, QHBoxLayout,
                             QLabel, QLineEdit, QMainWindow, QMessageBox,
                             QPushButton, QScrollArea, QSizePolicy, QSplitter,
                             QTabWidget, QTextEdit, QVBoxLayout, QWidget,
                             QDialog)

from sim_interfaces.msg import EventLog, ExecutionState, Heartbeat, SystemState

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

ACTIVIDADES = {
    ExecutionState.ACTIVITY_NONE: "act_ninguna",
    ExecutionState.ACTIVITY_JOG: "act_jog",
    ExecutionState.ACTIVITY_GOAL: "act_meta",
    ExecutionState.ACTIVITY_ROUTE: "act_ruta",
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
# El registro se mide en LINEAS, no en pixeles: ocho lineas siguen siendo ocho
# en otra pantalla o con otro DPI, y un numero de pixeles no. Ocho bastan para
# seguir lo que acaba de pasar; lo anterior no se pierde -- se desplaza, y el
# registro entero sigue ahi. Todo lo que no ocupa esto se lo queda la pestana,
# que es donde de verdad hace falta el sitio.
LINEAS_REGISTRO = 8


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
    """Donde esta la punta, en el marco y el sistema que se elijan.

    Compacta a proposito: aqui interesa saber donde esta, no operar con ello.
    El detalle -- orientacion, incrementos, ir a un punto escrito -- es del menu
    de movimiento, y meterlo aqui robaria sitio a lo que este menu si tiene que
    decir, que es como esta el brazo.

    EL CERO DE TRABAJO NO ES SUYO. Lo pone el sistema y lo publica en
    SystemState; esta ventana solo resta. Si fuese suyo, el mando y esta
    pantalla estarian midiendo desde sitios distintos.
    """

    cambiada = pyqtSignal()

    def __init__(self):
        super().__init__()
        self._lectura = None

        col = QVBoxLayout(self)
        col.setSpacing(3)

        selectores = QHBoxLayout()
        selectores.setSpacing(4)
        self._marco = QComboBox()
        self._marco.addItems(["", ""])
        self._marco.currentIndexChanged.connect(self.cambiada)
        selectores.addWidget(self._marco, 1)
        self._sistema = QComboBox()
        self._sistema.addItems(["", "", ""])
        self._sistema.currentIndexChanged.connect(self.cambiada)
        selectores.addWidget(self._sistema, 1)
        col.addLayout(selectores)

        rejilla = QGridLayout()
        rejilla.setHorizontalSpacing(6)
        rejilla.setVerticalSpacing(1)
        self._etiquetas, self._valores, self._unidades = [], [], []
        for fila in range(3):
            etiqueta = QLabel()
            etiqueta.setStyleSheet("color: #666;")
            etiqueta.setFont(_mono())
            valor = QLabel()
            valor.setFont(_mono(10))
            valor.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
            unidad = QLabel()
            unidad.setStyleSheet("color: #666;")
            unidad.setFont(_mono())
            rejilla.addWidget(etiqueta, fila, 0)
            rejilla.addWidget(valor, fila, 1)
            rejilla.addWidget(unidad, fila, 2)
            self._etiquetas.append(etiqueta)
            self._valores.append(valor)
            self._unidades.append(unidad)
        rejilla.setColumnStretch(1, 1)
        col.addLayout(rejilla)

        self._nota = QLabel()
        self._nota.setStyleSheet("color: #888; font-size: 8pt;")
        self._nota.setWordWrap(True)
        col.addWidget(self._nota)

        self.retraducir()

    # ---- lo que ha elegido el operador -------------------------------
    def relativo(self):
        return self._marco.currentIndex() == 1

    def sistema(self):
        return self._sistema.currentIndex()

    # ---- pintado -----------------------------------------------------
    def mostrar(self, filas, nota):
        """filas: [(etiqueta, valor, unidad)] o None si no hay lectura."""
        self._lectura = filas
        if filas is None:
            for etiqueta, valor, unidad in zip(self._etiquetas, self._valores,
                                               self._unidades):
                etiqueta.setText("")
                valor.setText(t("sin_dato"))
                unidad.setText("")
            self._nota.setText(nota)
            return
        for i, (nombre, numero, unidad) in enumerate(filas):
            self._etiquetas[i].setText(nombre)
            self._valores[i].setText("%8.1f" % numero)
            self._unidades[i].setText(unidad)
        self._nota.setText(nota)

    def retraducir(self):
        self.setTitle(t("grupo_posicion"))
        # Cambiar los textos dispara currentIndexChanged; se bloquea para no
        # pedir un repintado por cada item.
        for combo, claves in ((self._marco, ("marco_abs", "marco_rel")),
                              (self._sistema, ("coord_cart", "coord_cil",
                                               "coord_esf"))):
            i = combo.currentIndex()
            combo.blockSignals(True)
            for k, clave in enumerate(claves):
                combo.setItemText(k, t(clave))
            combo.setCurrentIndex(i)
            combo.blockSignals(False)
        self.cambiada.emit()


class Actividad(QGroupBox):
    """Que esta haciendo el brazo ahora mismo.

    Es el dato que el banner resume en una palabra, con el detalle al lado: el
    banner dice EJECUTANDO y esto dice cual ruta.
    """

    def __init__(self, ajeno):
        super().__init__()
        self._ajeno = ajeno
        self._ultimo = None

        col = QVBoxLayout(self)
        col.setSpacing(2)
        self._que = QLabel()
        f = QFont()
        f.setBold(True)
        self._que.setFont(f)
        col.addWidget(self._que)
        self._detalle = QLabel()
        self._detalle.setStyleSheet("color: #666;")
        self._detalle.setWordWrap(True)
        col.addWidget(self._detalle)

        self.retraducir()

    def actualizar(self, msg):
        self._ultimo = msg
        self._que.setText(t(ACTIVIDADES.get(msg.activity, "act_ninguna")))
        self._detalle.setText(self._ajeno(msg.detail))
        self._detalle.setVisible(bool(msg.detail))

    def retraducir(self):
        self.setTitle(t("grupo_actividad"))
        if self._ultimo is not None:
            self.actualizar(self._ultimo)
        else:
            self._que.setText(t("sin_dato"))
            self._detalle.setVisible(False)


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


class Juntas(QGroupBox):
    """Where each joint is, in degrees.

    POSITION ONLY. Gazebo also publishes velocity and effort; the real arm
    cannot report either, and a panel that fills up in simulation and empties on
    the bench would be a panel designed against the wrong machine.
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
        # Dos columnas de tres: seis juntas en una tira vertical dejarian el
        # panel mas alto que ancho para nada.
        fila, columna = indice % 3, indice // 3
        self._rejilla.addWidget(etiqueta, fila, columna * 3)
        self._rejilla.addWidget(valor, fila, columna * 3 + 1)
        self._rejilla.addWidget(grados, fila, columna * 3 + 2)
        self._rejilla.setColumnStretch(columna * 3 + 1, 1)
        self._filas[nombre] = valor
        self._orden.append(nombre)
        return valor

    def actualizar(self, lecturas):
        """lecturas: [(nombre, grados), ...] o None."""
        if not lecturas:
            self._nota.setText(t("sin_juntas"))
            for valor in self._filas.values():
                valor.setText(t("sin_dato"))
            return
        self._nota.setText("")
        for nombre, grados in lecturas:
            valor = self._filas.get(nombre)
            if valor is None:
                valor = self._fila(nombre, len(self._orden))
            valor.setText("%7.2f" % grados)

    def retraducir(self):
        self.setTitle(t("grupo_juntas"))
        if not self._filas:
            self._nota.setText(t("sin_juntas"))


class Enlace(QGroupBox):
    """Whether the arm is answering, and under which frame it is being driven."""

    def __init__(self):
        super().__init__()
        self._ultimo = None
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
        self._marco.setText(t("marco_activo", f=st.active_frame))

    def retraducir(self):
        self.setTitle(t("grupo_enlace"))
        if self._ultimo is not None:
            self.actualizar(self._ultimo)
            return
        self._enlace.setText(t("sin_conexion"))
        self._enlace.setStyleSheet("color: #6c757d;")
        self._boton.setVisible(False)
        self._marco.setText("")
        self._edad.setVisible(False)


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

        barra = QHBoxLayout()
        barra.setSpacing(4)
        self._etiqueta = QLabel()
        barra.addWidget(self._etiqueta)
        self._nivel = QComboBox()
        self._nivel.addItems(["", "", ""])
        self._nivel.currentIndexChanged.connect(self._repintar)
        barra.addWidget(self._nivel, 1)
        self._limpiar = QPushButton()
        self._limpiar.clicked.connect(self._vaciar)
        barra.addWidget(self._limpiar)
        col.addLayout(barra)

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
        if self._pasa(linea[0]):
            self._escribir(*linea)

    # ---- pintado -----------------------------------------------------
    def _pasa(self, nivel):
        i = self._nivel.currentIndex()
        if i == 1:
            return nivel in (EventLog.LEVEL_WARN, EventLog.LEVEL_ERROR)
        if i == 2:
            return nivel == EventLog.LEVEL_ERROR
        return True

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
            if self._pasa(linea[0]):
                self._escribir(*linea)

    def _vaciar(self):
        self._lineas = []
        self._vista.clear()

    def retraducir(self):
        self._etiqueta.setText(t("reg_mostrar"))
        self._limpiar.setText(t("reg_limpiar"))
        # Cambiar los items dispara currentIndexChanged, que repinta. Se
        # bloquea para repintar una sola vez y con el indice ya restaurado.
        i = self._nivel.currentIndex()
        self._nivel.blockSignals(True)
        for k, clave in enumerate(("reg_todo", "reg_avisos", "reg_errores")):
            self._nivel.setItemText(k, t(clave))
        self._nivel.setCurrentIndex(i)
        self._nivel.blockSignals(False)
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
    """

    def __init__(self, enviar):
        super().__init__()
        self._enviar = enviar
        self._historial = []

        col = QVBoxLayout(self)
        col.setContentsMargins(0, 0, 0, 0)
        col.setSpacing(2)

        fila = QHBoxLayout()
        fila.setSpacing(4)
        self._etiqueta = QLabel()
        fila.addWidget(self._etiqueta)
        self._linea = _Linea(self._historial)
        self._linea.setFont(_mono())
        self._linea.returnPressed.connect(self._mandar)
        fila.addWidget(self._linea, 1)
        col.addLayout(fila)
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
        accion, _, argumento = texto.partition(" ")
        self._enviar(accion, argumento.strip())

    def retraducir(self):
        self._etiqueta.setText(t("cmd_etiqueta"))
        self._linea.setPlaceholderText(t("cmd_pista"))
        self._linea.setToolTip(t("cmd_ayuda"))


class Lienzo(QFrame):
    """Where RViz will go.

    Empty and labelled rather than absent, so the layout is the real one from
    the start: a 3D view that appears in phase two and shifts everything around
    it is a layout nobody has actually looked at.
    """

    def __init__(self):
        super().__init__()
        self.setFrameShape(QFrame.StyledPanel)
        self.setStyleSheet("QFrame { background: #2b2b2b; }")
        col = QVBoxLayout(self)
        self._aviso = QLabel()
        self._aviso.setAlignment(Qt.AlignCenter)
        self._aviso.setStyleSheet("color: #777;")
        col.addWidget(self._aviso)
        self.retraducir()

    def retraducir(self):
        self._aviso.setText("%s\n\n%s" % (t("lienzo_titulo"), t("lienzo_nota")))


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
        self._lienzo = Lienzo()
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
        bridge.activity_changed.connect(self._actividad.actualizar)
        bridge.nodes_changed.connect(self._on_nodes)
        bridge.alarms_changed.connect(self._on_alarms)

        # Se construye una vez y se esconde: crearlo en cada clic perderia el
        # sitio al que el operador lo haya movido.
        self._dialogo = DialogoAlarmas(self,
                                       lambda: self._bridge.request("clear_alarm"),
                                       self._reiniciar_capa,
                                       bool(self._bridge.restart_command),
                                       self._bridge.texto)
        self._activas = []

        self.retraducir()

    # ------------------------------------------------------------------
    def _menus(self):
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

        self._comando = Comando(self._bridge.request)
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
        self._enlace = Enlace()
        col.addWidget(self._enlace)

        self._actividad = Actividad(self._bridge.texto)
        col.addWidget(self._actividad)

        self._posicion = Posicion()
        self._posicion.cambiada.connect(self._refrescar_posicion)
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
        self.setWindowTitle(t("titulo"))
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

        for hijo in (self._modo, self._alarmas, self._enlace, self._actividad,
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
        self._activas = list(msg.alarms)
        self._alarmas.actualizar(self._activas)
        # Si ya esta abierto, se refresca solo: una burbuja abierta que no se
        # entera de que la alarma cambio es peor que no tenerla.
        if self._dialogo.isVisible():
            self._dialogo.mostrar(self._activas)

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
        relativo = self._posicion.relativo()
        sistema = self._posicion.sistema()
        origen = list(self._ultimo.work_origin) if self._ultimo is not None else [0, 0, 0]
        puesto = self._ultimo is not None and self._ultimo.work_origin_set

        if self._tcp is None:
            self._posicion.mostrar(None, t("sin_transformada"))
            self._esquina.setText(t("sin_dato"))
            return

        referencia, x, y, z = self._tcp[0], self._tcp[1], self._tcp[2], self._tcp[3]
        # El origen viaja en metros, como todo en el sistema; aqui se muestra en
        # milimetros, como todo lo que lee el operador.
        origen_mm = [v * 1000.0 for v in origen]

        if relativo and not puesto:
            # Relativo sin cero no es relativo a la base: es relativo a nada. Se
            # ensena el absoluto y se dice, en vez de restar cero y dar un
            # numero que parece de trabajo y no lo es.
            filas = _coordenadas((x, y, z), [0, 0, 0], False, sistema)
            nota = t("sin_cero")
        else:
            filas = _coordenadas((x, y, z), origen_mm, relativo, sistema)
            nota = t("referido_a",
                     f=t("marco_rel") if relativo else referencia)

        self._posicion.mostrar(filas, nota)
        self._esquina.setText("  ".join(
            "%s %8.1f %s" % (nombre, numero, unidad) for nombre, numero, unidad in filas))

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
        subprocess.Popen(["bash", "-lc", cmd],
                         stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)

    def _acerca(self):
        # Lo mismo que arriba: `QMessageBox.about` trae un "OK" en ingles.
        acerca = QMessageBox(self)
        acerca.setWindowTitle(t("acerca_titulo"))
        acerca.setTextFormat(Qt.RichText)
        acerca.setText(t("acerca_texto"))
        acerca.addButton(t("boton_cerrar"), QMessageBox.AcceptRole)
        acerca.exec_()
