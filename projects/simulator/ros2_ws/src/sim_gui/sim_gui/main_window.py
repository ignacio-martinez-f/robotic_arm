"""The window: what the operator sees, and only what the system reported.

Laid out after bCNC, which is the interface this project reasons in:

    ribbon de pestanas         cambian el contexto de trabajo
    columna izquierda          grupos etiquetados, el estado arriba del todo
    lienzo a la derecha        RViz, cuando llegue
    registro abajo             lo que el sistema ha ido diciendo
    barra de estado            marco activo

The 3D will be **RViz, embedded**, so that this is the SAME program on the bench
as in simulation. Gazebo stays a separate window on purpose: it is the stand-in
for looking at the real arm, and embedding it would make the simulator's screen
differ from the one that ships.

NOTHING HERE IS DRAWN FROM A BUTTON PRESS. Every widget is filled from a topic.
Pressing a button sends a request and changes nothing on screen; the screen
changes when the system says something changed. It feels less responsive, and it
is the difference between a display and one that can be trusted.

EVERY VISIBLE STRING COMES FROM `textos.py`. None is written here. Each widget
that shows text also implements `retraducir()`, and the ones that render from
state keep the last message they were given so they can render it again in the
other language -- a panel that goes blank on a language change is a panel that
stopped reporting.
"""

import subprocess

from PyQt5.QtCore import Qt
from PyQt5.QtGui import QFont
from PyQt5.QtWidgets import (QAction, QActionGroup, QComboBox, QDockWidget,
                             QFrame, QGroupBox, QHBoxLayout, QLabel,
                             QMainWindow, QMessageBox, QPushButton, QSizePolicy,
                             QSplitter, QTabWidget, QTextEdit, QVBoxLayout,
                             QWidget)

from sim_interfaces.msg import EventLog, SystemState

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

NIVELES = {EventLog.LEVEL_INFO: ("niv_info", "#444444"),
           EventLog.LEVEL_WARN: ("niv_aviso", "#a06000"),
           EventLog.LEVEL_ERROR: ("niv_error", "#a4161a")}

# Enough to follow what happened, few enough that the widget stays quick. Six
# nodes publish here and some repeat while a condition holds, so an unbounded
# log becomes unreadable long before it becomes slow.
LOG_MAX = 500

ANCHO_COLUMNA = 330
ALTO_REGISTRO = 170


class Estado(QGroupBox):
    """The first thing the eye lands on, like bCNC's status banner.

    A big coloured strip rather than a line of text, because the one question an
    operator asks from across the room is what the machine is doing.
    """

    def __init__(self, ajeno):
        super().__init__()
        self._ultimo = None
        # Lo que dicen OTROS nodos no sale de textos.py: llega ya escrito y hay
        # que pasarlo por el traductor del sistema.
        self._ajeno = ajeno

        col = QVBoxLayout(self)

        self._banner = QLabel()
        self._banner.setAlignment(Qt.AlignCenter)
        f = QFont()
        f.setPointSize(13)
        f.setBold(True)
        self._banner.setFont(f)
        self._banner.setMinimumHeight(46)
        col.addWidget(self._banner)

        self._detalle = QLabel()
        self._detalle.setWordWrap(True)
        col.addWidget(self._detalle)

        self._enlace = QLabel()
        col.addWidget(self._enlace)

        self._permisos = QLabel()
        self._permisos.setStyleSheet("color: #666;")
        self._permisos.setWordWrap(True)
        col.addWidget(self._permisos)

        self.retraducir()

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
        # TEACH sobrevive a un jog: el estado dice JOG y la sesion sigue
        # abierta, asi que se muestran los dos en vez de esconder uno.
        if st.base_mode == SystemState.MODE_TEACH and st.mode != SystemState.MODE_TEACH:
            nombre = "%s  ·  %s" % (nombre, t("ensenando_sufijo"))
        self._pintar(nombre, color)

        self._detalle.setText(self._ajeno(st.status_message))

        self._enlace.setText(t("enlace_ok") if st.link_ok else t("enlace_no"))
        self._enlace.setStyleSheet("color: #2d6a4f;" if st.link_ok
                                   else "color: #a4161a; font-weight: bold;")
        permitido = [t(c) for c, v in (("perm_jog", st.allow_jog),
                                       ("perm_metas", st.allow_goal),
                                       ("perm_rutas", st.allow_route)) if v]
        self._permisos.setText(t("permitido", que=", ".join(permitido)
                                 or t("permitido_nada")))

    def retraducir(self):
        self.setTitle(t("grupo_estado"))
        if self._ultimo is not None:
            self.actualizar(self._ultimo)
            return
        self._pintar(t("sin_conexion"), "#6c757d")
        self._detalle.setText(t("sin_conexion_det"))
        self._enlace.setText("")
        self._permisos.setText(t("permitido", que=t("permitido_scd")))


class Alarma(QGroupBox):
    """Only visible when there is one, and it always says what to do about it."""

    def __init__(self, al_borrar, al_reiniciar, hay_reinicio, ajeno):
        super().__init__()
        self._ultimo = None
        self._ajeno = ajeno
        self.setStyleSheet("QGroupBox { border: 2px solid #a4161a; margin-top: 6px; }"
                           "QGroupBox::title { color: #a4161a; }")
        col = QVBoxLayout(self)

        self._texto = QLabel()
        self._texto.setWordWrap(True)
        col.addWidget(self._texto)

        fila = QHBoxLayout()
        self._borrar = QPushButton()
        self._borrar.clicked.connect(al_borrar)
        fila.addWidget(self._borrar)

        # El remedio de casi todas las alarmas de nodo es reiniciar la capa, y
        # el operador no tiene por que saber abrir un terminal para eso.
        self._reiniciar = QPushButton()
        self._reiniciar.clicked.connect(al_reiniciar)
        self._reiniciar.setVisible(hay_reinicio)
        fila.addWidget(self._reiniciar)
        col.addLayout(fila)

        self.retraducir()
        self.hide()

    def actualizar(self, st):
        if st.alarm_cause == SystemState.ALARM_NONE:
            self._ultimo = None
            self.hide()
            return
        self._ultimo = st
        causa = t(ALARMAS.get(st.alarm_cause, "al_otro"))
        partes = ["<b>%s</b> — %s" % (t("alarma_cabecera", n=st.alarm_cause), causa)]
        if st.alarm_detail:
            partes.append(self._ajeno(st.alarm_detail))
        if st.alarm_action:
            partes.append("<i>%s</i>" % self._ajeno(st.alarm_action))
        self._texto.setText("<br>".join(partes))
        self.show()

    def retraducir(self):
        self.setTitle(t("grupo_alarma"))
        self._borrar.setText(t("alarma_borrar"))
        self._reiniciar.setText(t("alarma_reiniciar"))
        if self._ultimo is not None:
            self.actualizar(self._ultimo)


class Paro(QPushButton):
    """Always visible, always enabled, and never disabled by anything.

    A stop that can be greyed out is not a stop. It is also the only control
    here whose LABEL comes from state rather than from what it does: engaged, it
    becomes the way back.
    """

    ROJO = ("QPushButton { background: #a4161a; color: white; font-size: 14pt;"
            " font-weight: bold; border: none; border-radius: 4px; }"
            "QPushButton:hover { background: #c1272d; }")
    VERDE = ("QPushButton { background: #2d6a4f; color: white; font-size: 14pt;"
             " font-weight: bold; border: none; border-radius: 4px; }"
             "QPushButton:hover { background: #3d8a66; }")

    def __init__(self, al_pulsar):
        super().__init__()
        self.setMinimumHeight(58)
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
        col.setContentsMargins(4, 4, 4, 4)

        barra = QHBoxLayout()
        self._etiqueta = QLabel()
        barra.addWidget(self._etiqueta)
        self._nivel = QComboBox()
        self._nivel.addItems(["", "", ""])
        self._nivel.currentIndexChanged.connect(self._repintar)
        barra.addWidget(self._nivel)
        barra.addStretch(1)
        self._limpiar = QPushButton()
        self._limpiar.clicked.connect(self._vaciar)
        barra.addWidget(self._limpiar)
        col.addLayout(barra)

        self._vista = QTextEdit()
        self._vista.setReadOnly(True)
        self._vista.setLineWrapMode(QTextEdit.NoWrap)
        f = QFont("monospace")
        f.setStyleHint(QFont.TypeWriter)
        self._vista.setFont(f)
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
        barra = self._vista.verticalScrollBar()
        pegado = barra.value() >= barra.maximum() - 4
        self._vista.append(
            '<span style="color:#888">%s</span> '
            '<span style="color:%s">%s</span>  '
            '<span style="color:%s">%s</span>'
            % (fuente.rjust(18), color, t(etiqueta).rjust(5), color, cuerpo))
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

        # Antes de construir nada: los widgets piden su texto al nacer.
        t.cambiar(bridge.language)

        self.resize(1180, 760)
        self._menus()

        # Ribbon: cada pestana es un contexto de trabajo, y trae su propia
        # columna de grupos. Las fases siguientes anaden pestanas, no ventanas.
        self._ribbon = QTabWidget()
        self._ribbon.setDocumentMode(True)

        self._lienzo = Lienzo()
        partido = QSplitter(Qt.Horizontal)
        partido.addWidget(self._ribbon)
        partido.addWidget(self._lienzo)
        partido.setStretchFactor(1, 1)
        partido.setSizes([ANCHO_COLUMNA, 800])
        self.setCentralWidget(partido)

        self._ribbon.addTab(self._pestana_control(), "")

        self._registro = Registro(self._bridge.texto)
        self._muelle = QDockWidget(self)
        self._muelle.setWidget(self._registro)
        self._muelle.setAllowedAreas(Qt.BottomDockWidgetArea)
        self.addDockWidget(Qt.BottomDockWidgetArea, self._muelle)
        self.resizeDocks([self._muelle], [ALTO_REGISTRO], Qt.Vertical)

        bridge.system_state.connect(self._on_state)
        bridge.event_logged.connect(self._registro.anadir)
        bridge.local_logged.connect(self._registro.anadir_propia)
        bridge.connection_changed.connect(self._on_connection)
        bridge.translations_ready.connect(self._repintar_ajeno)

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

    def _pestana_control(self):
        w = QWidget()
        w.setMaximumWidth(ANCHO_COLUMNA)
        col = QVBoxLayout(w)

        self._estado = Estado(self._bridge.texto)
        col.addWidget(self._estado)

        self._alarma = Alarma(lambda: self._bridge.request("clear_alarm"),
                              self._reiniciar_capa,
                              bool(self._bridge.restart_command),
                              self._bridge.texto)
        col.addWidget(self._alarma)

        self._seguridad = QGroupBox()
        fila = QVBoxLayout(self._seguridad)
        self._paro = Paro(self._paro_pulsado)
        fila.addWidget(self._paro)
        col.addWidget(self._seguridad)

        col.addStretch(1)
        w.setSizePolicy(QSizePolicy.Fixed, QSizePolicy.Preferred)
        return w

    # ------------------------------------------------------------------
    def _cambiar_idioma(self, codigo):
        if not t.cambiar(codigo):
            return
        # El puente tiene que saberlo antes de repintar: la cache va por
        # (texto, idioma), asi que la primera pasada pide lo que le falte y
        # `translations_ready` trae la segunda.
        self._bridge.set_language(codigo)
        self.retraducir()

    def _repintar_ajeno(self):
        """Llegaron traducciones de lo que dicen otros nodos."""
        if self._ultimo is not None:
            self._estado.actualizar(self._ultimo)
            self._alarma.actualizar(self._ultimo)
        self._registro._repintar()

    def retraducir(self):
        self.setWindowTitle(t("titulo"))
        self._m_archivo.setTitle(t("menu_archivo"))
        self._m_idioma.setTitle(t("menu_idioma"))
        self._a_salir.setText(t("menu_salir"))
        self._m_ayuda.setTitle(t("menu_ayuda"))
        self._a_acerca.setText(t("menu_acerca"))
        self._a_idiomas[t.idioma].setChecked(True)

        self._ribbon.setTabText(0, t("pestana_control"))
        self._seguridad.setTitle(t("grupo_seguridad"))
        self._muelle.setWindowTitle(t("grupo_registro"))

        for hijo in (self._estado, self._alarma, self._paro,
                     self._registro, self._lienzo):
            hijo.retraducir()

        self._barra_estado()

    def _barra_estado(self):
        if self._ultimo is None:
            self.statusBar().showMessage(
                t("sin_estado") if self._bridge.ever_connected else t("esperando"))
            return
        mensaje = t("marco", f=self._ultimo.active_frame)
        if self._ultimo.estop_hw:
            mensaje = "%s  ·  %s" % (mensaje, t("paro_fisico"))
        self.statusBar().showMessage(mensaje)

    # ------------------------------------------------------------------
    def _on_state(self, st):
        self._ultimo = st
        self._estado.actualizar(st)
        self._alarma.actualizar(st)
        self._paro.actualizar(st)
        self._barra_estado()

    def _on_connection(self, conectado):
        if not conectado:
            self._ultimo = None
            self._estado.desconectado()
            self._barra_estado()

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
