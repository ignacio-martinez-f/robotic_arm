"""Los textos de la interfaz, en los dos idiomas.

WHY A DICT AND NOT Qt's OWN MACHINERY
  `QTranslator` with `.ts`/`.qm` is the standard answer, and it brings a
  toolchain: `pylupdate5` to extract, `lrelease` to compile, and a **binary**
  `.qm` per language committed to the repo. This project keeps only what another
  machine needs to clone and run, and a binary blob that has to be regenerated
  from a source nobody diffs is the opposite of that. A dict is text, it diffs,
  it needs no build step, and adding a language is adding a column.

  The trade is that nothing extracts strings automatically, so an untranslated
  key survives until somebody runs the interface in the other language. Hence
  `comprobar()` at the bottom, which the tests call.

THE RULE FOR EVERY PHASE AFTER THIS ONE
  No user-visible string is written literally in a widget. It gets a key here
  and the widget asks for it. Retrofitting this over five phases of panels is
  the expensive version of the same work.

WHAT IS *NOT* IN HERE
  Only this program's own words. What the OTHER nodes say -- `status_message`,
  the alarm's detail and action, every line on `/ui/event_log` -- arrives as
  finished text and is translated by `barc_translator`, which the bridge asks.
  That split is the point: this file changes when the interface grows, and the
  system's own vocabulary changes when the system does, and neither drags the
  other along.

  If `barc_translator` is not running, those lines show exactly as they arrived.
  Nothing here breaks and nothing is reported: it is the same screen you would
  have had without a translator at all.
"""

IDIOMAS = ("es", "en")
IDIOMA_POR_DEFECTO = "es"

NOMBRE_IDIOMA = {"es": "Espanol", "en": "English"}

TEXTOS = {
    # -- ventana y menus -------------------------------------------------
    # BARC: Bench Arm Remote Control. Contra el simulador se llama BARC Sim.
    # Ninguno de los dos se traduce: son nombres, y un nombre traducido deja de
    # ser el mismo nombre. Cual de los dos toca lo dice el parametro
    # `deployment`, porque este MISMO programa es el que va a correr contra el
    # brazo real -- escribir "simulador" en el codigo lo ataria a la mitad de
    # su vida util.
    "titulo":            ("BARC", "BARC"),
    "titulo_sim":        ("BARC Sim", "BARC Sim"),
    "titulo_largo":      ("Bench Arm Remote Control", "Bench Arm Remote Control"),
    "menu_archivo":      ("&Archivo", "&File"),
    "menu_salir":        ("&Salir", "&Quit"),
    "menu_idioma":       ("&Idioma", "&Language"),
    "menu_ayuda":        ("A&yuda", "&Help"),
    "menu_acerca":       ("&Acerca de", "&About"),
    "pestana_estado":    ("Estado", "Status"),

    # -- estado ----------------------------------------------------------
    "grupo_modo":        ("Modo", "Mode"),
    "grupo_posicion":    ("Posicion del TCP", "TCP position"),
    "grupo_juntas":      ("Juntas", "Joints"),
    "grupo_enlace":      ("Enlace", "Link"),
    "sin_dato":          ("--", "--"),
    "sin_transformada":  ("no llega la transformada", "no transform arriving"),
    "sin_juntas":        ("no llegan lecturas de junta", "no joint readings arriving"),
    # "ok" en gris quiere decir QUE EL BRAZO NO HA REPORTADO NADA de esa junta,
    # no que se haya comprobado que esta bien. Un tic verde afirmaria algo que
    # el dato no sostiene.
    "enc_ok":            ("ok", "ok"),
    "enc_perdido":       ("sin lectura", "no reading"),
    "enc_bus":           ("bus caido", "bus down"),
    "enc_driver":        ("driver", "driver"),
    "juntas_nota":       ("«ok» = el brazo no ha reportado nada de esa junta",
                          "'ok' = the arm has reported nothing about that joint"),
    "referido_a":        ("respecto a {f}", "relative to {f}"),
    "marco_activo":      ("Marco de trabajo: {f}", "Working frame: {f}"),
    "sin_conexion":      ("SIN CONEXION", "NOT CONNECTED"),
    "sin_conexion_det":  ("no llega /system_state: nadie publica el estado",
                          "no /system_state arriving: nobody is publishing it"),
    "enlace_ok":         ("Enlace con el brazo: OK", "Link to the arm: OK"),
    "enlace_no":         ("SIN ENLACE CON EL BRAZO", "NO LINK TO THE ARM"),
    # Que hacer, y depende de contra que se hable. En el simulador un enlace
    # caido significa que Gazebo se fue; decirle ahi al operador que conecte un
    # WiFi seria mandarle a buscar algo que no existe.
    "enlace_como_sim":   ("El simulador dejo de publicar las juntas. "
                          "Revisa que Gazebo siga en pie.",
                          "The simulator stopped publishing joint states. "
                          "Check that Gazebo is still up."),
    "enlace_como_real":  ("Conecta este equipo a la red del brazo ({red}) y "
                          "espera a que enlace. Hasta entonces no se autoriza "
                          "ningun movimiento.",
                          "Connect this machine to the arm's network ({red}) "
                          "and wait for the link. Until then no motion is "
                          "authorised."),
    "permitido":         ("Permitido ahora mismo: {que}", "Allowed right now: {que}"),
    "permitido_nada":    ("nada", "nothing"),
    "permitido_scd":     ("se desconoce", "unknown"),
    "perm_jog":          ("jog", "jog"),
    "perm_metas":        ("metas", "goals"),
    "perm_rutas":        ("rutas", "routes"),
    "ensenando_sufijo":  ("ensenando", "teaching"),

    # -- modos. El banner dice que hace el brazo, en palabras del oficio --
    "modo_idle":         ("EN REPOSO", "IDLE"),
    "modo_jog":          ("MOVIENDO", "JOGGING"),
    "modo_move":         ("EN META", "MOVING TO GOAL"),
    "modo_auto":         ("EJECUTANDO", "RUNNING"),
    "modo_teach":        ("ENSENANDO", "TEACHING"),
    "modo_estop":        ("PARO DE EMERGENCIA", "EMERGENCY STOP"),
    "modo_alarm":        ("ALARMA", "ALARM"),
    "modo_desconocido":  ("MODO {n}", "MODE {n}"),

    # -- alarmas ---------------------------------------------------------
    "grupo_alarmas":     ("Alarmas", "Alarms"),
    "alarmas_ninguna":   ("sin alarmas", "no alarms"),
    "alarmas_hay":       ("{n} activa(s)", "{n} active"),
    "alarmas_ver":       ("clic para el detalle", "click for the detail"),
    "dialogo_alarmas":   ("Alarmas activas", "Active alarms"),
    "modo_alarm_codigo": ("ALARMA:{n}", "ALARM:{n}"),
    "sev_aviso":         ("aviso", "notice"),
    "sev_bloqueante":    ("bloqueante", "blocking"),
    "sev_parada":        ("parada", "halt"),
    "sev_corte":         ("CORTE DE POTENCIA", "POWER CUT"),
    "grupo_alarma":      ("Alarma", "Alarm"),
    "alarma_cabecera":   ("ALARMA {n}", "ALARM {n}"),
    "alarma_borrar":     ("Borrar alarma", "Clear alarm"),
    "alarma_reiniciar":  ("Reiniciar la capa", "Restart the layer"),
    "al_tilt":           ("inclinacion de la base", "base tilted"),
    "al_limite":         ("junta fuera de recorrido", "joint past its travel"),
    "al_encoder":        ("desfase de encoder", "encoder mismatch"),
    "al_homing":         ("fallo el homing", "homing failed"),
    "al_ruta":           ("ruta invalida", "invalid route"),
    "al_otro":           ("fallo", "fault"),
    "al_enc_perdido":    ("encoder sin lectura", "encoder not reading"),
    "al_enc_bus":        ("bus de encoders caido", "encoder bus down"),
    "al_driver":         ("driver apagado", "driver de-energised"),

    # -- nodos, cero de trabajo ------------------------------------------
    "grupo_nodos":       ("Nodos", "Nodes"),
    "avanzado":          ("Avanzado", "Advanced"),
    "nodo_ok":           ("bien", "ok"),
    "nodo_ocupado":      ("ocupado", "busy"),
    "nodo_degradado":    ("degradado", "degraded"),
    "nodo_ausente":      ("sin latido", "no heartbeat"),
    "enlace_desde":      ("ultimo estado hace {s}", "last state {s} ago"),
    "marco_abs":         ("absoluto", "absolute"),
    "marco_rel":         ("relativo", "relative"),
    "sin_cero":          ("no hay cero puesto", "no zero set"),
    "coord_cart":        ("cartesiano", "cartesian"),
    "coord_cil":         ("cilindrico", "cylindrical"),
    "coord_esf":         ("esferico", "spherical"),
    "boton_home":        ("HOME", "HOME"),
    # Sin reversa a proposito: volver al absoluto no es una operacion, el
    # absoluto ya esta ahi y se elige. Lo que se quiere de verdad es REDEFINIR
    # el cero, y para eso vale el mismo boton. Quitarlo sigue existiendo como
    # orden (`clear_zero`) para quien lo escriba, que es donde tiene que estar
    # algo que casi nunca se usa.
    "boton_cero":        ("PONER CERO", "SET ZERO"),
    "cero_ayuda":        ("Marca aqui el origen del espacio de trabajo. Lo lee "
                          "el sistema de donde esta la punta, y lo ven todas "
                          "las interfaces, no solo esta.",
                          "Marks the work origin here. The system reads it from "
                          "where the tip is, and every interface sees it, not "
                          "just this one."),
    "home_ayuda":        ("Lleva el brazo a la postura de reposo.",
                          "Takes the arm to its rest pose."),

    # -- seguridad -------------------------------------------------------
    "grupo_seguridad":   ("Seguridad", "Safety"),
    "paro":              ("PARO DE EMERGENCIA", "EMERGENCY STOP"),
    "rearmar":           ("REARMAR", "REARM"),

    # -- registro --------------------------------------------------------
    "grupo_registro":    ("Registro", "Log"),
    "niv_info":          ("info", "info"),
    "niv_aviso":         ("aviso", "warn"),
    "niv_error":         ("error", "error"),

    # -- lienzo ----------------------------------------------------------
    "lienzo_titulo":     ("Vista 3D (RViz)", "3D view (RViz)"),
    "rviz_no_arranco":   ("RViz no arranco. El resto de la ventana funciona igual.",
                          "RViz did not start. The rest of the window works anyway."),
    "rviz_tardo":        ("RViz tardo demasiado en aparecer.",
                          "RViz took too long to appear."),
    "rviz_no_empotro":   ("RViz arranco pero no se pudo meter aqui.",
                          "RViz started but could not be placed here."),
    "lienzo_nota":       ("la ventana de Gazebo va aparte:\n"
                          "es el equivalente a mirar el brazo real",
                          "the Gazebo window stays separate:\n"
                          "it is the equivalent of looking at the real arm"),

    # -- barra de estado -------------------------------------------------
    "esperando":         ("esperando al sistema...", "waiting for the system..."),
    # Solo una palabra: es un texto de relleno, desaparece al escribir, y cuanto
    # menos ocupe mas ancho queda para lo que se escribe.
    "cmd_pista":         ("cmd", "cmd"),
    "cmd_ayuda":         ("Escribe una orden y Enter: home, goto ruta/p1, "
                          "jog +z:5, run_route ruta. "
                          "Las que empiezan por / son de esta ventana y no "
                          "llegan al brazo: /clear vacia el registro. "
                          "Flechas arriba y abajo para el historial.",
                          "Type an order and hit Enter: home, goto route/p1, "
                          "jog +z:5, run_route route. "
                          "Ones starting with / belong to this window and never "
                          "reach the arm: /clear empties the log. "
                          "Up and down walk the history."),
    "cmd_local_no":      ("{cmd}: no es una orden de esta ventana",
                          "{cmd}: not a command of this window"),
    "sin_estado":        ("sin estado del sistema", "no system state"),
    "marco":             ("marco {f}", "frame {f}"),
    "paro_fisico":       ("paro fisico pulsado", "physical stop pressed"),

    # -- dialogos --------------------------------------------------------
    "reinicio_titulo":   ("Reiniciar la capa de aplicacion",
                          "Restart the application layer"),
    "reinicio_texto":    ("Se van a reiniciar los nodos de la aplicacion.\n\n"
                          "Lo que se este ejecutando se pierde. El brazo NO se "
                          "mueve por esto, pero tampoco aceptara ordenes durante "
                          "unos segundos.\n\n{cmd}\n\nContinuar?",
                          "The application nodes are about to be restarted.\n\n"
                          "Whatever is running is lost. The arm does NOT move "
                          "because of this, but it will not accept orders for a "
                          "few seconds either.\n\n{cmd}\n\nGo ahead?"),
    # Los botones de los dialogos. Qt trae los suyos ("Yes", "No", "OK") y
    # SIEMPRE en ingles: su catalogo de traducciones es un .qm que este proyecto
    # no instala. Un dialogo en espanol con botones en ingles es exactamente el
    # tipo de texto que no cambia y que nadie mira hasta que lo mira.
    "boton_si":          ("Si", "Yes"),
    "boton_no":          ("No", "No"),
    "boton_cerrar":      ("Cerrar", "Close"),
    # -- cierre ----------------------------------------------------------
    "salir_titulo":      ("Cerrar", "Closing"),
    "salir_pregunta":    ("Que quieres cerrar?", "What do you want to close?"),
    "salir_todo":        ("Todo el sistema", "The whole system"),
    "salir_todo_que":    ("Baja Gazebo, MoveIt y todos los nodos. Es lo normal "
                          "al terminar de trabajar.",
                          "Brings down Gazebo, MoveIt and every node. The usual "
                          "thing when you have finished working."),
    "salir_solo":        ("Solo esta ventana", "This window only"),
    "salir_solo_que":    ("El brazo y el resto del sistema siguen en marcha. "
                          "Se cierra tambien el traductor, que hoy solo sirve "
                          "a esta ventana.",
                          "The arm and the rest of the system keep running. "
                          "The translator closes too: today it serves only "
                          "this window."),
    "salir_cancelar":    ("Cancelar", "Cancel"),
    "salir_moviendo":    ("EL BRAZO ESTA EN MARCHA. Cerrar ahora lo deja donde "
                          "este, a medio movimiento.",
                          "THE ARM IS RUNNING. Closing now leaves it wherever "
                          "it is, mid-motion."),
    "acerca_titulo":     ("Acerca de", "About"),
    "acerca_texto":      ("<b>BARC</b> &mdash; Bench Arm Remote Control<br><br>"
                          "Interfaz de operador. Es un periferico: manda por "
                          "<tt>input_router</tt> y lee el estado de los topics "
                          "del sistema, sin privilegio alguno sobre los "
                          "demas.<br><br>"
                          "No muestra lo que pide: muestra lo que el sistema "
                          "reporta.",
                          "<b>BARC</b> &mdash; Bench Arm Remote Control<br><br>"
                          "Operator interface. It is a peripheral: it asks "
                          "through <tt>input_router</tt> and reads state from "
                          "the system's topics, with no privilege over any "
                          "other.<br><br>"
                          "It does not show what it asked for: it shows what "
                          "the system reports."),

    # -- lineas propias del puente ---------------------------------------
    "log_conectado":     ("conectado al sistema", "connected to the system"),
    "log_sin_estado":    ("se dejo de recibir el estado del sistema",
                          "the system state stopped arriving"),
    "log_sin_router":    ("input_router no responde; el comando no salio",
                          "input_router is not answering; the command did not go out"),
    "log_sin_respuesta": ("{accion}: sin respuesta", "{accion}: no answer"),
    "log_rechazo":       ("{accion}: {motivo}", "{accion}: {motivo}"),
}


class Traductor:
    """Holds the current language and hands out strings.

    One instance, imported as `t`, so a widget deep in a phase-five panel does
    not have to be handed a translator down through four constructors.
    """

    def __init__(self, idioma=IDIOMA_POR_DEFECTO):
        self._i = IDIOMAS.index(IDIOMA_POR_DEFECTO)
        self.cambiar(idioma)

    @property
    def idioma(self):
        return IDIOMAS[self._i]

    def cambiar(self, idioma):
        """Returns True if the language actually changed."""
        if idioma not in IDIOMAS:
            return False
        nuevo = IDIOMAS.index(idioma)
        if nuevo == self._i:
            return False
        self._i = nuevo
        return True

    def __call__(self, clave, **fmt):
        par = TEXTOS.get(clave)
        if par is None:
            # Visible on purpose. A missing key that silently renders blank is a
            # label nobody notices is gone until a user asks what the empty box
            # was for.
            return "<%s?>" % clave
        texto = par[self._i]
        return texto.format(**fmt) if fmt else texto


t = Traductor()


def comprobar():
    """Every key has both languages and the same placeholders in each.

    A placeholder present in one language and missing in the other does not fail
    where it is written: it fails at `format()`, in that language, in front of
    whoever switched to it.
    """
    import re
    problemas = []
    for clave, par in TEXTOS.items():
        if len(par) != len(IDIOMAS):
            problemas.append("%s: %d idiomas, se esperaban %d"
                             % (clave, len(par), len(IDIOMAS)))
            continue
        campos = [frozenset(re.findall(r"\{(\w+)\}", texto)) for texto in par]
        if len(set(campos)) != 1:
            problemas.append("%s: huecos distintos entre idiomas: %s" % (clave, campos))
        for texto in par:
            if not texto:
                problemas.append("%s: texto vacio" % clave)
    return problemas
