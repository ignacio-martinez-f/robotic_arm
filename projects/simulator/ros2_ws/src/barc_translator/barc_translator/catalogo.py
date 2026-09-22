"""Lo que dice el sistema, en cada idioma.

Este es el unico sitio del proyecto donde vive una traduccion de los mensajes de
los nodos. Los nodos NO participan: siguen publicando su texto como siempre, y
ninguno sabe que esto existe.

COMO SE CASA
  La clave es el texto tal y como sale del nodo, con `{}` donde el nodo mete un
  valor. Casar contra texto ya escrito -- en vez de contra un codigo -- es lo
  que permite no tocar a nadie, y tiene un precio: si alguien reescribe un
  mensaje en su nodo, la entrada deja de casar. No se rompe nada, se muestra el
  original; y `Translate` lo dice en `known`, para que se sepa.

  Las entradas con `{}` se prueban DESPUES de las exactas y en el orden de esta
  lista, asi que las mas especificas van antes.

QUE NO SE TRADUCE, Y POR QUE
  IDLE, JOG, MOVE, AUTO, ESTOP, ALARM, TEACH se quedan como estan en los dos
  idiomas. Son el vocabulario de la maquina, no una frase: una CNC dice Idle y
  Run en cualquier idioma, y el banner de la GUI ya da la version en palabras.
  Traducirlos ademas partiria en dos el vocabulario con el que se habla del
  sistema en la documentacion y en los tests.

  Los nombres propios tampoco: nodos (`route_manager`), marcos (`base_link`),
  rutas y puntos que ha escrito el usuario.

PARA ANADIR UN IDIOMA
  Una clave mas en cada diccionario y el codigo en IDIOMAS. Nada mas: ni un
  nodo se entera, ni hay que recompilar mensajes.
"""

IDIOMAS = ("es", "en")


def _e(patron, es, en):
    return (patron, {"es": es, "en": en})


# El orden importa solo entre las que llevan {}: se prueban de arriba abajo.
ENTRADAS = [
    # ---------------------------------------------------------- mode_manager
    _e("ready", "listo", "ready"),
    _e("mode_manager ready, IDLE",
       "mode_manager listo, IDLE", "mode_manager ready, IDLE"),
    _e("paro de emergencia fisico",
       "paro de emergencia fisico", "physical emergency stop"),
    _e("ESTOP fisico: el boton esta pulsado",
       "ESTOP fisico: el boton esta pulsado",
       "physical ESTOP: the button is pressed"),
    _e("boton liberado; rearma para continuar",
       "boton liberado; rearma para continuar",
       "button released; rearm to continue"),
    _e("el boton de emergencia se libero; falta rearmar",
       "el boton de emergencia se libero; falta rearmar",
       "the emergency button was released; it still needs rearming"),
    _e("el paro fisico sigue activo: libera el boton de emergencia en el brazo",
       "el paro fisico sigue activo: libera el boton de emergencia en el brazo",
       "the physical stop is still engaged: release the button on the arm"),
    _e("sin noticias del enlace", "sin noticias del enlace", "no news from the link"),
    _e("sin noticias del enlace: se deja de autorizar movimiento",
       "sin noticias del enlace: se deja de autorizar movimiento",
       "no news from the link: motion is no longer authorised"),
    _e("rearmado, IDLE", "rearmado, IDLE", "rearmed, IDLE"),
    _e("paro liberado; IDLE", "paro liberado; IDLE", "stop released; IDLE"),
    _e("alarm cleared, IDLE", "alarma borrada, IDLE", "alarm cleared, IDLE"),
    _e("estop is latched; call rearm first",
       "el paro esta enclavado; rearma primero",
       "estop is latched; call rearm first"),
    _e("motion in progress; cannot change the reference frame",
       "hay movimiento en curso; no se puede cambiar el marco de referencia",
       "motion in progress; cannot change the reference frame"),
    _e("motion in progress; stop it first or use force",
       "hay movimiento en curso; paralo primero o usa force",
       "motion in progress; stop it first or use force"),
    _e("alarm cleared ({}); IDLE", "alarma borrada ({}); IDLE",
       "alarm cleared ({}); IDLE"),
    _e("alarm active ({}); clear it first",
       "hay una alarma activa ({}); borrala primero",
       "alarm active ({}); clear it first"),
    _e("alarm active ({}); use clear_alarm",
       "hay una alarma activa ({}); usa clear_alarm",
       "alarm active ({}); use clear_alarm"),
    _e("alarm raised: {}", "alarma levantada: {}", "alarm raised: {}"),
    _e("ALARMA {} ({}): {}", "ALARMA {} ({}): {}", "ALARM {} ({}): {}"),
    _e("alarm: {}", "alarma: {}", "alarm: {}"),
    _e("reference frame -> {}", "marco de referencia -> {}", "reference frame -> {}"),
    _e("reference frame {}", "marco de referencia {}", "reference frame {}"),
    _e("unknown frame '{}'", "marco desconocido '{}'", "unknown frame '{}'"),

    # nombres de alarma
    _e("none", "ninguna", "none"),
    _e("base tilt", "inclinacion de la base", "base tilt"),
    _e("joint outside its travel", "junta fuera de su recorrido",
       "joint outside its travel"),
    _e("encoder mismatch", "desfase de encoder", "encoder mismatch"),
    _e("homing failed", "fallo el homing", "homing failed"),
    _e("route holds unreachable points", "la ruta tiene puntos inalcanzables",
       "route holds unreachable points"),
    _e("fault", "fallo", "fault"),
    _e("encoder sin lectura", "encoder sin lectura", "encoder not reading"),
    _e("bus de encoders caido", "bus de encoders caido", "encoder bus down"),
    _e("driver apagado sin motivo", "driver apagado sin motivo",
       "driver de-energised for no reason"),

    # nombres de severidad
    _e("aviso", "aviso", "notice"),
    _e("bloqueante", "bloqueante", "blocking"),
    _e("parada", "parada", "halt"),
    _e("corte de potencia", "corte de potencia", "power cut"),

    # ------------------------------------------------------ motion_controller
    _e("motion_controller ready", "motion_controller listo",
       "motion_controller ready"),
    _e("goal reached", "meta alcanzada", "goal reached"),
    _e("goal refused: the arm is already busy",
       "meta rechazada: el brazo ya esta ocupado",
       "goal refused: the arm is already busy"),
    _e("route refused: the arm is already busy",
       "ruta rechazada: el brazo ya esta ocupado",
       "route refused: the arm is already busy"),
    _e("a route is already loaded", "ya hay una ruta cargada",
       "a route is already loaded"),
    _e("paused; play replans from here", "en pausa; play replanifica desde aqui",
       "paused; play replans from here"),
    _e("no IK solution for that pose",
       "no hay solucion de cinematica inversa para esa postura",
       "no IK solution for that pose"),
    _e("route_manager is not running", "route_manager no esta corriendo",
       "route_manager is not running"),
    _e("route_manager did not answer", "route_manager no contesto",
       "route_manager did not answer"),
    _e("paro de emergencia: se abandona lo que estaba corriendo",
       "paro de emergencia: se abandona lo que estaba corriendo",
       "emergency stop: whatever was running is abandoned"),
    _e("goal failed: {}", "la meta fallo: {}", "goal failed: {}"),
    _e("goal refused: {}", "meta rechazada: {}", "goal refused: {}"),
    _e("route refused: {}", "ruta rechazada: {}", "route refused: {}"),
    _e("route '{}' finished", "la ruta '{}' termino", "route '{}' finished"),
    _e("route '{}' has no steps", "la ruta '{}' no tiene pasos",
       "route '{}' has no steps"),
    _e("no reachable waypoint named '{}'",
       "no hay ningun punto alcanzable llamado '{}'",
       "no reachable waypoint named '{}'"),
    _e("expected {} joint values, got {}",
       "se esperaban {} valores de junta y llegaron {}",
       "expected {} joint values, got {}"),
    _e("unknown coordinate system {}", "sistema de coordenadas desconocido {}",
       "unknown coordinate system {}"),
    _e("unknown target type {}", "tipo de destino desconocido {}",
       "unknown target type {}"),
    _e("no se pudo calcular el jog ({})", "no se pudo calcular el jog ({})",
       "could not work out the jog ({})"),
    _e("tool: {}", "herramienta: {}", "tool: {}"),

    # ------------------------------------------------------------ input_router
    _e("yendo a la postura de reposo", "yendo a la postura de reposo",
       "going to the rest pose"),
    _e("ruta '{}' lanzada en ciclo", "ruta '{}' lanzada en ciclo",
       "route '{}' started, cycling"),
    _e("ruta '{}' lanzada", "ruta '{}' lanzada", "route '{}' started"),
    _e("punto {} guardado en '{}'", "punto {} guardado en '{}'",
       "point {} saved in '{}'"),
    _e("paso de {} mm: el jog no planifica, asi que el TCP no ira en linea recta",
       "paso de {} mm: el jog no planifica, asi que el TCP no ira en linea recta",
       "{} mm step: a jog does not plan, so the TCP will not travel in a straight line"),

    # ----------------------------------------------------------- route_manager
    _e("'{}' does not exist (pass create to make it)",
       "'{}' no existe (pasa create para crearla)",
       "'{}' does not exist (pass create to make it)"),
    _e("'{}' loaded with {} step(s) that will not work",
       "'{}' cargada con {} paso(s) que no van a funcionar",
       "'{}' loaded with {} step(s) that will not work"),
    _e("'{}': {} step(s)", "'{}': {} paso(s)", "'{}': {} step(s)"),
    _e("'{}' {} in '{}'", "'{}' {} en '{}'", "'{}' {} in '{}'"),
    _e("no point '{}' in '{}'", "no hay ningun punto '{}' en '{}'",
       "no point '{}' in '{}'"),
    _e("action '{}' inserted at {}", "accion '{}' insertada en {}",
       "action '{}' inserted at {}"),
    _e("route '{}' deleted", "ruta '{}' borrada", "route '{}' deleted"),
    _e("route library {}: {} route(s)", "biblioteca de rutas {}: {} ruta(s)",
       "route library {}: {} route(s)"),
    _e("library at {}: {} route(s)", "biblioteca en {}: {} ruta(s)",
       "library at {}: {} route(s)"),

    # ------------------------------------------------------------ tool_manager
    _e("'{}' does not support '{}'", "'{}' no admite '{}'",
       "'{}' does not support '{}'"),
    _e("'{}' done on '{}'", "'{}' hecho sobre '{}'", "'{}' done on '{}'"),
    _e("tool library: {} tool(s), fitted: {}",
       "biblioteca de herramientas: {} herramienta(s), montada: {}",
       "tool library: {} tool(s), fitted: {}"),

    # ---------------------------------------------------------- gamepad_driver
    _e("mando desarmado por inactividad", "mando desarmado por inactividad",
       "pad disarmed through inactivity"),
    _e("mando desarmado", "mando desarmado", "pad disarmed"),
    _e("input_router no responde", "input_router no responde",
       "input_router is not answering"),
    _e("mando armado; se desarma solo tras {} s sin uso",
       "mando armado; se desarma solo tras {} s sin uso",
       "pad armed; it disarms itself after {} s unused"),
    _e("gamepad_driver listo, {} perfil(es); arma el mando con {}",
       "gamepad_driver listo, {} perfil(es); arma el mando con {}",
       "gamepad_driver ready, {} profile(s); arm the pad with {}"),
    _e("paso x{}", "paso x{}", "step x{}"),
    _e("jog {}", "jog {}", "jog {}"),

    # ---------------------------------------------------------- system_watchdog
    _e("boton de paro PULSADO", "boton de paro PULSADO", "stop button PRESSED"),
    _e("boton de paro liberado; falta rearmar",
       "boton de paro liberado; falta rearmar",
       "stop button released; it still needs rearming"),
    _e("boton de paro (simulado) PULSADO", "boton de paro (simulado) PULSADO",
       "stop button (simulated) PRESSED"),
    _e("boton de paro (simulado) liberado", "boton de paro (simulado) liberado",
       "stop button (simulated) released"),
    _e("enlace con el brazo restablecido", "enlace con el brazo restablecido",
       "link to the arm restored"),
    _e("se perdio el enlace con el brazo: no llega /joint_states",
       "se perdio el enlace con el brazo: no llega /joint_states",
       "lost the link to the arm: no /joint_states arriving"),
    _e("el brazo deja de reportar fallos", "el brazo deja de reportar fallos",
       "the arm stops reporting faults"),
    _e("la causa de la alarma ya no esta; queda por borrar",
       "la causa de la alarma ya no esta; queda por borrar",
       "the cause of the alarm is gone; it is still to be cleared"),
    _e("revisa el detalle del nodo que reporta",
       "revisa el detalle del nodo que reporta",
       "check the detail from the node reporting it"),
    _e("revisa el log del firmware", "revisa el log del firmware",
       "check the firmware log"),
    _e("mueve la junta dentro de su recorrido y borra la alarma",
       "mueve la junta dentro de su recorrido y borra la alarma",
       "move the joint back inside its travel and clear the alarm"),
    _e("no bloquea nada; vuelve a lanzarlo cuando quieras",
       "no bloquea nada; vuelve a lanzarlo cuando quieras",
       "it blocks nothing; launch it again whenever you like"),
    _e("reinicia la capa de aplicacion", "reinicia la capa de aplicacion",
       "restart the application layer"),
    _e("reinicia la capa de aplicacion: {}", "reinicia la capa de aplicacion: {}",
       "restart the application layer: {}"),
    _e("reinicia la capa de aplicacion, y revisa su log",
       "reinicia la capa de aplicacion, y revisa su log",
       "restart the application layer, and check its log"),
    _e("reinicia la capa de aplicacion: {}, y revisa su log",
       "reinicia la capa de aplicacion: {}, y revisa su log",
       "restart the application layer: {}, and check its log"),
    _e("dejo de responder: {}", "dejo de responder: {}", "stopped responding: {}"),
    _e("no esta corriendo: {}", "no esta corriendo: {}", "not running: {}"),
    _e("el brazo reporta el fallo {}", "el brazo reporta el fallo {}",
       "the arm reports fault {}"),
    _e("el brazo reporta un fallo desconocido ({})",
       "el brazo reporta un fallo desconocido ({})",
       "the arm reports an unknown fault ({})"),
    _e("el bus de encoders no responde", "el bus de encoders no responde",
       "the encoder bus is not answering"),
    _e("ALARMA: {}", "ALARMA: {}", "ALARM: {}"),
    _e("[sim] se enviaria al brazo: {} (sin firmware conectado)",
       "[sim] se enviaria al brazo: {} (sin firmware conectado)",
       "[sim] would be sent to the arm: {} (no firmware connected)"),
    _e("system_watchdog listo; vigila {} nodo(s) de nucleo y {} opcional(es), {} s de gracia al arrancar",
       "system_watchdog listo; vigila {} nodo(s) de nucleo y {} opcional(es), {} s de gracia al arrancar",
       "system_watchdog ready; watching {} core node(s) and {} optional, {} s of grace at startup"),
    _e("system_watchdog listo; vigila {} nodo(s) de nucleo y {} opcional(es), {} s de gracia al arrancar; boton de paro SIMULADO",
       "system_watchdog listo; vigila {} nodo(s) de nucleo y {} opcional(es), {} s de gracia al arrancar; boton de paro SIMULADO",
       "system_watchdog ready; watching {} core node(s) and {} optional, {} s of grace at startup; stop button SIMULATED"),
    _e("system_watchdog listo; vigila {} nodo(s) de nucleo y {} opcional(es), {} s de gracia al arrancar; fallos del brazo SIMULABLES",
       "system_watchdog listo; vigila {} nodo(s) de nucleo y {} opcional(es), {} s de gracia al arrancar; fallos del brazo SIMULABLES",
       "system_watchdog ready; watching {} core node(s) and {} optional, {} s of grace at startup; arm faults SIMULABLE"),
    _e("system_watchdog listo; vigila {} nodo(s) de nucleo y {} opcional(es), {} s de gracia al arrancar; boton de paro SIMULADO; fallos del brazo SIMULABLES",
       "system_watchdog listo; vigila {} nodo(s) de nucleo y {} opcional(es), {} s de gracia al arrancar; boton de paro SIMULADO; fallos del brazo SIMULABLES",
       "system_watchdog ready; watching {} core node(s) and {} optional, {} s of grace at startup; stop button SIMULATED; arm faults SIMULABLE"),
    # ---------------------------------------------------- las que faltaban
    _e("yendo al punto '{}'", "yendo al punto '{}'", "going to point '{}'"),
    _e("{}: sin respuesta", "{}: sin respuesta", "{}: no answer"),
    _e("{} route(s)", "{} ruta(s)", "{} route(s)"),
    _e("{} cannot be requested", "no se puede pedir {}", "{} cannot be requested"),
    _e("{} is not requested, it is reported: {}",
       "{} no se pide, se reporta: {}",
       "{} is not requested, it is reported: {}"),
    _e("{} fuera de recorrido: {} grados", "{} fuera de recorrido: {} grados",
       "{} outside its travel: {} degrees"),
    _e("{} (mode_manager no responde para alarmar)",
       "{} (mode_manager no responde para alarmar)",
       "{} (mode_manager is not answering to raise it)"),
    # ---- las que fue senalando el propio traductor al usar el sistema ----
    # Salieron del informe "sin traducir", que es de lo que sirve: la lista de
    # lo que falta cae sola de usar el sistema en vez de releer siete nodos.
    _e("LA BASE ESTA VOLCANDO", "LA BASE ESTA VOLCANDO", "THE BASE IS TIPPING"),
    _e("la base esta desnivelada", "la base esta desnivelada",
       "the base is off level"),
    _e("nivela la base y borra la alarma", "nivela la base y borra la alarma",
       "level the base and clear the alarm"),
    _e("apartate, endereza el brazo y rearmalo",
       "apartate, endereza el brazo y rearmalo",
       "stand clear, straighten the arm and rearm it"),
    _e("sin lectura de encoder ({})", "sin lectura de encoder ({})",
       "no encoder reading ({})"),
    _e("revisa el conector del encoder de esa junta",
       "revisa el conector del encoder de esa junta",
       "check that joint's encoder connector"),
    _e("revisa el bus y el nodo que lee los encoders",
       "revisa el bus y el nodo que lee los encoders",
       "check the bus and the node that reads the encoders"),
    _e("input_router listo; escucha jog en {}",
       "input_router listo; escucha jog en {}",
       "input_router ready; listening for jog on {}"),
    _e("{}: sin /system_state: nadie esta autorizando",
       "{}: sin /system_state: nadie esta autorizando",
       "{}: no /system_state: nobody is authorising"),
    _e("reinicio anunciado: {} s sin alarmar por nodos ausentes",
       "reinicio anunciado: {} s sin alarmar por nodos ausentes",
       "restart announced: {} s without alarming on absent nodes"),
    _e("la capa volvio; se vigila de nuevo",
       "la capa volvio; se vigila de nuevo",
       "the layer is back; watching again"),
    _e("goal", "meta", "goal"),
    _e("route", "ruta", "route"),
    _e("jog", "jog", "jog"),
    _e("paro de emergencia solicitado", "paro de emergencia solicitado",
       "emergency stop requested"),
    _e("edit: no route named '{}'", "edit: no hay ninguna ruta '{}'",
       "edit: no route named '{}'"),
    _e("point '{}' deleted", "punto '{}' borrado", "point '{}' deleted"),
    _e("point renamed to '{}'", "punto renombrado a '{}'",
       "point renamed to '{}'"),
]


# El vocabulario de la maquina: identico en los dos idiomas, a proposito.
#
# Estan en la tabla aunque no cambien, y no es redundante. Sin entrada, cada
# "IDLE -> JOG" se contaria como una frase sin traducir y llenaria de ruido
# justo el informe que sirve para saber que FALTA por traducir. Aqui dicen lo
# que hay que decir: se reconocen, y se dejan como estan.
#
# Van al final porque los patrones se prueban en orden y estos son los mas
# generales: cualquier entrada de arriba que empiece igual gana.
MODOS = ("IDLE", "JOG", "MOVE", "AUTO", "ESTOP", "ALARM", "TEACH")

for _m in MODOS:
    ENTRADAS.append(_e(_m, _m, _m))
    # "IDLE -> JOG", y la misma con una coletilla detras.
    ENTRADAS.append(_e(_m + " -> {}", _m + " -> {}", _m + " -> {}"))
    # "JOG: jog" -- el modo y que lo tiene ocupado, que es vocabulario tambien.
    ENTRADAS.append(_e(_m + ": {}", _m + ": {}", _m + ": {}"))


def comprobar():
    """Cada entrada tiene todos los idiomas y los mismos huecos en todos.

    Un hueco de mas en un idioma no falla donde se escribe: falla al sustituir,
    en ese idioma, delante de quien lo eligio.
    """
    problemas = []
    vistos = set()
    for patron, textos in ENTRADAS:
        if patron in vistos:
            problemas.append("%r: entrada repetida" % patron)
        vistos.add(patron)
        faltan = [i for i in IDIOMAS if i not in textos]
        if faltan:
            problemas.append("%r: falta %s" % (patron, ", ".join(faltan)))
            continue
        huecos = patron.count("{}")
        for idioma, texto in textos.items():
            if texto.count("{}") != huecos:
                problemas.append("%r: %s tiene %d huecos y el patron %d"
                                 % (patron, idioma, texto.count("{}"), huecos))
            if not texto:
                problemas.append("%r: %s vacio" % (patron, idioma))
    return problemas
