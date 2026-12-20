# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""What the system says, in each language.

This is the one place in the project where the nodes' messages are
translated. The nodes take no part: they publish their text in English, and
none of them knows this table exists.

HOW A LINE IS MATCHED
  The key is the English text exactly as the node writes it, with `{}` where
  the node drops a value in. Matching on finished text instead of a code is
  what leaves the nodes untouched, and it has a price: reword a message in
  its node and its entry stops matching. Nothing breaks, the English is shown,
  and `Translate` reports it in `known` so the gap is visible.

  Entries with `{}` are tried after the exact ones, the most specific first
  (the one with the most fixed text), so their order in this list does not
  matter.

WHAT IS NOT TRANSLATED, AND WHY
  The machine's vocabulary (MACHINE_WORDS) stays as it is in every language.
  Those are states, not sentences: a CNC says Idle and Run in any language,
  and the GUI banner already gives the words. Translating them would also
  split the vocabulary the documentation and the tests are written in.

  Proper names neither: nodes (`routine_manager`), frames (`base_link`), ports
  (SIM, USB, WiFi), and the routines and points the operator named.

ADDING A LANGUAGE
  One more key in each entry and its code in LANGUAGES. No node is touched and
  no message is regenerated.

Lo que dice el sistema, en cada idioma.

Este es el unico sitio del proyecto donde se traducen los mensajes de los
nodos. Los nodos no participan: publican su texto en ingles, y ninguno sabe
que esta tabla existe.

COMO SE CASA UNA LINEA
  La clave es el texto en ingles tal y como lo escribe el nodo, con `{}` donde
  el nodo mete un valor. Casar contra texto ya escrito, y no contra un codigo,
  es lo que deja a los nodos sin tocar, y tiene un precio: si se reescribe un
  mensaje en su nodo, su entrada deja de casar. No se rompe nada, se muestra
  el ingles, y `Translate` lo dice en `known` para que se vea lo que falta.

  Las entradas con `{}` se prueban despues de las exactas, primero la mas
  especifica (la que tiene mas texto fijo), asi que su orden en esta lista no
  importa.

QUE NO SE TRADUCE, Y POR QUE
  El vocabulario de la maquina (MACHINE_WORDS) se queda igual en todos los
  idiomas. Son estados, no frases: una CNC dice Idle y Run en cualquier
  idioma, y el banner de la GUI ya da las palabras. Traducirlos ademas
  partiria en dos el vocabulario de la documentacion y de los tests.

  Los nombres propios tampoco: nodos (`routine_manager`), marcos (`base_link`),
  puertos (SIM, USB, WiFi), y las rutinas y puntos que ha nombrado el operador.

PARA ANADIR UN IDIOMA
  Una clave mas en cada entrada y su codigo en LANGUAGES. No se toca ningun
  nodo ni se regenera ningun mensaje.
"""

LANGUAGES = ("es", "en")


def _e(key, es):
    """One entry: the node's English text, which is also its key, and its Spanish.

    Una entrada: el texto en ingles del nodo, que es tambien su clave, y su
    castellano.
    """
    return (key, {"es": es, "en": key})


ENTRIES = [
    # ----------------------------------------------------------------------
    # mode_manager
    # ----------------------------------------------------------------------
    # TOOL_CHANGE
    _e("TOOL_CHANGE -> {}: the planner has the fitted tool",
       "TOOL_CHANGE -> {}: el planificador tiene la herramienta montada"),
    _e("tool change: the planner is being given the fitted tool ({})",
       "cambio de herramienta: el planificador recibe la herramienta montada ({})"),
    _e("the planner did not take the fitted tool in {} s: {}",
       "el planificador no tomo la herramienta montada en {} s: {}"),
    _e("look at move_group's output in /tmp/arm_launch.log; close the port and "
       "open it again, or fit the tool again",
       "revisa la salida de move_group en /tmp/arm_launch.log; cierra el puerto "
       "y abrelo de nuevo, o vuelve a montar la herramienta"),
    _e("change the tool: fit another one from the Tool tab",
       "cambia la herramienta: monta otra desde la pestana Herramienta"),
    _e("mode_manager ready; {}", "mode_manager listo; {}"),
    _e("{} -> {} (forced)", "{} -> {} (forzado)"),
    _e("{} is not requested, it is reported: {}", "{} no se pide, se reporta: {}"),
    _e("{} cannot be requested", "no se puede pedir {}"),
    _e("NO_PORT is not requested, it is reported: choose a port: connect through ui_action",
       "NO_PORT no se pide, se reporta: elige un puerto: connect por la puerta"),
    _e("DISCONNECTED is not requested, it is reported: entered on its own: the chosen port does not answer",
       "DISCONNECTED no se pide, se reporta: se entra solo: el puerto puesto no responde"),
    _e("send a jog step on /jog_step", "manda un paso de jog por /jog_step"),
    _e("send a goal to move_to_position", "manda una meta a move_to_position"),
    _e("send a routine to execute_routine", "manda una rutina a execute_routine"),
    _e("call ~/estop", "llama a ~/estop"),
    _e("raised by whoever detects the fault", "la levanta quien detecta el fallo"),
    _e("choose a port: connect through ui_action", "elige un puerto: connect por la puerta"),
    _e("entered on its own: the chosen port does not answer",
       "se entra solo: el puerto puesto no responde"),

    # severities
    # severidades
    _e("notice", "aviso"),
    _e("blocking", "bloqueante"),
    _e("halt", "parada"),
    _e("power cut", "corte de potencia"),

    # alarm causes
    # causas de alarma
    _e("none", "ninguna"),
    _e("base tilt", "inclinacion de la base"),
    _e("joint outside its travel", "junta fuera de su recorrido"),
    _e("encoder mismatch", "desfase de encoder"),
    _e("homing failed", "fallo el homing"),
    _e("routine holds unreachable points", "la rutina tiene puntos inalcanzables"),
    _e("fault", "fallo"),
    _e("encoder not reading", "encoder sin lectura"),
    _e("encoder bus down", "bus de encoders caido"),
    _e("driver de-energised for no reason", "driver apagado sin motivo"),

    # what to do about each cause
    # que hacer ante cada causa
    _e("right the base and check its footing, then clear the alarm",
       "levantar la base y verificar el apoyo, luego borrar la alarma"),
    _e("move the joint back inside its travel and clear the alarm",
       "mueve la junta dentro de su recorrido y borra la alarma"),
    _e("check the motor coupling and redo the homing",
       "verificar el acople del motor y rehacer el homing"),
    _e("check the reference sensor and repeat the homing",
       "revisar el sensor de referencia y repetir el homing"),
    _e("fix the points outside the limits or teach the routine again",
       "corregir los puntos fuera de limite o volver a ensenar la rutina"),
    _e("check that joint's encoder connector",
       "revisa el conector del encoder de esa junta"),
    _e("check the encoder bus and the node that reads it",
       "revisar el bus de encoders y el nodo que los lee"),
    _e("check that driver's power supply and enable line",
       "revisar la alimentacion y el enable de ese driver"),
    _e("check the detail and clear the alarm", "revisar el detalle y borrar la alarma"),

    # the stop
    # el paro
    _e("physical emergency stop", "paro de emergencia fisico"),
    _e("physical ESTOP: the button is pressed", "ESTOP fisico: el boton esta pulsado"),
    _e("button released; rearm to continue", "boton liberado; rearma para continuar"),
    _e("the emergency button was released; rearm still needed",
       "el boton de emergencia se libero; falta rearmar"),
    _e("emergency stop requested", "paro de emergencia solicitado"),
    _e("ESTOP: emergency stop requested", "ESTOP: paro de emergencia solicitado"),
    _e("estop requested", "paro solicitado"),
    _e("estop engaged", "paro activado"),
    _e("estop is latched; call rearm first", "el paro esta enclavado; rearma primero"),
    _e("no link to the arm: cannot rearm", "sin enlace con el brazo: no se puede rearmar"),
    _e("nothing to rearm", "no hay nada que rearmar"),
    _e("the physical stop is still engaged: release the emergency button on the arm",
       "el paro fisico sigue activo: libera el boton de emergencia en el brazo"),
    _e("cannot rearm: {}", "no se puede rearmar: {}"),
    _e("rearmed, IDLE", "rearmado, IDLE"),
    _e("rearmed; IDLE", "rearmado; IDLE"),
    _e("stop released; IDLE", "paro liberado; IDLE"),
    _e("stop released; DISABLED", "paro liberado; DESARMADO"),
    _e("stop released; the first HOME goes without the soft limits",
       "paro liberado; el primer HOME va sin los limites de software"),
    _e("rearmed; DISABLED", "rearmado; DESARMADO"),
    _e("rearmed, DISABLED", "rearmado, DESARMADO"),
    _e("rearmed; HOME next", "rearmado; ahora HOME"),
    _e("rearmed: HOME first", "rearmado: primero HOME"),
    _e("rearming", "rearmando"),

    # the drives: the power-on protocol (enable, first HOME, disable)
    # los drivers: el protocolo de encendido (activar, primer HOME, desactivar)
    _e("DISABLED -> IDLE: drives on; the first HOME goes without the soft limits",
       "DESARMADO -> REPOSO: drivers encendidos; el primer HOME va sin los limites "
       "de software"),
    _e("IDLE -> DISABLED: drives off", "REPOSO -> DESARMADO: drivers apagados"),
    _e("first HOME done: the soft limits hold",
       "primer HOME hecho: los limites de software rigen"),
    _e("enabled: HOME first", "armado: primero HOME"),
    _e("enabled", "armado"),
    _e("disabled", "desarmado"),
    _e("homed", "en HOME"),
    _e("already enabled", "ya estaba armado"),
    _e("already disabled", "ya estaba desarmado"),
    _e("enabling", "armando"),
    _e("first HOME", "primer HOME"),
    _e("no arm connected: open a port first", "no hay brazo conectado: abre un puerto primero"),
    _e("alarm active ({}): clear it first", "alarma activa ({}): borrala primero"),
    _e("the tool is being changed: wait until the planner has it",
       "se esta cambiando la herramienta: espera a que el planificador la tenga"),
    _e("the arm is moving: stop it first", "el brazo se esta moviendo: detenlo primero"),
    _e("the drives are off", "los drivers estan apagados"),
    _e("the arm is disabled: enable it first", "el brazo esta desarmado: armalo primero"),
    _e("the first HOME is not done yet", "el primer HOME aun no esta hecho"),

    # the real arm's readiness (arm_control's /arm_readiness) refusing the
    # arming; the reason itself is arm_control's, in its own section. The
    # checklist is spelled out at this level too: nested under "{} refused: {}"
    # (input_router) it would sit one level deeper than the translator goes.
    # la disposicion del brazo real (/arm_readiness de arm_control) negando el
    # armado; el motivo es de arm_control, en su propia seccion. La lista de
    # armado se escribe tambien a este nivel: anidada bajo "{} refused: {}"
    # (input_router) quedaria un nivel mas hondo de lo que llega el traductor.
    _e("the arm cannot be armed: {}", "el brazo no se puede armar: {}"),
    _e("cannot rearm: the arm cannot be armed: {}",
       "no se puede rearmar: el brazo no se puede armar: {}"),
    _e("set_driver takes jN:on, jN:off or all:off, N from 1 to 6",
       "set_driver lleva jN:on, jN:off o all:off, N de 1 a 6"),
    _e("zero_joint takes jN, N from 1 to 6", "zero_joint lleva jN, N de 1 a 6"),
    _e("control_mode takes closed:jN[,jN...], closed:all or closed:none, N from 1 to 6",
       "control_mode lleva closed:jN[,jN...], closed:all o closed:none, N de 1 a 6"),
    _e("the arm cannot be armed: arming checklist: {}",
       "el brazo no se puede armar: lista de armado: {}"),
    _e("the arm cannot be armed: arming checklist: {}; {}",
       "el brazo no se puede armar: lista de armado: {}; {}"),
    _e("arm_control has not said whether the arm is ready",
       "arm_control no ha dicho si el brazo esta listo"),
    _e("not ready", "no listo"),

    # one driver changed by hand (~/set_driver, the GUI's Status > Advanced)
    # and the rearm that turns them all on again
    # un driver cambiado a mano (~/set_driver, Estado > Avanzado de la GUI) y
    # el rearme que los vuelve a encender todos
    _e("no joint {}: 1 to {}", "no hay junta {}: de 1 a {}"),
    _e("only on the real arm, over USB or WiFi", "solo con el brazo real, por USB o WiFi"),
    _e("the stop is latched: release it first", "el paro esta enclavado: liberalo primero"),
    _e("J{} energised", "J{} energizado"),
    _e("J{} de-energised", "J{} desenergizado"),
    _e("every driver de-energised", "todos los drivers desenergizados"),
    _e("every driver de-energised by hand, DISABLED: arm to work",
       "todos los drivers desenergizados a mano, DESARMADO: arma para trabajar"),
    _e("every driver de-energised by hand; DISABLED until the arm is armed again",
       "todos los drivers desenergizados a mano; DESARMADO hasta armar de nuevo el brazo"),
    _e("J{} energised by hand, DISABLED: arm to work",
       "J{} energizado a mano, DESARMADO: arma para trabajar"),
    _e("J{} de-energised by hand, DISABLED: arm to work",
       "J{} desenergizado a mano, DESARMADO: arma para trabajar"),
    _e("driver J{} energised by hand; DISABLED until the arm is armed again",
       "driver J{} energizado a mano; DESARMADO hasta armar de nuevo el brazo"),
    _e("driver J{} de-energised by hand; DISABLED until the arm is armed again",
       "driver J{} desenergizado a mano; DESARMADO hasta armar de nuevo el brazo"),
    # the stop released: the arm disarmed, its next arming the rearm
    # el paro liberado: el brazo desarmado, su proximo armado es el rearme
    _e("stop released, DISABLED: rearm to work",
       "paro liberado, DESARMADO: rearma para trabajar"),
    _e("stop released, DISABLED", "paro liberado, DESARMADO"),
    _e("button released, DISABLED: rearm to work",
       "boton liberado, DESARMADO: rearma para trabajar"),
    _e("button released, DISABLED", "boton liberado, DESARMADO"),
    _e("silent stop: the arm lost the CAN bus to the encoders' node for 3 s",
       "paro silencioso: el brazo perdio el bus CAN al nodo de los encoders por 3 s"),
    _e("silent stop: the arm lost the host for 3 s",
       "paro silencioso: el brazo perdio al host por 3 s"),
    _e("silent stop: a joint does not follow its order",
       "paro silencioso: una junta no sigue su orden"),
    _e("a joint does not follow its order ({})", "una junta no sigue su orden ({})"),
    # The central's own lines (firmware, hw variant, Stage 5): arm_control
    # logs them as they come (ConsoleLine seq 0).
    # Las lineas propias de la central (firmware, variante hw, Etapa 5):
    # arm_control las registra tal cual llegan (ConsoleLine seq 0).
    _e("STOP button pressed", "boton de PARO presionado"),
    _e("STOP button released", "boton de PARO liberado"),
    _e("CAN link with the node up", "enlace CAN con el nodo arriba"),
    _e("CAN link with the node lost", "enlace CAN con el nodo perdido"),
    _e("CAN link back", "enlace CAN de vuelta"),
    _e("the node speaks CAN protocol {}, the central {}: not accepted",
       "el nodo habla el protocolo CAN {}, la central el {}: no se acepta"),
    _e("host silent for 3 s: silent stop", "host en silencio por 3 s: paro silencioso"),
    _e("host heard again", "host escuchado de nuevo"),
    _e("CAN bus silent with a driver on: silent stop",
       "bus CAN en silencio con un driver encendido: paro silencioso"),
    _e("J{} does not follow its order ({} deg apart): silent stop",
       "J{} no sigue su orden ({} grados de diferencia): paro silencioso"),
    _e("J{}'s following fault forgotten: the stop was released",
       "falla de seguimiento de J{} olvidada: se libero el paro"),
    _e("braked: drivers cut but J2, J3 and J5", "frenado: drivers cortados salvo J2, J3 y J5"),
    _e("braked: the drivers stay as they are", "frenado: los drivers quedan como estaban"),
    # The node's events, in the central's words (node_words.c).
    # Los eventos del nodo, en palabras de la central (node_words.c).
    _e("node: J{} zero set (button)", "nodo: cero de J{} fijado (boton)"),
    _e("node: J{} zero set (command)", "nodo: cero de J{} fijado (comando)"),
    _e("node: J{} zero refused: the arm is armed",
       "nodo: cero de J{} rechazado: el brazo esta armado"),
    _e("node: J{} zero refused: the arm is moving",
       "nodo: cero de J{} rechazado: el brazo se esta moviendo"),
    _e("node: J{} zero refused: its encoder does not read",
       "nodo: cero de J{} rechazado: su encoder no lee"),
    _e("node: J{} zero refused: no such joint", "nodo: cero de J{} rechazado: no existe esa junta"),
    _e("node: J{} zero refused: the CAN link is down",
       "nodo: cero de J{} rechazado: el enlace CAN esta caido"),
    _e("node: {} is not a valid combination", "nodo: {} no es una combinacion valida"),
    _e("node: tool safe mode applied", "nodo: modo seguro de la herramienta aplicado"),
    _e("node: tool safe mode refused: the arm is armed",
       "nodo: modo seguro de la herramienta rechazado: el brazo esta armado"),
    _e("node: tool safe mode not defined for this tool",
       "nodo: esta herramienta no tiene modo seguro"),
    _e("node: J{} encoder magnet out of range", "nodo: iman del encoder de J{} fuera de rango"),
    _e("node: J{} encoder magnet back in range", "nodo: iman del encoder de J{} de vuelta en rango"),
    _e("node: J{} encoder lost", "nodo: encoder de J{} perdido"),
    _e("node: J{} encoder back", "nodo: encoder de J{} de vuelta"),
    _e("node: tilt sensor lost", "nodo: sensor de inclinacion perdido"),
    _e("node: tilt sensor back", "nodo: sensor de inclinacion de vuelta"),
    _e("node: temperature normal", "nodo: temperatura normal"),
    _e("node: temperature high", "nodo: temperatura alta"),
    _e("node: temperature critical", "nodo: temperatura critica"),
    _e("node: CAN link up", "nodo: enlace CAN arriba"),
    _e("node: I2C bus fault", "nodo: falla del bus I2C"),
    _e("node: tool T{} configuration incomplete, sent again",
       "nodo: configuracion de T{} incompleta, enviada de nuevo"),
    _e("node: tool T{} outputs incomplete, sent again",
       "nodo: salidas de T{} incompletas, enviadas de nuevo"),
    _e("node: tool outputs refused (stop, link down or no configuration)",
       "nodo: salidas de la herramienta rechazadas (paro, enlace caido o sin configuracion)"),
    _e("node: tool T{} outputs refused (stop, link down or no configuration)",
       "nodo: salidas de T{} rechazadas (paro, enlace caido o sin configuracion)"),
    _e("node: event {}", "nodo: evento {}"),
    _e("check that joint's motor, driver and coupling, then rearm",
       "revisa el motor, el driver y el acople de esa junta, y rearma"),
    _e("HOME first: the soft limits hold only after it",
       "primero HOME: los limites de software rigen solo despues"),
    _e("enable refused: {}", "armar rechazado: {}"),
    _e("enabled, but HOME did not go: {}", "armado, pero el HOME no salio: {}"),
    _e("enabled, but the state did not say so: press HOME",
       "armado, pero el estado no lo dijo: pulsa HOME"),
    _e("disable only from IDLE, with the arm at rest",
       "desarmar solo desde REPOSO, con el brazo quieto"),
    _e("to the rest posture, then the drives off",
       "a la postura de descanso, luego drivers apagados"),
    _e("going to the first HOME", "yendo al primer HOME"),
    _e("going to the rest posture", "yendo a la postura de descanso"),
    _e("the first HOME did not end: {}", "el primer HOME no termino: {}"),
    _e("the rest posture did not end: {}", "la postura de descanso no termino: {}"),
    _e("the first HOME refused by motion_controller",
       "motion_controller rechazo el primer HOME"),
    _e("the rest posture refused by motion_controller",
       "motion_controller rechazo la postura de descanso"),
    _e("first HOME, unplanned, in {} s", "primer HOME, sin planificar, en {} s"),
    _e("an unplanned move takes joint values only",
       "un movimiento sin planificar solo acepta valores de juntas"),
    _e("an unplanned move is only the first HOME after enabling",
       "un movimiento sin planificar es solo el primer HOME tras armar"),
    _e("no joint readings to start from", "no hay lecturas de juntas desde donde partir"),
    _e("[sim] would be sent to the arm: drives on (no firmware connected)",
       "[sim] se enviaria al brazo: drivers encendidos (no hay firmware conectado)"),
    _e("[sim] would be sent to the arm: drives off (no firmware connected)",
       "[sim] se enviaria al brazo: drivers apagados (no hay firmware conectado)"),
    _e("drives on not sent to the arm over {}: {}",
       "drivers encendidos no enviado al brazo por {}: {}"),
    _e("drives off not sent to the arm over {}: {}",
       "drivers apagados no enviado al brazo por {}: {}"),
    _e("drives on sent to the arm over {}", "drivers encendidos enviado al brazo por {}"),
    _e("drives off sent to the arm over {}", "drivers apagados enviado al brazo por {}"),
    _e("every driver on by hand sent to the arm over {}",
       "todos los drivers encendidos a mano enviado al brazo por {}"),
    _e("every driver on by hand not sent to the arm over {}: {}",
       "todos los drivers encendidos a mano no enviado al brazo por {}: {}"),
    _e("[sim] would be sent to the arm: every driver on by hand (no firmware connected)",
       "[sim] se enviaria al brazo: todos los drivers encendidos a mano (sin firmware "
       "conectado)"),

    # alarms
    # alarmas
    _e("ALARM {} ({}): {}", "ALARM {} ({}): {}"),
    _e("alarm: {}", "alarma: {}"),
    _e("alarm raised: {}", "alarma levantada: {}"),
    _e("alarm cleared, IDLE", "alarma borrada, IDLE"),
    _e("alarm cleared ({}); IDLE", "alarma borrada ({}); IDLE"),
    _e("alarm cleared with the stop's release ({})",
       "alarma borrada al liberar el paro ({})"),
    _e("alarm active ({}); clear it first", "hay una alarma activa ({}); borrala primero"),
    _e("alarm active ({}); use clear_alarm", "hay una alarma activa ({}); usa clear_alarm"),
    _e("no alarm to clear", "no hay alarma que borrar"),
    _e("notice withdrawn, its cause is gone ({}): {}",
       "aviso retirado, su causa ha desaparecido ({}): {}"),
    _e("the system alarm stays after closing the port ({}): {}; its cause does not depend on the port",
       "la alarma del sistema sigue tras cerrar el puerto ({}): {}; su causa no depende del puerto"),
    _e("alarm of the closed port withdrawn ({}): {}; if it persists, the arm reports it again on reconnecting",
       "alarma del puerto cerrado retirada ({}): {}; si sigue, el brazo la dira al volver"),

    # the link, as mode_manager tells it
    # el enlace, tal como lo cuenta mode_manager
    _e("no news from the link", "sin noticias del enlace"),
    _e("no news from the link: motion authorisation withdrawn",
       "sin noticias del enlace: se deja de autorizar movimiento"),
    _e("link to the arm is down", "el enlace con el brazo esta caido"),
    _e("link to the arm lost", "enlace con el brazo perdido"),
    _e("no link report yet: system_watchdog is not publishing /link_ok. Start it, or set require_link_for_motion:=false",
       "todavia no hay parte del enlace: system_watchdog no publica /link_ok. Arrancalo, "
       "o pon require_link_for_motion:=false"),
    _e("no port open", "no hay puerto abierto"),
    _e("no port: choose one and press Open", "sin puerto: elige uno y pulsa Abrir"),
    _e("closing the port", "cerrando el puerto"),
    _e("connecting over {}: {}", "conectando por {}: {}"),
    _e("connecting over {}", "conectando por {}"),
    _e("link lost over {}; retrying", "enlace perdido por {}; reintentando"),
    _e("no answer over {}; close the port and try another",
       "sin respuesta por {}; cierra el puerto y prueba otro"),
    _e("no answer over {}: {}", "sin respuesta por {}: {}"),
    _e("{}; stop latched, rearm on reconnecting", "{}; paro enclavado, rearma al reconectar"),
    _e("no port: choose one and press Open; stop latched, rearm on reconnecting",
       "sin puerto: elige uno y pulsa Abrir; paro enclavado, rearma al reconectar"),
    _e("link lost over {}; retrying; stop latched, rearm on reconnecting",
       "enlace perdido por {}; reintentando; paro enclavado, rearma al reconectar"),
    _e("no answer over {}; close the port and try another; stop latched, rearm on reconnecting",
       "sin respuesta por {}; cierra el puerto y prueba otro; paro enclavado, rearma al reconectar"),

    # frames and work spaces
    # marcos y espacios de trabajo
    _e("motion in progress; cannot change the reference frame",
       "hay movimiento en curso; no se puede cambiar el marco de referencia"),
    _e("motion in progress; stop it first or use force",
       "hay movimiento en curso; paralo primero o usa force"),
    _e("reference frame -> {}", "marco de referencia -> {}"),
    _e("reference frame {}", "marco de referencia {}"),
    _e("unknown frame '{}'", "marco desconocido '{}'"),
    _e("the absolute space cannot be zeroed; choose a relative space before setting the zero",
       "el absoluto no se marca; elige un espacio relativo para poner el cero"),
    _e("could not read where the tip is: {}", "no se pudo leer donde esta la punta: {}"),
    _e("zero {} of space {} at {}, {}, {} mm, along base_link",
       "cero {} del espacio {} en {}, {}, {} mm, con los ejes de base_link"),
    _e("zero {} of space {} at {}, {}, {} mm, along the TCP",
       "cero {} del espacio {} en {}, {}, {} mm, con los ejes del TCP"),
    _e("marked with the flange at MPos {}, {}, {} mm and the tool {} (TCP {}, {}, {} mm)",
       "marcado con la brida en MPos {}, {}, {} mm y la herramienta {} (TCP {}, {}, {} mm)"),
    _e("marked with the flange at MPos {}, {}, {} mm, with no tool",
       "marcado con la brida en MPos {}, {}, {} mm, sin herramienta"),
    _e("zero of space {} given as {}, {}, {} mm in {}",
       "cero del espacio {} dado como {}, {}, {} mm en {}"),
    _e("zero set in space {}", "cero puesto en el espacio {}"),
    _e("there is no space {}; the relative ones are 1 to {}",
       "no hay espacio {}; los relativos son del 1 al {}"),
    _e("zero {} set in space {}", "cero {} puesto en el espacio {}"),
    _e("there is no space {}; there is the absolute one and 1 to {}",
       "no hay espacio {}; hay el absoluto y del 1 al {}"),
    _e("working in absolute", "trabajando en absoluto"),
    _e("working in space {}", "trabajando en el espacio {}"),
    _e("space {}, no zero set yet", "espacio {}, todavia sin cero puesto"),
    _e("the absolute space has no zero to clear", "el absoluto no tiene cero que quitar"),
    _e("there was no zero to clear", "no habia cero que quitar"),
    _e("work zero cleared", "cero de trabajo quitado"),

    # ----------------------------------------------------------------------
    # motion_controller
    # ----------------------------------------------------------------------
    _e("routine '{}' cannot run: {}", "la rutina '{}' no se puede ejecutar: {}"),
    # The planner's TCP against the fitted tool's
    _e("the planner has another tool: {}", "el planificador tiene otra herramienta: {}"),
    _e("the planner has the 3D model '{}' and the tool '{}'",
       "el planificador tiene el modelo 3D '{}' y la herramienta '{}'"),
    _e("move_group's parameters cannot be read yet",
       "todavia no se pueden leer los parametros de move_group"),
    _e("the planner has the fitted tool's TCP",
       "el planificador tiene el TCP de la herramienta montada"),
    _e("the planner's TCP is ({}) mm from the flange and the tool's ({}) mm",
       "el TCP del planificador esta a ({}) mm de la brida y el de la herramienta a ({}) mm"),
    _e("the planner's TCP is ({}) mm from the flange and the tool's ({}) mm, "
       "turned {} degrees apart",
       "el TCP del planificador esta a ({}) mm de la brida y el de la herramienta a "
       "({}) mm, girados {} grados entre si"),
    _e("move_group answers /compute_fk for {} with error {}",
       "move_group responde /compute_fk de {} con el error {}"),
    _e("no TF {} -> {}: is tool_manager up?", "no hay TF {} -> {}: esta tool_manager en marcha?"),
    _e("move_group is not answering /compute_fk", "move_group no responde /compute_fk"),
    _e("no /compute_fk: move_group is not up", "no hay /compute_fk: move_group no esta en marcha"),
    _e("motion_controller ready", "motion_controller listo"),
    _e("moving", "en movimiento"),
    _e("stopped", "parado"),
    _e("cancelled", "cancelado"),
    _e("goal", "meta"),
    _e("routine", "rutina"),
    _e("jog", "jog"),
    _e("absolute", "absoluto"),
    _e("relative {}", "relativo {}"),
    _e("no system state yet: is mode_manager running?",
       "todavia no hay estado del sistema: esta corriendo mode_manager?"),
    _e("estop latched", "paro enclavado"),
    _e("alarm active: {}", "alarma activa: {}"),
    _e("{} not allowed in the current mode", "{} no se permite en el modo actual"),
    _e("no /system_state: nobody is authorising", "sin /system_state: nadie esta autorizando"),
    _e("{}: no /system_state: nobody is authorising",
       "{}: sin /system_state: nadie esta autorizando"),
    _e("emergency stop: whatever was running is abandoned",
       "paro de emergencia: se abandona lo que estaba corriendo"),
    _e("authority withdrawn mid-routine", "autorizacion retirada a mitad de rutina"),
    _e("nothing is running", "no hay nada en marcha"),
    _e("could not cancel the motion: {}", "no se pudo cancelar el movimiento: {}"),
    _e("unknown command {}", "orden desconocida {}"),

    # goals
    # metas
    _e("goal reached", "meta alcanzada"),
    _e("goal refused: the arm is already busy", "meta rechazada: el brazo ya esta ocupado"),
    _e("goal refused: {}", "meta rechazada: {}"),
    _e("goal failed: {}", "la meta fallo: {}"),
    _e("paused; play replans from here", "en pausa; play replanifica desde aqui"),
    _e("expected {} joint values, got {}", "se esperaban {} valores de junta y llegaron {}"),
    _e("unknown coordinate system {}", "sistema de coordenadas desconocido {}"),
    _e("unknown target type {}", "tipo de destino desconocido {}"),
    _e("no reachable waypoint named '{}'", "no hay ningun punto alcanzable llamado '{}'"),
    _e("no TCP reading to fill in what was not asked for",
       "no hay lectura del TCP de la que copiar lo que no se pidio"),
    _e("the arc is frozen; use ptp or lin", "el arco esta congelado; usa ptp o lin"),
    _e("move_group not available", "move_group no responde"),
    _e("move_group rejected the goal", "move_group rechazo la meta"),
    _e("planning failed ({})", "la planificacion fallo ({})"),
    _e("execution failed ({})", "la ejecucion fallo ({})"),
    _e("arm_controller not available", "arm_controller no responde"),
    _e("arm_controller refused the trajectory", "arm_controller rechazo la trayectoria"),
    _e("arm_controller aborted the trajectory: {}", "arm_controller aborto la trayectoria: {}"),
    _e("arm_controller aborted the trajectory ({})", "arm_controller aborto la trayectoria ({})"),
    _e("jog step failed: {}", "el paso de jog fallo: {}"),
    _e("no IK somewhere along the path: {} is at zero and the wrist loses an axis there. "
       "Move it off zero and try again",
       "no hay cinematica en algun punto del camino: {} esta en cero y ahi la muneca "
       "pierde un eje. Sacala de cero y repite"),
    _e("no IK somewhere along the path; try another plane or another destination",
       "no hay cinematica en algun punto del camino; prueba otro plano u otro destino"),
    _e("the straight path does not fit; use a free path",
       "el camino recto no cabe; usa camino libre"),
    _e("the arc does not fit; lower the sweep or take the short way",
       "el arco no cabe; baja el barrido o ve por el lado corto"),
    _e("the arc does not fit; lower the sweep", "el arco no cabe; baja el barrido"),

    # reach
    # alcance
    _e("out of reach: ({}, {}, {}) in {} is {} mm beyond what the arm can stretch",
       "fuera de alcance: ({}, {}, {}) en {} se pasa {} mm de lo que el brazo estira"),
    _e("out of reach: ({}, {}, {}) in {} is {} mm beyond what the arm can stretch; "
       "with the other two where they are, {} reaches {} mm at most",
       "fuera de alcance: ({}, {}, {}) en {} se pasa {} mm de lo que el brazo estira; "
       "con las otras dos donde estan, {} llega como mucho a {} mm"),
    _e("with the other two where they are, {} reaches {} mm at most",
       "con las otras dos donde estan, {} llega como mucho a {} mm"),
    _e("to get there the orientation had to move, which was not asked for: {} degrees",
       "para llegar hubo que mover la orientacion, que no se pidio: {} grados"),
    _e("to get there {} had to move, which was not asked for: {} -> {} mm",
       "para llegar hubo que mover {}, que no se pidio: {} -> {} mm"),
    _e("not reachable with the constraints given",
       "no es alcanzable con las restricciones impuestas"),

    # routines
    # rutinas
    _e("routine refused: the arm is already busy", "rutina rechazada: el brazo ya esta ocupado"),
    _e("routine refused: {}", "rutina rechazada: {}"),
    _e("a routine is already loaded", "ya hay una rutina cargada"),
    _e("routine '{}' finished", "la rutina '{}' termino"),
    _e("routine '{}' has no steps", "la rutina '{}' no tiene pasos"),
    _e("routine '{}' has {} step(s), none at index {}",
       "la rutina '{}' tiene {} paso(s), ninguno en el indice {}"),
    _e("routine '{}' starts at step {}, '{}'",
       "la rutina '{}' empieza en el paso {}, '{}'"),
    _e("routine_manager is not running", "routine_manager no esta corriendo"),
    _e("routine_manager did not answer", "routine_manager no contesto"),
    _e("routine holds unusable steps: {}", "la rutina tiene pasos inservibles: {}"),
    _e("routine cannot be flown: {}", "la rutina no se puede recorrer: {}"),
    _e("step {}", "paso {}"),
    _e("'{}': wrong number of joint values", "'{}': numero de valores de junta equivocado"),
    _e("'{}': unknown coordinate system", "'{}': sistema de coordenadas desconocido"),
    _e("'{}': no IK solution", "'{}': sin solucion de cinematica inversa"),
    _e("no TF for the arm's current pose", "sin TF de la postura actual del brazo"),
    _e("/sequence_move_group is not available", "/sequence_move_group no responde"),
    _e("sequence rejected by move_group", "move_group rechazo la secuencia"),
    _e("segment failed ({})", "el tramo fallo ({})"),
    _e("routine '{}' failed: {}", "la rutina '{}' fallo: {}"),
    # Routine logic (barc_routine_logic, motion_controller's logic.py).
    _e("routine '{}', step '{}': {}", "rutina '{}', paso '{}': {}"),
    _e("routine '{}' ends at '{}'", "la rutina '{}' termina en '{}'"),
    _e("routine '{}' reads {} signal(s) and writes {}",
       "la rutina '{}' lee {} senal(es) y escribe {}"),
    _e("routine cannot run: {}", "la rutina no se puede ejecutar: {}"),
    _e("waiting for '{}': {} unknown (no message yet, or stale)",
       "esperando '{}': {} desconocida(s) (sin mensajes aun, o viejos)"),
    _e("'{}' did not come in {} s: on_timeout", "'{}' no llego en {} s: on_timeout"),
    _e("waited {} s for '{}'", "espero {} s por '{}'"),
    _e("routine failed", "la rutina fallo"),
    _e("'{}': {} pass(es), its max_passes: the loop ends and the routine goes on",
       "'{}': {} vuelta(s), su max_passes: el bucle termina y la rutina sigue"),
    _e("cannot be planned: {}", "no se puede planificar: {}"),
    _e("calls nest too deep", "las llamadas se anidan demasiado"),
    _e("watch '{}': the routine stops", "watch '{}': la rutina se detiene"),
    _e("watch '{}': the routine pauses until '{}'", "watch '{}': la rutina pausa hasta '{}'"),
    _e("watch '{}': the routine pauses", "watch '{}': la rutina pausa"),
    _e("watch '{}': its steps", "watch '{}': sus pasos"),
    _e("watch: '{}', the routine resumes", "watch: '{}', la rutina sigue"),
    _e("the routine pauses itself: Play resumes", "la rutina se pausa sola: Play la reanuda"),
    _e("'{}': stop_when '{}' fired", "'{}': stop_when '{}' se cumplio"),
    _e("'{}': stop_when '{}' did not fire, the point was reached",
       "'{}': stop_when '{}' no se cumplio, se llego al punto"),
    _e("where the arm was cannot be read (no joint states)",
       "no se puede leer donde estaba el brazo (sin joint states)"),
    _e("no answer from /compute_fk for the capture", "/compute_fk no contesta para la captura"),
    _e("the board has been quiet for {} s: its topics stop",
       "la placa lleva {} s callada: sus topicos se detienen"),
    _e("board '{}' ready, {} pin(s)", "placa '{}' lista, {} pin(es)"),
    _e("the board says: {}", "la placa dice: {}"),
    _e("port {} open", "puerto {} abierto"),
    _e("port {} cannot be opened: {}", "el puerto {} no se puede abrir: {}"),
    _e("the board's port failed: {}", "fallo el puerto de la placa: {}"),
    _e("routine '{}': step {} is inside subroutine '{}'; start it at a step of the points",
       "rutina '{}': el paso {} esta dentro de la subrutina '{}'; iniciala en un paso de "
       "los puntos"),
    _e("'return' outside a subroutine", "'return' fuera de una subrutina"),
    _e("'{}' ended without 'return <value>', and its result goes into '{}'",
       "'{}' termino sin 'return <valor>', y su resultado va a '{}'"),
    _e("'{}' came out {} s: it is above 0", "'{}' dio {} s: va sobre 0"),
    _e("'{}' came out {} s: it is from 0 up", "'{}' dio {} s: va desde 0"),
    _e("'{}' came out {}: it goes above 0 up to 1", "'{}' dio {}: va sobre 0 hasta 1"),
    _e("'{}' came out {}: it goes from 0 up", "'{}' dio {}: va desde 0"),
    _e("its pose has no position or orientation", "su pose no tiene posicion u orientacion"),
    _e("read why in the detail, fix the routine or what it waits for, and clear the alarm",
       "leer el motivo en el detalle, corregir la rutina o lo que espera, y borrar la alarma"),
    _e("mode_manager is not answering: the routine's failure raised no alarm",
       "mode_manager no responde: la falla de la rutina no levanto alarma"),
    _e("'{}' has logic steps: edit it in its file (the screen does not edit logic)",
       "'{}' tiene pasos de logica: editala en su archivo (la pantalla no edita logica)"),
    _e("'{}' loaded with {} problem(s) that keep it from running",
       "'{}' cargada con {} problema(s) que impiden ejecutarla"),
    _e("signal '{}' writes into {}, which {} also publish(es)",
       "la senal '{}' escribe en {}, donde tambien publica(n) {}"),
    _e("move_group planned no trajectory", "move_group no planifico ninguna trayectoria"),
    _e("could not resume the move to '{}': no answer from /compute_fk",
       "no se pudo reanudar el movimiento hacia '{}': /compute_fk no contesta"),
    _e("could not resume the arc to '{}': {}", "no se pudo reanudar el arco hacia '{}': {}"),
    _e("the three points of the arc are in line", "los tres puntos del arco estan en linea"),
    _e("the arm is already at the end of the arc", "el brazo ya esta al final del arco"),
    _e("could not tell where the run paused",
       "no se pudo saber en que punto de la rutina se paro"),
    _e("tool: {}", "herramienta: {}"),
    _e("waiting {} s on '{}'", "esperando {} s en '{}'"),
    _e("tool_manager is not running", "tool_manager no esta corriendo"),
    _e("tool_manager did not answer", "tool_manager no contesto"),

    # stopping
    # parar
    _e("{} did not answer the stop", "{} no contesto a la parada"),
    _e("{} did not answer the stop in {} s: given up as failed",
       "{} no contesto a la parada en {} s: se da por fallado"),
    _e("{} in {} s: given up as failed", "{} en {} s: se da por fallado"),
    _e("{} disappeared", "{} desaparecio"),
    _e("{} disappeared with the answer pending ({} s missing from the graph): given up as failed",
       "{} desaparecio con la respuesta pendiente ({} s sin el en el grafo): se da por fallado"),
    _e("{} with the answer pending ({} s missing from the graph): given up as failed",
       "{} con la respuesta pendiente ({} s sin el en el grafo): se da por fallado"),

    # jog: working out the step
    # jog: calcular el paso
    _e("could not work out the jog ({})", "no se pudo calcular el jog ({})"),
    _e("no joint readings, or the delta does not match the joints",
       "sin lecturas de junta, o el delta no cuadra con las juntas"),
    _e("curvilinear coordinates are frozen", "las coordenadas curvilineas estan congeladas"),
    _e("could not work out the jog (curvilinear coordinates are frozen)",
       "no se pudo calcular el jog (las coordenadas curvilineas estan congeladas)"),
    _e("/compute_ik is not available", "/compute_ik no responde"),
    _e("/compute_ik did not answer in time", "/compute_ik no contesto a tiempo"),
    _e("the IK found no solution ({}) for ({}, {}, {}) q=({},{},{},{}) frame={}",
       "la IK no encontro solucion ({}) para ({}, {}, {}) q=({},{},{},{}) marco={}"),
    _e("the IK returned joints that are not the arm's",
       "la IK devolvio juntas que no son las del brazo"),
    _e("jog refused: near a singularity the wrist would turn {} degrees ({}; the limit is {}). "
       "{} is at zero: move it off zero with a joint jog and try again",
       "jog rechazado: cerca de una singularidad, la muneca giraria {} grados ({}; el tope "
       "es {}). {} esta en cero: sacala con un jog articular y repite"),
    _e("jog refused: the IK moves {} {} degrees and this step allows {}. That is not an "
       "increment: it is another posture of the arm, or a singularity nearby",
       "jog rechazado: la IK mueve {} {} grados y este paso admite {}. No es un incremento: "
       "es otra postura del brazo o la cercania de una singularidad"),
    _e("jog with free yaw: the wrist is straight; the tool turns {} degrees with the base",
       "jog con orientacion libre en yaw: la muneca esta recta; la herramienta gira {} "
       "grados con la base"),
    _e("no TF for the wrist ({})", "sin TF de la muneca ({})"),
    _e("jog refused: with the wrist straight, a yaw turn takes a quarter turn of J{} and "
       "J{}; bend the wrist with a jog of J{} and try again",
       "jog rechazado: con la muneca recta, girar en yaw exige un cuarto de vuelta de J{} "
       "y J{}; saca la muneca de recta con un jog de J{} y repite"),
    _e("the turn lies on the axis of {}, at the end of its travel that way",
       "el giro cae sobre el eje de {}, al final de su recorrido por ese lado"),
    _e("jog refused: the wrist is nearly straight ({} at {} degrees) and a step of {} "
       "would turn {} {} degrees, where this step allows {}; try a shorter step, or "
       "move {} further from zero with a joint jog first",
       "jog rechazado: la muneca esta casi recta ({} a {} grados) y un paso de {} "
       "giraria {} {} grados, cuando este paso admite {}; prueba un paso mas corto, o "
       "saca mas {} de cero con un jog articular antes"),
    _e("jog refused: the wrist is straight ({} at zero) and the IK finds no way to this "
       "step from there; bend the wrist with a jog of {}, or go HOME, and try again",
       "jog rechazado: la muneca esta recta ({} en cero) y la IK no encuentra como dar "
       "este paso desde ahi; saca la muneca de recta con un jog de {}, o ve a HOME, y "
       "repite"),
    _e("jog refused: the arm is already busy", "jog rechazado: el brazo ya esta ocupado"),
    _e("jog refused: {}", "jog rechazado: {}"),
    _e("could not send the jog: the trajectory controller is not answering",
       "no se pudo mandar el jog: el controlador de trayectorias no responde"),

    # ----------------------------------------------------------------------
    # input_router
    # ----------------------------------------------------------------------
    _e("a teaching session holds points taught with this tool: finish it or "
       "discard it before changing the tool",
       "una sesion de ensenanza tiene puntos ensenados con esta herramienta: "
       "terminala o descartala antes de cambiar la herramienta"),
    _e("an unfinished teaching draft was left with this tool: resume and finish it, "
       "or discard it, before changing the tool",
       "quedo un borrador de ensenanza sin terminar con esta herramienta: retomalo y "
       "terminalo, o descartalo, antes de cambiar la herramienta"),
    _e("the tool is being changed: wait until the planner has the new one",
       "se esta cambiando la herramienta: espera a que el planificador tenga la nueva"),
    _e("input_router ready; listening for jog on {}", "input_router listo; escucha jog en {}"),
    _e("requested", "solicitado"),
    _e("unknown action '{}'", "accion desconocida '{}'"),
    _e("{} is not answering", "{} no responde"),
    _e("{}: no answer", "{}: sin respuesta"),
    _e("{}: refused", "{}: rechazado"),
    _e("the physical stop is still pressed: release the button on the arm",
       "el paro fisico sigue activo: libera el boton en el brazo"),
    _e("another peripheral holds the arm right now", "otro periferico tiene el brazo ahora mismo"),
    _e("no system state yet", "todavia sin estado del sistema"),
    _e("moving is not allowed right now", "no se permite mover ahora mismo"),

    # motion refused at the door, by mode, port or link
    # movimiento rechazado en la puerta, por modo, puerto o enlace
    _e("the stop is latched: rearm first", "el paro esta enclavado: rearma primero"),
    _e("the arm has just arrived: wait until it is IDLE again",
       "el brazo acaba de llegar: espera a que vuelva a IDLE"),
    _e("the last goal could not be reached: wait until it is IDLE again",
       "la ultima meta no se pudo alcanzar: espera a que vuelva a IDLE"),
    _e("the arm is busy jogging", "el brazo esta ocupado con un jog"),
    _e("the arm is busy with a goal", "el brazo esta ocupado con una meta"),
    _e("the arm is busy with a routine", "el brazo esta ocupado con una rutina"),
    _e("no port is open: choose one and open it first",
       "no hay puerto abierto: elige uno y abrelo primero"),
    _e("the arm is not connected", "el brazo no esta conectado"),
    _e("the arm is not connected yet: wait for CONNECTED",
       "el brazo todavia no esta conectado: espera a CONNECTED"),
    _e("the link to the arm is lost: wait for it to come back, or close the port",
       "se perdio el enlace con el brazo: espera a que vuelva, o cierra el puerto"),
    _e("the connection gave up: close the port and open it again",
       "la conexion se rindio: cierra el puerto y vuelve a abrirlo"),
    _e("routines do not run in TEACH: leave TEACH first",
       "las rutinas no corren en TEACH: sal de TEACH primero"),

    # jog: reading the argument
    # jog: leer el argumento
    _e("'{}' are not axes; use x, y, z or nothing", "'{}' no son ejes; usa x, y, z o nada"),
    _e("'{}' is not a work space; use 1..3", "'{}' no es un espacio de trabajo; usa 1..3"),
    _e("'{}' is not a work space; use tcp, 1..3, mpos or bpos",
       "'{}' no es un espacio; usa tcp, 1..3, mpos o bpos"),
    _e("only WPos1 to WPos3 take a zero; the TCP origin, MPos and BPos are fixed",
       "solo WPos1 a WPos3 llevan cero; el Origen TCP, MPos y BPos son fijos"),
    _e("set_zero refused: {}", "PONER CERO rechazado: {}"),
    _e("{} is fixed and takes no zero: switched to WPos1 and set its zero there",
       "{} es fijo y no lleva cero: se cambio a WPos1 y se puso alli el cero"),
    _e("{} is fixed and takes no zero: switched to WPos1 and replaced its zero",
       "{} es fijo y no lleva cero: se cambio a WPos1 y se reemplazo su cero"),
    _e("the TCP origin is fixed and takes no zero: switched to WPos1 and set its zero "
       "there",
       "el Origen TCP es fijo y no lleva cero: se cambio a WPos1 y se puso alli el cero"),
    _e("the TCP origin is fixed and takes no zero: switched to WPos1 and replaced its "
       "zero",
       "el Origen TCP es fijo y no lleva cero: se cambio a WPos1 y se reemplazo su cero"),
    _e("clear_zero refused: {}", "quitar cero rechazado: {}"),
    _e("space {}, following the TCP origin until a zero is set",
       "espacio {}, sigue al Origen TCP hasta que se le ponga un cero"),
    _e("work zero cleared; the space follows the TCP origin again",
       "cero de trabajo quitado; el espacio vuelve a seguir al Origen TCP"),
    _e("there is no work space {}", "no existe el espacio de trabajo {}"),
    _e("there is no space {}; there are the TCP origin, 1 to {}, MPos and BPos",
       "no hay espacio {}; estan el Origen TCP, del 1 al {}, MPos y BPos"),
    _e("working in the TCP origin", "trabajando en el Origen TCP"),
    _e("working in MPos: goals place the flange",
       "trabajando en MPos: las metas colocan la brida"),
    _e("working in BPos", "trabajando en BPos"),
    _e("this space is fixed and has no zero to clear",
       "este espacio es fijo y no tiene cero que quitar"),
    _e("the TCP origin cannot be zeroed; use 1..3",
       "al Origen TCP no se le pone cero; usa 1..3"),
    _e("the TCP origin cannot be zeroed: it is the TCP at HOME; choose WPos1 to WPos3 "
       "before setting the zero",
       "al Origen TCP no se le pone cero: es el TCP en HOME; elige de WPos1 a WPos3 "
       "antes de poner el cero"),
    _e("{} takes three numbers", "{} lleva tres numeros"),
    _e("'{}' are not numbers", "'{}' no son numeros"),
    _e("'{}' is not understood; use x y z, rot, space:N or at:x,y,z;rpy:r,p,y",
       "'{}' no se entiende; usa x y z, rot, space:N o at:x,y,z;rpy:r,p,y"),
    _e("rpy: goes with at:; without it the axes come from rot",
       "rpy: va con at:; sin at: los ejes salen de rot"),
    _e("at: gives the whole zero; it takes no axes and no rot",
       "at: da el cero entero; no lleva ejes ni rot"),
    _e("work space {} has no zero set", "el espacio {} no tiene cero puesto"),
    _e("routine '{}' set its zero(s): {}", "la rutina '{}' puso su(s) cero(s): {}"),
    _e("routine '{}': zero {} not set: {}", "rutina '{}': el cero {} no se puso: {}"),
    _e("routine '{}': its zeros did not reach TF in time",
       "rutina '{}': sus ceros no llegaron a TF a tiempo"),
    _e("mode_manager/set_zero is not answering", "mode_manager/set_zero no responde"),
    _e("'{}' cannot be combined; only x, y, z", "'{}' no se puede combinar; solo x, y, z"),
    _e("'{}' appears twice", "'{}' esta dos veces"),
    _e("use +/- followed by x y z (mm), rx ry rz (degrees) or j1..j6 (degrees of one joint)",
       "usa +/- seguido de x y z (mm), rx ry rz (grados) o j1..j6 (grados de una junta)"),
    _e("'{}' is not a distance", "'{}' no es una distancia"),
    _e("{} mm step: a jog does not plan, so the TCP will not travel in a straight line",
       "paso de {} mm: el jog no planifica, asi que el TCP no ira en linea recta"),
    _e("{} is at its limit: it reaches from {} to {} degrees and is at {}",
       "{} esta en su tope: llega de {} a {} grados y esta en {}"),
    _e("{} {} degrees", "{} {} grados"),
    _e("{} degrees", "{} grados"),
    _e("a number is needed (mm, or deg:<degrees>)", "hace falta un numero (mm, o deg:<grados>)"),
    _e("the step must be positive", "el paso tiene que ser positivo"),

    # joints
    # juntas
    _e("use j1..j6 and the angle, e.g. j3:45", "usa j1..j6 y el angulo, p.ej. j3:45"),
    _e("'{}' is not a joint; use j1..j6", "'{}' no es una junta; usa j1..j6"),
    _e("'{}' is not an angle", "'{}' no es un angulo"),
    _e("joint positions not known yet", "todavia no se sabe donde estan las juntas"),
    _e("there is no joint {}; there are {}", "no hay junta {}; hay {}"),
    _e("{} reaches from {} to {} degrees; {} is outside",
       "{} llega de {} a {} grados; {} se sale"),
    _e("{} to {} degrees", "{} a {} grados"),
    _e("move_to_position is not answering", "move_to_position no responde"),

    # home, points and moves
    # home, puntos y movimientos
    _e("going to the rest pose", "yendo a la postura de reposo"),
    _e("rest pose", "postura de reposo"),
    _e("work space {} has no zero set; set it with set_zero or switch to abs",
       "el espacio {} no tiene cero puesto; ponlo con set_zero o cambia a abs"),
    _e("going to the zero of work space {}", "yendo al cero del espacio {}"),
    _e("zero of work space {}", "cero del espacio {}"),
    _e("the point is missing, as routine/point", "hace falta el punto, en la forma rutina/punto"),
    _e("'{}' does not say which routine; use routine/point, because two routines can have a "
       "point with that name",
       "'{}' no dice de que rutina; usa rutina/punto, porque dos rutinas pueden tener un punto "
       "con ese nombre"),
    _e("going to point '{}'", "yendo al punto '{}'"),
    _e("point '{}'", "punto '{}'"),
    _e("the point is missing, e.g. move cart:100,200,300 (in mm)",
       "hace falta el punto, p.ej. move cart:100,200,300 (en mm)"),
    _e("'{}' is not a coordinate system; only cart is supported",
       "'{}' no es un sistema; solo se admite cart"),
    _e("three fields are needed, not {}", "hacen falta tres huecos, no {}"),
    _e("'{}' is not a number", "'{}' no es un numero"),
    _e("rpy takes three fields, in degrees", "rpy pide tres huecos, en grados"),
    _e("unknown option '{}'; use rpy:, lin or ptp", "opcion desconocida '{}'; usa rpy:, lin o ptp"),
    _e("no coordinate was given", "no has pedido ninguna coordenada"),
    _e("the selected work space has no zero set; set it with set_zero or switch to abs",
       "el espacio de trabajo elegido no tiene cero puesto; ponlo con set_zero o cambia a abs"),
    _e("going to {} {} in a straight line", "yendo a {} {} en linea recta"),
    _e("going to {} {} by the free path", "yendo a {} {} por el camino libre"),

    # routines, tools, frames and ports
    # rutinas, herramientas, marcos y puertos
    _e("'{}' is not a work space; use abs or 1..3", "'{}' no es un espacio; usa abs o 1..3"),
    _e("the frame name is missing", "hace falta el nombre del marco"),
    _e("points are only saved in TEACH", "solo se guardan puntos en TEACH"),
    _e("point {} saved in '{}'", "punto {} guardado en '{}'"),
    _e("the routine name is missing", "hace falta el nombre de la rutina"),
    _e("execute_routine is not answering", "execute_routine no responde"),
    _e("'{}' is not a speed", "'{}' no es una velocidad"),
    _e("'{}' is not an acceleration", "'{}' no es una aceleracion"),
    _e("routine '{}' started, cycling", "rutina '{}' lanzada en ciclo"),
    _e("routine '{}' started", "rutina '{}' lanzada"),
    _e("routine '{}'", "rutina '{}'"),
    _e("use operation:routine[:point[:extra]], with operation one of {}",
       "usa operacion:rutina[:punto[:extra]], con operacion en {}"),
    _e("move needs the target index", "mover necesita el indice destino"),
    _e("the library path is missing", "hace falta la rutina de la biblioteca"),
    _e("the tool action is missing", "hace falta la accion de la herramienta"),
    _e("'{}' has nothing to actuate", "'{}' no tiene nada que accionar"),
    _e("'{}' has no action of its own: say which ({})",
       "'{}' no tiene una accion propia: indica cual ({})"),
    _e("'{}' needs the interface, and it is not open",
       "'{}' necesita la interfaz, y no esta abierta"),
    _e("Tool", "Herramienta"),
    _e("Go to the point", "Ir al punto"),
    _e("Previous point", "Punto anterior"),
    _e("Next point", "Punto siguiente"),
    _e("Set zero", "Poner cero"),
    _e("Previous step", "Paso anterior"),
    _e("Next step", "Paso siguiente"),
    # the teaching session
    _e("teaching refused: {}", "ensenanza rechazada: {}"),
    _e("teaching failed: {}", "la ensenanza fallo: {}"),
    _e("teaching started on a new routine", "ensenanza iniciada sobre una rutina nueva"),
    _e("teaching started on a copy of '{}'", "ensenanza iniciada sobre una copia de '{}'"),
    _e("teaching resumed: the draft has {} step(s)",
       "ensenanza retomada: el borrador tiene {} paso(s)"),
    _e("the teaching session is open", "la sesion de ensenanza esta abierta"),
    _e("a teaching session is already open", "ya hay una sesion de ensenanza abierta"),
    _e("an unfinished draft was left: resume it or discard it",
       "quedo un borrador sin terminar: retomalo o descartalo"),
    _e("there is no draft to resume", "no hay borrador que retomar"),
    _e("there is no draft to discard", "no hay borrador que descartar"),
    _e("the draft was discarded", "el borrador fue descartado"),
    _e("no teaching session is open", "no hay una sesion de ensenanza abierta"),
    _e("the draft is empty", "el borrador esta vacio"),
    _e("the draft is empty: there is no routine to save; discard it",
       "el borrador esta vacio: no hay rutina que guardar; descartalo"),
    _e("the cursor is not on a point: nothing to re-teach",
       "el cursor no esta sobre un punto: no hay que re-ensenar"),
    _e("the cursor is on a tool step: there is nowhere to go",
       "el cursor esta sobre un paso de herramienta: no hay a donde ir"),
    _e("point '{}' re-taught", "punto '{}' re-ensenado"),
    _e("point '{}' saved as step {} of {}", "punto '{}' guardado como paso {} de {}"),
    _e("'{}' is already in the draft", "'{}' ya esta en el borrador"),
    _e("tool action '{}' saved as step {} of {}",
       "accion de herramienta '{}' guardada como paso {} de {}"),
    _e("cursor on step {} of {}: {}", "cursor en el paso {} de {}: {}"),
    _e("'{}' (tool)", "'{}' (herramienta)"),
    _e("step {} deleted", "paso {} borrado"),
    _e("step {} moved to place {}", "paso {} movido al lugar {}"),
    _e("the step is already at that end", "el paso ya esta en ese extremo"),
    _e("'{}' already exists in {}", "'{}' ya existe en {}"),
    _e("routine '{}' saved in {}: {} step(s)", "rutina '{}' guardada en {}: {} paso(s)"),
    _e("the system is not in TEACH: start or resume the teaching session",
       "el sistema no esta en TEACH: inicia o retoma la sesion de ensenanza"),
    _e("no tool action given", "falta la accion de la herramienta"),
    _e("that is not a range of steps of the draft", "eso no es un rango de pasos del borrador"),
    _e("a tool step is in the range: the arm stops for it, so the points on either side "
       "cannot be one movement",
       "hay un paso de herramienta en el rango: el brazo se detiene para el, asi que los "
       "puntos de cada lado no pueden ser un solo movimiento"),
    _e("steps {} to {} split: each point is reached exactly",
       "pasos {} a {} separados: se llega exacto a cada punto"),
    _e("joining takes three points or more: the first and the last are reached exactly, "
       "and it is the ones in between that are passed without stopping",
       "unir requiere tres puntos o mas: al primero y al ultimo se llega exacto, y son "
       "los de en medio los que se pasan sin detenerse"),
    _e("'{}' waits: a point the arm stands on cannot be passed without stopping. Take its "
       "dwell off, or leave it at an end of the range",
       "'{}' tiene espera: un punto donde el brazo se queda no se puede pasar sin "
       "detenerse. Quitale la espera, o dejalo en un extremo del rango"),
    _e("steps {} to {} joined into one movement, passing within {} mm of the points in between",
       "pasos {} a {} unidos en un solo movimiento, pasando a {} mm de los puntos de en medio"),
    _e("'{}' is passed without stopping, in the middle of points joined into one movement: "
       "it cannot wait. Split them first",
       "'{}' se pasa sin detenerse, en medio de puntos unidos en un solo movimiento: no "
       "puede esperar. Separalos primero"),
    _e("use first:last:percent, the steps counted from 1",
       "usa primero:ultimo:porcentaje, con los pasos contados desde 1"),
    _e("steps {} to {} joined into one movement, rounding each corner in between by {} % "
       "of the way to its nearer point",
       "pasos {} a {} unidos en un solo movimiento, redondeando cada esquina de en medio "
       "un {} % de la distancia a su punto mas cercano"),
    _e("{} % is more than a blend can take: {} % of the way to the nearer point is the "
       "safe maximum, and that is what is set",
       "{} % es mas de lo que admite un blend: el maximo seguro es el {} % de la distancia "
       "al punto mas cercano, y eso es lo que queda"),
    _e("blend at '{}' cut from {} to {} %: that is the safe maximum",
       "blend en '{}' recortado de {} a {} %: ese es el maximo seguro"),
    _e("blend at '{}' cut from {} to {} mm: its nearer neighbour leaves no room for more",
       "blend en '{}' recortado de {} a {} mm: su vecino mas cercano no deja lugar para mas"),
    _e("point '{}' updated: {}", "punto '{}' actualizado: {}"),
    _e("the cursor is on a tool step: there is nothing to set",
       "el cursor esta sobre un paso de herramienta: no hay nada que ajustar"),
    _e("the cursor is not on a point", "el cursor no esta sobre un punto"),
    _e("CIRC is not offered while teaching: there is no way to teach its arc yet",
       "CIRC no se ofrece al ensenar: aun no hay como ensenar su arco"),
    _e("that was the last step", "ese era el ultimo paso"),
    _e("that was the first step", "ese era el primer paso"),
    _e("'{}' is not key=value", "'{}' no es clave=valor"),
    _e("'{}' is not a motion; use PTP or LIN", "'{}' no es un movimiento; usa PTP o LIN"),
    _e("'{}' is not a number, for {}", "'{}' no es un numero, para {}"),
    _e("use up or down", "usa up o down"),
    _e("use the number of the step, from 1", "usa el numero del paso, desde 1"),
    _e("Previous work space", "Espacio anterior"),
    _e("Next work space", "Espacio siguiente"),
    _e("the port is missing: {}", "hace falta el puerto: {}"),
    _e("unknown port: {}", "puerto desconocido: {}"),

    # ----------------------------------------------------------------------
    # gamepad_driver
    # ----------------------------------------------------------------------
    _e("gamepad_driver ready; {} profile(s); arm the pad with {}",
       "gamepad_driver listo; {} perfil(es); arma el mando con {}"),
    _e("input_router is not answering", "input_router no responde"),
    _e("pad '{}', {} layout", "mando '{}', tabla {}"),
    _e("unknown pad '{}' ({}); read with the {} layout",
       "mando desconocido '{}' ({}); se lee con la tabla {}"),
    _e("no pad found in {}; read with the {} layout",
       "no se encontro un mando en {}; se lee con la tabla {}"),
    _e("unknown pad_layout '{}'; using {} (known: {})",
       "pad_layout desconocido '{}'; se usa {} (conocidas: {})"),
    _e("'{}' moves the arm: arm the pad first ({})",
       "'{}' mueve el brazo: arma primero el mando ({})"),
    _e("the pad went quiet: jog stopped and pad disarmed",
       "el mando dejo de responder: jog detenido y mando desarmado"),
    _e("starter profiles written to {}", "perfiles de partida escritos en {}"),
    _e("profiles unreadable ({}); using the built-in ones",
       "perfiles ilegibles ({}); se usan los de serie"),
    _e("could not write the profiles: {}", "no se pudieron escribir los perfiles: {}"),
    _e("jog {}", "jog {}"),
    _e("jog cartesian", "jog cartesiano"),
    _e("jog joint", "jog articular"),
    _e("jog cylindrical", "jog cilindrico"),
    _e("jog spherical", "jog esferico"),
    _e("speed x{}", "velocidad x{}"),
    _e("pad settings restored: speed x{}, jog {}",
       "ajustes del mando recuperados: velocidad x{}, jog {}"),
    _e("pad settings not restored ({}); starting at x1, cartesian",
       "ajustes del mando no recuperados ({}); se parte en x1, cartesiano"),
    _e("cartesian", "cartesiano"),
    _e("joint", "articular"),
    _e("speed x{} ({} mm, {} degrees per step)",
       "velocidad x{} ({} mm, {} grados por paso)"),
    _e("{} at once ask for +{} and -{}: that axis is left out",
       "{} a la vez piden +{} y -{}: ese eje queda fuera"),
    _e("L1 and R1", "L1 y R1"),
    _e("L2 and R2", "L2 y R2"),
    _e("a turn and a translation at once: only the turn is made",
       "un giro y una traslacion a la vez: solo se hace el giro"),
    _e("pad armed; it disarms itself after {} s unused",
       "mando armado; se desarma solo tras {} s sin uso"),
    _e("pad disarmed", "mando desarmado"),
    _e("pad disarmed through inactivity", "mando desarmado por inactividad"),
    _e("Enter teach", "Entrar a ensenar"),
    _e("Play routine", "Reproducir rutina"),
    _e("Jog space", "Espacio de jog"),
    _e("Reference frame", "Marco de referencia"),
    _e("Step -", "Paso -"),
    _e("Step +", "Paso +"),
    _e("Emergency STOP", "PARO de emergencia"),
    _e("Save point", "Guardar punto"),
    _e("Leave teach", "Salir de ensenar"),
    _e("Pause", "Pausar"),
    _e("Resume", "Continuar"),
    _e("Stop and release", "Detener y liberar"),
    _e("Rearm", "Rearmar"),
    _e("Clear alarm", "Borrar alarma"),
    _e("Z up / down", "Z arriba / abajo"),
    _e("arm / disarm the pad", "armar / desarmar el mando"),

    # ----------------------------------------------------------------------
    # link_manager
    # ----------------------------------------------------------------------
    # Giving the planner the fitted tool
    _e("the planner has another tool ({}); relaunching move_group with the fitted one",
       "el planificador tiene otra herramienta ({}); relanzando move_group con la montada"),
    _e("move_group relaunched with the fitted tool",
       "move_group relanzado con la herramienta montada"),
    _e("move_group did not come back with the fitted tool",
       "move_group no volvio con la herramienta montada"),
    _e("relaunching move_group with the fitted tool",
       "relanzando move_group con la herramienta montada"),
    _e("waiting for the watchdog (/link_ok)", "esperando al vigilante (/link_ok)"),
    _e("waiting for /joint_states", "esperando /joint_states"),
    _e("waiting for /clock", "esperando /clock"),
    _e("the watchdog (system_watchdog) is not publishing /link_ok; it writes to the "
       "launcher's terminal",
       "el vigilante (system_watchdog) no publica /link_ok; escribe en la terminal del "
       "lanzador"),
    _e("waiting for motion_controller", "esperando a motion_controller"),
    _e("motion_controller did not appear in {} s; its output is in {}",
       "motion_controller no aparecio en {} s; su salida, en {}"),
    _e("wait: adopting the stack", "espera: adoptando la pila"),
    _e("adopting the {} stack found up", "adoptando la pila de {} en pie"),
    _e("{} stack up at start: adopting it", "pila de {} en pie al arrancar: se adopta"),
    _e("adopted stack: the clock nodes do not run on its clock; restarting them",
       "pila adoptada: los nodos de reloj no corren con su reloj; se reinician"),
    _e("adopted stack: the clock nodes already run on its clock; not restarting them",
       "pila adoptada: los nodos de reloj corren ya con su reloj; no se reinician"),
    _e("system_watchdog/expect_restart is not answering; carrying on",
       "system_watchdog/expect_restart no responde; se sigue"),

    # the clock restart
    # el reinicio del reloj
    _e("setting the clock of the motion nodes", "ajustando el reloj de los nodos de movimiento"),
    _e("could not set the clock of the motion nodes",
       "no se pudo ajustar el reloj de los nodos de movimiento"),
    _e("could not set the clock of the motion nodes: {}",
       "no se pudo ajustar el reloj de los nodos de movimiento: {}"),
    _e("could not set the clock of the motion nodes: nobody publishes /clock ({} tries)",
       "no se pudo ajustar el reloj de los nodos de movimiento: nadie publica /clock "
       "({} intentos)"),
    _e("could not set the clock of the motion nodes: motion_controller or tool_manager did "
       "not start: {}",
       "no se pudo ajustar el reloj de los nodos de movimiento: motion_controller o "
       "tool_manager no arrancaron: {}"),
    _e("could not set the clock of the motion nodes: no heartbeat from {} after the restart",
       "no se pudo ajustar el reloj de los nodos de movimiento: sin latido de {} tras el "
       "reinicio"),
    _e("could not set the clock of the motion nodes: the stack came back and the clock "
       "did not move",
       "no se pudo ajustar el reloj de los nodos de movimiento: la pila volvio y el reloj "
       "no se movio"),
    _e("nobody publishes /clock", "nadie publica /clock"),
    _e("{} ({} tries)", "{} ({} intentos)"),
    _e("motion_controller or tool_manager did not start: {}",
       "motion_controller o tool_manager no arrancaron: {}"),
    _e("no heartbeat from {} after the restart", "sin latido de {} tras el reinicio"),
    _e("the stack came back and the clock did not move", "la pila volvio y el reloj no se movio"),
    _e("clock: {}, try {} of {}", "reloj: {}, intento {} de {}"),
    _e("clock: nobody publishes /clock, try {} of {}",
       "reloj: nadie publica /clock, intento {} de {}"),
    _e("clock: {}, try {} of {}; asking again", "reloj: {}, intento {} de {}; lo pido otra vez"),
    _e("clock: nobody publishes /clock, try {} of {}; asking again",
       "reloj: nadie publica /clock, intento {} de {}; lo pido otra vez"),
    _e("the motion nodes did not come back on the wall clock: {}",
       "los nodos de movimiento no volvieron en reloj de pared: {}"),

    # the port services
    # los servicios del puerto
    _e("{} refused: {}", "{} rechazado: {}"),
    _e("connect refused: {}", "connect rechazado: {}"),
    _e("disconnect refused: {}", "disconnect rechazado: {}"),
    _e("rescan refused: {}", "rescan rechazado: {}"),
    _e("wait: the port is closing", "espera: se esta cerrando el puerto"),
    _e("close the port first", "cierra el puerto primero"),
    _e("no port is open", "no hay puerto abierto"),
    _e("the port is already closing", "ya se esta cerrando el puerto"),
    _e("stop first", "para primero"),
    _e("opening the {} port ({})", "abriendo el puerto {} ({})"),
    _e("closing the {} port", "cerrando el puerto {}"),
    _e("port closed", "puerto cerrado"),
    _e("{} list updated", "lista de {} actualizada"),
    _e("{} list unchanged", "lista de {} sin cambios"),

    # the link
    # el enlace
    _e("link recovered", "enlace recuperado"),
    _e("connected over {}", "conectado por {}"),
    _e("link lost over {}", "enlace perdido por {}"),
    _e("link lost over {}, waiting", "enlace perdido por {}, esperando"),
    _e("attempt {} of {}: {}", "intento {} de {}: {}"),
    _e("attempt {} of {}: {}, waiting", "intento {} de {}: {}, esperando"),
    _e("attempt {} of {}: {} again", "intento {} de {}: {} de nuevo"),
    _e("attempt {} of {}: relaunching Gazebo", "intento {} de {}: relanzando Gazebo"),
    _e("attempt {} of {}: relaunching move_group", "intento {} de {}: relanzando move_group"),
    _e("attempt {} of {}: simulator paused?, waiting",
       "intento {} de {}: simulador en pausa?, esperando"),
    _e("relaunching the {} stack", "relanzando la pila de {}"),
    _e("attempt {} of {}: setting the clock of the motion nodes again",
       "intento {} de {}: ajustando el reloj de los nodos de movimiento de nuevo"),

    # the simulator port
    # el puerto del simulador
    _e("simulator paused?", "simulador en pausa?"),
    _e("With nothing chosen: {}. Own worlds: {}",
       "Sin elegir se usa: {}. Los mundos propios van en {}"),
    _e("worlds: {} in the folder", "mundos: {} en la carpeta"),
    _e("worlds: {} in the folder; SIM list updated",
       "mundos: {} en la carpeta; lista de SIM actualizada"),
    _e("worlds: {} in the folder; SIM list unchanged",
       "mundos: {} en la carpeta; lista de SIM sin cambios"),
    _e("world {} does not exist", "no existe el mundo {}"),
    _e("put {} back in {}", "vuelve a poner {} en {}"),
    _e("could not read the worlds folder {}: {}", "no se pudo leer la carpeta de mundos {}: {}"),
    _e("Gazebo closed, relaunching", "Gazebo se cerro, relanzando"),
    _e("relaunching Gazebo", "relanzando Gazebo"),
    _e("move_group closed, relaunching", "move_group se cerro, relanzando"),
    _e("relaunching move_group", "relanzando move_group"),
    _e("starting Gazebo", "arrancando Gazebo"),
    _e("Gazebo up, waiting for move_action", "Gazebo en pie, esperando move_action"),
    _e("move_action up, waiting for the controllers",
       "move_action en pie, esperando los controladores"),
    _e("Gazebo is not up", "Gazebo no esta en pie"),
    _e("move_group is not up", "move_group no esta en pie"),
    _e("no move_action", "sin move_action"),
    _e("move_action up and no /joint_states", "move_action en pie y sin /joint_states"),
    _e("the simulator did not come up", "el simulador no levanto"),
    _e("the simulator did not come up: {}", "el simulador no levanto: {}"),
    _e("the simulator did not come up: sim_stack.sh exited with {}: world {} does not "
       "exist; its output is in {}",
       "el simulador no levanto: sim_stack.sh salio con {}: el mundo {} no existe; su "
       "salida, en {}"),
    _e("the simulator did not come up: {} exited with {}: {}; its output is in {}",
       "el simulador no levanto: {} salio con {}: {}; su salida, en {}"),
    _e("the simulator did not come up: {} exited with {}; its output is in {}",
       "el simulador no levanto: {} salio con {}; su salida, en {}"),
    _e("the simulator did not come up in {} s: {}; Gazebo's and move_group's output is in {}",
       "el simulador no levanto en {} s: {}; la salida de Gazebo y move_group, en {}"),
    _e("the simulator did not come up in {} s: Gazebo is not up; Gazebo's and "
       "move_group's output is in {}",
       "el simulador no levanto en {} s: Gazebo no esta en pie; la salida de Gazebo y "
       "move_group, en {}"),
    _e("the simulator did not come up in {} s: move_group is not up; Gazebo's and "
       "move_group's output is in {}",
       "el simulador no levanto en {} s: move_group no esta en pie; la salida de Gazebo "
       "y move_group, en {}"),
    _e("the simulator did not come up in {} s: no move_action; Gazebo's and "
       "move_group's output is in {}",
       "el simulador no levanto en {} s: sin move_action; la salida de Gazebo y "
       "move_group, en {}"),
    _e("the simulator did not come up in {} s: move_action up and no /joint_states; "
       "Gazebo's and move_group's output is in {}",
       "el simulador no levanto en {} s: move_action en pie y sin /joint_states; la "
       "salida de Gazebo y move_group, en {}"),
    _e("{} exited with {}: {}; its output is in {}", "{} salio con {}: {}; su salida, en {}"),
    _e("{} exited with {}; its output is in {}", "{} salio con {}; su salida, en {}"),

    # the USB and WiFi ports: the real arm's stack
    # los puertos USB y WiFi: la pila del brazo real
    _e("the arm's stack did not come up: {}", "la pila del brazo no levanto: {}"),
    _e("the arm's stack did not come up: {} exited with {}: {}; its output is in {}",
       "la pila del brazo no levanto: {} salio con {}: {}; su salida, en {}"),
    _e("the arm's stack did not come up: {} exited with {}; its output is in {}",
       "la pila del brazo no levanto: {} salio con {}; su salida, en {}"),
    _e("the arm's stack did not come up in {} s: {}", "la pila del brazo no levanto en {} s: {}"),
    _e("agent up, waiting for the arm's session", "agente en pie, esperando la sesion del brazo"),
    _e("attempt {} of {}: agent up, waiting for the arm's session, waiting",
       "intento {} de {}: agente en pie, esperando la sesion del brazo"),
    _e("micro-ROS agent closed, relaunching", "el agente micro-ROS se cerro, relanzando"),
    _e("relaunching the micro-ROS agent", "relanzando el agente micro-ROS"),
    _e("robot_state_publisher closed, relaunching",
       "robot_state_publisher se cerro, relanzando"),
    _e("robot_state_publisher and move_group closed, relaunching",
       "robot_state_publisher y move_group se cerraron, relanzando"),
    _e("relaunching robot_state_publisher", "relanzando robot_state_publisher"),
    _e("relaunching robot_state_publisher and move_group",
       "relanzando robot_state_publisher y move_group"),
    _e("arm_control closed, relaunching", "arm_control se cerro, relanzando"),
    _e("relaunching arm_control", "relanzando arm_control"),
    _e("robot_state_publisher and arm_control closed, relaunching",
       "robot_state_publisher y arm_control se cerraron, relanzando"),
    _e("relaunching robot_state_publisher and arm_control",
       "relanzando robot_state_publisher y arm_control"),
    _e("move_group and arm_control closed, relaunching",
       "move_group y arm_control se cerraron, relanzando"),
    _e("relaunching move_group and arm_control", "relanzando move_group y arm_control"),
    _e("robot_state_publisher and move_group and arm_control closed, relaunching",
       "robot_state_publisher, move_group y arm_control se cerraron, relanzando"),
    _e("relaunching robot_state_publisher and move_group and arm_control",
       "relanzando robot_state_publisher, move_group y arm_control"),
    _e("starting the micro-ROS agent", "arrancando el agente micro-ROS"),
    _e("agent up, starting robot_state_publisher, move_group and arm_control",
       "agente en pie, arrancando robot_state_publisher, move_group y arm_control"),
    _e("the arm's session is open; waiting for arm_stack.sh to finish",
       "la sesion del brazo esta abierta; esperando a que termine arm_stack.sh"),
    _e("the micro-ROS agent is not up; its output is in {}",
       "el agente micro-ROS no esta en pie; su salida, en {}"),
    _e("robot_state_publisher not up; their output is in {}",
       "robot_state_publisher sin levantar; su salida, en {}"),
    _e("move_group not up; their output is in {}",
       "move_group sin levantar; su salida, en {}"),
    _e("robot_state_publisher and move_group not up; their output is in {}",
       "robot_state_publisher y move_group sin levantar; su salida, en {}"),
    _e("arm_control not up; their output is in {}", "arm_control sin levantar; su salida, en {}"),
    _e("robot_state_publisher and arm_control not up; their output is in {}",
       "robot_state_publisher y arm_control sin levantar; su salida, en {}"),
    _e("move_group and arm_control not up; their output is in {}",
       "move_group y arm_control sin levantar; su salida, en {}"),
    _e("robot_state_publisher and move_group and arm_control not up; their output is in {}",
       "robot_state_publisher, move_group y arm_control sin levantar; su salida, en {}"),
    _e("no move_action; move_group's output is in {}",
       "sin move_action; la salida de move_group, en {}"),
    _e("the arm's session is open and /joint_states is not arriving; the agent's output "
       "is in {}",
       "la sesion del brazo esta abierta y no llega /joint_states; la salida del agente, "
       "en {}"),
    _e("no session from the arm: {}; the agent's output is in {}",
       "sin sesion del brazo: {}; la salida del agente, en {}"),

    # the USB port
    # el puerto USB
    _e("The baud rate goes with the chip, from projects/barc/config/link.env",
       "Los baudios van con el chip, segun projects/barc/config/link.env"),
    _e("its chip ({}) is not in projects/barc/config/link.env: its baud rate is unknown",
       "su chip ({}) no esta en projects/barc/config/link.env: no se saben sus baudios"),
    _e("no USB ids", "sin ids USB"),
    _e("no serial device of a known chip: {}", "ningun dispositivo serie de un chip conocido: {}"),
    _e("no serial device plugged in", "no hay ningun dispositivo serie enchufado"),
    _e("serial devices: {}, {} of a known chip",
       "dispositivos serie: {}, {} de un chip conocido"),
    _e("serial devices: {}, {} of a known chip; USB list updated",
       "dispositivos serie: {}, {} de un chip conocido; lista de USB actualizada"),
    _e("serial devices: {}, {} of a known chip; USB list unchanged",
       "dispositivos serie: {}, {} de un chip conocido; lista de USB sin cambios"),
    _e("{} is not plugged in", "{} no esta enchufado"),
    _e("is the arm on, and does it run the firmware for the serial line?",
       "esta encendido el brazo, y lleva el firmware para la linea serie?"),

    # the WiFi port
    # el puerto WiFi
    _e("NetworkManager (nmcli) is not installed: the network this PC is on cannot be read",
       "NetworkManager (nmcli) no esta instalado: no se puede leer en que red esta este "
       "equipo"),
    _e("could not read the WiFi network: {}", "no se pudo leer la red WiFi: {}"),
    _e("NetworkManager did not answer in {} s", "NetworkManager no contesto en {} s"),
    _e("nmcli exited with {}: {}", "nmcli salio con {}: {}"),
    _e("this PC is on no WiFi network, not on '{}'",
       "este equipo no esta en ninguna red WiFi, ni en '{}'"),
    _e("This PC is on no WiFi network; the arm's is '{}'",
       "Este equipo no esta en ninguna red WiFi; la del brazo es '{}'"),
    _e("this PC is on '{}', not on '{}'", "este equipo esta en '{}', no en '{}'"),
    _e("This PC is on '{}', not on the arm's network '{}'",
       "Este equipo esta en '{}', no en la red del brazo '{}'"),
    _e("this PC has {} on '{}', and the arm sends its session to {}",
       "este equipo tiene {} en '{}', y el brazo manda su sesion a {}"),
    _e("no address", "ninguna direccion"),
    _e("This PC is on '{}', the arm's network", "Este equipo esta en '{}', la red del brazo"),
    _e("WiFi network: {}", "red WiFi: {}"),
    _e("WiFi network: {}; WiFi list updated", "red WiFi: {}; lista de WiFi actualizada"),
    _e("WiFi network: {}; WiFi list unchanged", "red WiFi: {}; lista de WiFi sin cambios"),
    _e("is the arm on, does it run the firmware for WiFi, and is this PC still on '{}'?",
       "esta encendido el brazo, lleva el firmware para WiFi, y sigue este equipo en '{}'?"),

    # ----------------------------------------------------------------------
    # system_watchdog
    # ----------------------------------------------------------------------
    _e("system_watchdog ready; watching {} core node(s) and {} optional, {} s of grace "
       "at startup",
       "system_watchdog listo; vigila {} nodo(s) de nucleo y {} opcional(es), {} s de "
       "gracia al arrancar"),
    _e("system_watchdog ready; watching {} core node(s) and {} optional, {} s of grace "
       "at startup; stop button SIMULATED",
       "system_watchdog listo; vigila {} nodo(s) de nucleo y {} opcional(es), {} s de "
       "gracia al arrancar; boton de paro SIMULADO"),
    _e("system_watchdog ready; watching {} core node(s) and {} optional, {} s of grace "
       "at startup; arm faults SIMULABLE",
       "system_watchdog listo; vigila {} nodo(s) de nucleo y {} opcional(es), {} s de "
       "gracia al arrancar; fallos del brazo SIMULABLES"),
    _e("system_watchdog ready; watching {} core node(s) and {} optional, {} s of grace "
       "at startup; stop button SIMULATED; arm faults SIMULABLE",
       "system_watchdog listo; vigila {} nodo(s) de nucleo y {} opcional(es), {} s de "
       "gracia al arrancar; boton de paro SIMULADO; fallos del brazo SIMULABLES"),
    _e("startup grace period", "periodo de gracia al arrancar"),

    # the stop button
    # el boton de paro
    _e("stop button PRESSED", "boton de paro PULSADO"),
    _e("stop button released; the arm is disarmed", "boton de paro liberado; el brazo esta desarmado"),
    _e("stop button (simulated) PRESSED", "boton de paro (simulado) PULSADO"),
    _e("stop button (simulated) released", "boton de paro (simulado) liberado"),
    _e("[sim] would be sent to the arm: {} (no firmware connected)",
       "[sim] se enviaria al brazo: {} (sin firmware conectado)"),
    _e("[sim] would be sent to the arm: STOP (no firmware connected)",
       "[sim] se enviaria al brazo: PARO (sin firmware conectado)"),
    _e("[sim] would be sent to the arm: stop release (no firmware connected)",
       "[sim] se enviaria al brazo: liberacion del paro (sin firmware conectado)"),
    _e("STOP", "PARO"),
    _e("stop release", "liberacion del paro"),
    _e("STOP sent to the arm over {}", "PARO enviado al brazo por {}"),
    _e("stop release sent to the arm over {}", "liberacion del paro enviada al brazo por {}"),
    _e("STOP not sent to the arm over {}: arm_control did not answer; the motion is "
       "held through motion_controller",
       "PARO no enviado al brazo por {}: arm_control no contesto; el movimiento se "
       "retiene a traves de motion_controller"),
    _e("stop release not sent to the arm over {}: arm_control did not answer; the arm "
       "stays stopped: stop and rearm again",
       "liberacion del paro no enviada al brazo por {}: arm_control no contesto; el "
       "brazo sigue parado: vuelve a parar y a rearmar"),
    _e("STOP not sent to the arm over {}: {}", "PARO no enviado al brazo por {}: {}"),
    _e("stop release not sent to the arm over {}: {}",
       "liberacion del paro no enviada al brazo por {}: {}"),

    # who drives the button and the faults
    # quien lleva el boton y los fallos
    _e("the stop button is the arm's own over {}: its firmware reports it, and it is not "
       "simulated",
       "el boton de paro es el del propio brazo por {}: lo informa su firmware, y no se "
       "simula"),
    _e("an arm fault is the arm's own over {}: its firmware reports it, and it is not "
       "simulated",
       "los fallos del brazo son del propio brazo por {}: los informa su firmware, y no "
       "se simulan"),
    _e("over {} the stop button and the arm faults come from the arm's firmware: not "
       "simulated",
       "por {} el boton de paro y los fallos del brazo vienen de su firmware: no se "
       "simulan"),
    _e("without the arm's firmware, the stop button and the arm faults are simulated again",
       "sin el firmware del brazo, el boton de paro y los fallos del brazo vuelven a "
       "simularse"),

    # the link and the arm's faults
    # el enlace y los fallos del brazo
    _e("link to the arm restored", "enlace con el brazo restablecido"),
    _e("lost the link to the arm: no /joint_states arriving",
       "se perdio el enlace con el brazo: no llega /joint_states"),
    _e("the arm stops reporting faults", "el brazo deja de reportar fallos"),
    _e("the arm reports fault {}", "el brazo reporta el fallo {}"),
    _e("the arm reports an unknown fault ({})", "el brazo reporta un fallo desconocido ({})"),
    _e("forgetting the arm fault of the session that ends ({}): if it persists, the arm "
       "will report it again when it comes back",
       "se olvida el fallo del brazo de la sesion que termina ({}): si sigue, el brazo lo "
       "dira al volver"),
    _e("forgetting the arm fault of the session that ends ({}, {}): if it persists, the "
       "arm will report it again when it comes back",
       "se olvida el fallo del brazo de la sesion que termina ({}, {}): si sigue, el brazo "
       "lo dira al volver"),
    _e("the cause of the alarm is gone; it is still to be cleared",
       "la causa de la alarma ha desaparecido; queda por borrar"),
    _e("the base is off level", "la base esta desnivelada"),
    _e("level the base and clear the alarm", "nivela la base y borra la alarma"),
    _e("THE BASE IS TIPPING", "LA BASE ESTA VOLCANDO"),
    _e("stand clear, straighten the arm and rearm it", "apartate, endereza el brazo y rearmalo"),
    _e("no encoder reading", "sin lectura de encoder"),
    _e("no encoder reading ({})", "sin lectura de encoder ({})"),
    _e("the encoder bus is not answering", "el bus de encoders no responde"),
    _e("check the bus and the node that reads the encoders",
       "revisa el bus y el nodo que lee los encoders"),
    _e("driver de-energised for no reason ({})", "driver apagado sin motivo ({})"),
    _e("check that driver's power supply and enable",
       "revisa la alimentacion y el enable de ese driver"),
    _e("check the firmware log", "revisa el log del firmware"),
    _e("{} outside its travel: {} degrees", "{} fuera de recorrido: {} grados"),

    # the nodes it watches
    # los nodos que vigila
    _e("the layer is back; watching again", "la capa volvio; se vigila de nuevo"),
    _e("restart the application layer", "reinicia la capa de aplicacion"),
    _e("restart the application layer: {}", "reinicia la capa de aplicacion: {}"),
    _e("restart the application layer, and check its log",
       "reinicia la capa de aplicacion, y revisa su log"),
    _e("restart the application layer: {}, and check its log",
       "reinicia la capa de aplicacion: {}, y revisa su log"),
    _e("it blocks nothing; launch it again whenever you like",
       "no bloquea nada; vuelve a lanzarlo cuando quieras"),
    _e("stopped responding: {}", "dejo de responder: {}"),
    _e("not running: {}", "no esta corriendo: {}"),
    _e("check the detail from the node reporting it", "revisa el detalle del nodo que reporta"),
    _e("restart announced: {} s without alarming on absent nodes",
       "reinicio anunciado: {} s sin alarmar por nodos ausentes"),
    _e("notice received", "aviso recibido"),
    _e("{} stopped on request; watched again when it beats",
       "{} parado a peticion; se vigila de nuevo cuando lata"),
    _e("{} was announced as stopping and is still beating; watched as ever",
       "{} se anuncio como parado y sigue latiendo; se vigila como siempre"),
    _e("{} (mode_manager is not answering to raise it)",
       "{} (mode_manager no responde para alarmar)"),

    # ----------------------------------------------------------------------
    # routine_manager
    # ----------------------------------------------------------------------
    # The tool a routine is for (tool_ref.py)
    _e("no tool", "sin herramienta"),
    _e("made before routines said their tool: declare it in the Routines tab",
       "hecha antes de que las rutinas dijeran su herramienta: declarala en la "
       "pestana Rutinas"),
    _e("made for '{}', which is not in the tool library",
       "hecha para '{}', que no esta en la biblioteca de herramientas"),
    _e("made with no tool and '{}' is fitted: remove it to run this routine",
       "hecha sin herramienta y esta montada '{}': retirala para ejecutar esta rutina"),
    _e("made for '{}' and no tool is fitted: fit it to run this routine",
       "hecha para '{}' y no hay herramienta montada: montala para ejecutar esta rutina"),
    _e("made for '{}' and '{}' is fitted: fit '{}' to run this routine",
       "hecha para '{}' y esta montada '{}': monta '{}' para ejecutar esta rutina"),
    _e("'{}' does not say its tool: declare it in the Routines tab first",
       "'{}' no dice su herramienta: declarala primero en la pestana Rutinas"),
    _e("'{}' is for {}: fit it to teach this routine",
       "'{}' es para {}: montala para ensenar esta rutina"),
    _e("the routine is for no tool: there is nothing to run '{}' on",
       "la rutina es sin herramienta: no hay donde ejecutar '{}'"),
    _e("'{}' has no action '{}'", "'{}' no tiene la accion '{}'"),
    _e("'{}' already says it is for {}: make a copy to use it with another tool",
       "'{}' ya dice que es para {}: haz una copia para usarla con otra herramienta"),
    _e("the tool library is not known: is tool_manager running?",
       "no se conoce la biblioteca de herramientas: esta tool_manager en marcha?"),
    _e("'{}' cannot be declared: {}", "'{}' no se puede declarar: {}"),
    _e("{} takes its orientation from the step before it, which is a taught point: "
       "write its orientation_rpy and declare again",
       "{} toma su orientacion del paso anterior, que es un punto ensenado: escribe "
       "su orientation_rpy y declara de nuevo"),
    _e("{} turns without saying where to: write its position and declare again",
       "{} gira sin decir hacia donde: escribe su position y declara de nuevo"),
    _e("{} is in {} coordinates, which cannot be moved to the tool: write it in "
       "CARTESIAN and declare again",
       "{} esta en coordenadas {}, que no se pueden pasar a la herramienta: escribelo "
       "en CARTESIAN y declara de nuevo"),
    _e("'{}' declared for no tool: its poses stay as they were; the file as it was "
       "is kept as {}",
       "'{}' declarada sin herramienta: sus poses quedan como estaban; el archivo tal "
       "como estaba queda como {}"),
    _e("'{}' declared for no tool: its poses stay as they were",
       "'{}' declarada sin herramienta: sus poses quedan como estaban"),
    _e("'{}' declared for '{}': {} programmed pose(s) moved from the flange to its "
       "TCP; the file as it was is kept as {}",
       "'{}' declarada para '{}': {} pose(s) programada(s) pasada(s) de la brida a su "
       "TCP; el archivo tal como estaba queda como {}"),
    _e("'{}' declared for '{}': {} programmed pose(s) moved from the flange to its TCP",
       "'{}' declarada para '{}': {} pose(s) programada(s) pasada(s) de la brida a su TCP"),
    _e("routine_manager ready; library {}: {} routine(s)",
       "routine_manager listo; biblioteca {}: {} rutina(s)"),
    _e("library at {}: {} routine(s)", "biblioteca en {}: {} rutina(s)"),
    _e("{} routine(s)", "{} rutina(s)"),
    _e("'{}': {} step(s)", "'{}': {} paso(s)"),
    _e("'{}' loaded with {} step(s) that will not work",
       "'{}' cargada con {} paso(s) que no van a funcionar"),
    _e("'{}' loaded with {} step(s) that will not work: {}",
       "'{}' cargada con {} paso(s) que no van a funcionar: {}"),
    _e("'{}' reloaded: the file changed", "'{}' recargada: el fichero cambio"),
    _e("cannot reload '{}': {}", "no se puede recargar '{}': {}"),
    _e("cannot read {}: {}", "no se puede leer {}: {}"),
    _e("'{}' does not exist (pass create to make it)", "'{}' no existe (pasa create para crearla)"),
    _e("cannot create '{}': {}", "no se puede crear '{}': {}"),
    _e("no routine named '{}'", "no hay ninguna rutina llamada '{}'"),
    _e("routine '{}' deleted", "rutina '{}' borrada"),
    _e("routine '{}' cleared", "rutina '{}' vaciada"),
    _e("routine renamed to '{}'", "rutina renombrada a '{}'"),
    _e("invalid name '{}'", "nombre no valido '{}'"),
    _e("invalid routine name '{}'", "nombre de rutina no valido '{}'"),
    _e("invalid point name '{}'", "nombre de punto no valido '{}'"),
    _e("'{}' already exists", "'{}' ya existe"),
    _e("'{}' already in this routine", "'{}' ya esta en esta rutina"),
    _e("cannot write routine: {}", "no se puede escribir la rutina: {}"),
    _e("edit failed: {}", "la edicion fallo: {}"),
    _e("unknown operation {}", "operacion desconocida {}"),
    _e("no action given", "no se ha dado ninguna accion"),
    _e("action '{}' inserted at {}", "accion '{}' insertada en {}"),

    # teaching and points
    # ensenar y puntos
    _e("cannot teach: {}", "no se puede ensenar: {}"),
    _e("no /joint_states received yet", "todavia no ha llegado /joint_states"),
    _e("/joint_states is {} s old", "/joint_states tiene {} s de edad"),
    _e("missing joints: {}", "faltan juntas: {}"),
    _e("has {} joint values, the model has {}", "tiene {} valores de junta y el modelo tiene {}"),
    _e("{} at {} deg, outside [{}, {}]", "{} a {} grados, fuera de [{}, {}]"),
    _e("says neither where to go nor how to turn", "no dice ni adonde ir ni como girar"),
    _e("{} coordinates are not supported", "las coordenadas {} no estan soportadas"),
    _e("'{}': {} coordinates are not supported", "'{}': las coordenadas {} no estan soportadas"),
    _e("'{}' cannot be read: {}", "'{}' no se puede leer: {}"),
    _e("the file holds no keys, so it is not a routine",
       "el fichero no tiene claves, asi que no es una rutina"),
    # The reason of one step, named by its point: "'p3': joint_2 at ...".
    # La razon de un paso, con su punto delante: "'p3': joint_2 a ...".
    _e("'{}': {}", "'{}': {}"),
    _e("'{}' updated at index {} in '{}'", "'{}' actualizado en el indice {} de '{}'"),
    _e("'{}' appended at index {} in '{}'", "'{}' anadido en el indice {} de '{}'"),
    _e("'{}' inserted at index {} in '{}'", "'{}' insertado en el indice {} de '{}'"),
    _e("no point '{}' in '{}'", "no hay ningun punto '{}' en '{}'"),
    _e("point '{}' deleted", "punto '{}' borrado"),
    _e("point '{}' updated", "punto '{}' actualizado"),
    _e("point '{}' moved to {}", "punto '{}' movido a {}"),
    _e("point renamed to '{}'", "punto renombrado a '{}'"),

    # ----------------------------------------------------------------------
    # tool_manager
    # ----------------------------------------------------------------------
    # The fitted tool's file, for move_group
    _e("{}; starting with no tool", "{}; arrancando sin herramienta"),
    _e("cannot write {}: {}; move_group keeps the TCP it was started with",
       "no se puede escribir {}: {}; move_group conserva el TCP con que arranco"),
    _e("tool_manager ready; library {}: {} tool(s), fitted: {}",
       "tool_manager listo; biblioteca {}: {} herramienta(s), montada: {}"),
    _e("wrote a starter tool library in {}", "biblioteca de herramientas de partida escrita en {}"),
    _e("the tool library is now one file per tool in {}; the old tools.yaml is kept as "
       "tools.yaml.migrated",
       "la biblioteca de herramientas es ahora un archivo por herramienta en {}; el "
       "tools.yaml antiguo queda como tools.yaml.migrated"),
    _e("the arm's ports cannot be read ({}): {}",
       "no se pueden leer los puertos del brazo ({}): {}"),
    _e("cannot write {}: {}", "no se puede escribir {}: {}"),
    _e("the fitted tool's sheet '{}' is gone; it stays fitted as it was read",
       "la ficha de la herramienta montada '{}' ya no esta; sigue montada tal como se leyo"),
    _e("the sheet of '{}' has errors now; the tool stays fitted as it was read",
       "la ficha de '{}' tiene errores ahora; la herramienta sigue montada tal como se leyo"),
    _e("no tool '{}' in the library", "no hay ninguna herramienta '{}' en la biblioteca"),
    _e("'{}' has errors in its sheet: fix it first",
       "'{}' tiene errores en su ficha: corrigela primero"),
    _e("fitted '{}'", "montada '{}'"),
    _e("tool removed", "herramienta retirada"),
    _e("no tool fitted", "no hay herramienta montada"),
    _e("a tool action is running", "hay una accion de herramienta en marcha"),
    _e("the tool is still busy", "la herramienta sigue ocupada"),
    _e("'{}' does not support '{}'", "'{}' no admite '{}'"),
    _e("'{}' started on '{}'", "'{}' iniciada en '{}'"),
    _e("'{}' done on '{}'", "'{}' hecho sobre '{}'"),
    _e("touch probe, no actuation", "palpador, sin actuacion"),
    _e("'{}' on '{}' gave up after {} s waiting for {}",
       "'{}' en '{}' se rindio tras {} s esperando {}"),
    _e("'{}' failed on '{}': {}", "'{}' fallo en '{}': {}"),
    _e("'{}' on '{}', its sheet's initial action: the tool and BARC start from a known state",
       "'{}' en '{}', la accion inicial de su ficha: la herramienta y BARC parten de un "
       "estado conocido"),
    _e("the initial action did not run: {}", "la accion inicial no se ejecuto: {}"),

    # an external tool: its node, started, asked and brought down
    # una herramienta externa: su nodo, arrancado, consultado y bajado
    _e("fitted '{}'; starting its node", "'{}' montada; arrancando su nodo"),
    _e("'{}' done on '{}': {}", "'{}' hecho sobre '{}': {}"),
    _e("'{}': starting {}", "'{}': arrancando {}"),
    _e("'{}': waiting for its node (nothing to start)",
       "'{}': esperando su nodo (no hay nada que arrancar)"),
    _e("'{}': {}: started ({})", "'{}': {}: arrancado ({})"),
    _e("'{}': {}: ready", "'{}': {}: listo"),
    _e("'{}': {}: stopped ({})", "'{}': {}: detenido ({})"),
    _e("'{}': {}: already running ({} {}): used, and left running",
       "'{}': {}: ya estaba corriendo ({} {}): se usa, y se deja corriendo"),
    _e("'{}': ready", "'{}': lista"),
    _e("'{}' is fitted and NOT ready: {}", "'{}' esta montada y NO esta lista: {}"),
    _e("'{}': its node answers again", "'{}': su nodo responde de nuevo"),
    _e("'{}': its node {} went silent: not ready",
       "'{}': su nodo {} dejo de responder: no esta lista"),
    _e("'{}' is not ready ({})", "'{}' no esta lista ({})"),
    _e("'{}' is not ready (its node is not started yet)",
       "'{}' no esta lista (su nodo aun no arranca)"),
    _e("'{}' did not answer '{}'", "'{}' no respondio a '{}'"),
    _e("'{}' refused '{}'", "'{}' rechazo '{}'"),
    _e("'{}' on '{}' gave up after its timeout ({} s)",
       "'{}' en '{}' se abandono tras su tiempo limite ({} s)"),
    _e("'{}': had to be killed, not ending on SIGINT: {}",
       "'{}': hubo que matarlo, no termino con SIGINT: {}"),
    _e("brought down {} process group(s) a previous tool_manager left running for its tool",
       "se bajaron {} grupo(s) de procesos que un tool_manager anterior dejo corriendo "
       "para su herramienta"),
    _e("its node {} did not say ready within {} s",
       "su nodo {} no dijo estar listo en {} s"),
    _e("its node does not serve {}, which the sheet has",
       "su nodo no atiende {}, que la ficha tiene"),
    _e("waiting for the port to start its node", "esperando el puerto para arrancar su nodo"),
    _e("waiting for the driver ({})", "esperando el driver ({})"),
    _e("not answering ({})", "no responde ({})"),
    _e("not ready: {}", "no lista: {}"),
    _e("fault: {}", "falla: {}"),
    _e("starting", "arrancando"),
    _e("{} sent to {}", "{} enviado a {}"),
    _e("an input is forced only in the simulator: on the real arm it is read",
       "una entrada solo se fuerza en el simulador: en el brazo real se lee"),
    _e("{} forced to {}", "{} forzado a {}"),
    _e("'{}' has no channel '{}'", "'{}' no tiene ningun canal '{}'"),
    _e("unknown operation", "operacion desconocida"),
    _e("the sheet of '{}' has {} error(s)", "la ficha de '{}' tiene {} error(es)"),
    _e("the sheet has errors", "la ficha tiene errores"),
    _e("{} -- {}", "{} -- {}"),
    _e("the sheet is right", "la ficha esta bien"),
    _e("cannot write the sheet: {}", "no se puede escribir la ficha: {}"),
    _e("'{}' saved as '{}'", "'{}' guardada como '{}'"),
    _e("'{}' saved", "'{}' guardada"),
    _e("'{}' is fitted: remove it first", "'{}' esta montada: retirala primero"),
    _e("cannot delete the sheet: {}", "no se puede borrar la ficha: {}"),
    _e("'{}' deleted", "'{}' borrada"),
    _e("an action's name is letters, digits, - and _",
       "el nombre de una accion son letras, digitos, - y _"),
    _e("'{}' already has an action '{}'", "'{}' ya tiene una accion '{}'"),
    _e("no output has a value yet: move them first",
       "ninguna salida tiene valor todavia: muevelas primero"),
    _e("the action would leave the sheet of '{}' wrong",
       "la accion dejaria mal la ficha de '{}'"),
    _e("action '{}' added to '{}'", "accion '{}' agregada a '{}'"),
    _e("action '{}' added to '{}'; its sheet was written again whole and lost its comments",
       "accion '{}' agregada a '{}'; su ficha se escribio de nuevo entera y perdio sus "
       "comentarios"),

    # what is wrong with a sheet (tool_schema)
    _e("the sheet is not valid YAML: {}", "la ficha no es YAML valido: {}"),
    _e("the sheet is not valid YAML (line {}): {}", "la ficha no es YAML valido (linea {}): {}"),
    _e("the sheet must be a set of blocks: info, mount, model, outputs, inputs, streams, "
       "actions",
       "la ficha debe ser un conjunto de bloques: info, mount, model, outputs, inputs, "
       "streams, actions"),
    _e("a tool's name is letters, digits, - and _",
       "el nombre de una herramienta son letras, digitos, - y _"),
    _e("the name '{}' is already in the library", "el nombre '{}' ya esta en la biblioteca"),
    _e("unknown block '{}'; the blocks are {}", "bloque desconocido '{}'; los bloques son {}"),
    _e("{}: the block is missing", "{}: falta el bloque"),
    _e("{}: must be a block of fields", "{}: debe ser un bloque de campos"),
    _e("{}: unknown field '{}'; the fields here are {}",
       "{}: campo desconocido '{}'; los campos aqui son {}"),
    _e("{}: is missing", "{}: falta"),
    _e("{}: must be a number", "{}: debe ser un numero"),
    _e("{}: must be between {} and {}", "{}: debe estar entre {} y {}"),
    _e("{}: must be one of the arm's supplies: {} V",
       "{}: debe ser una de las alimentaciones del brazo: {} V"),
    _e("{}: must be a list of 3 numbers", "{}: debe ser una lista de 3 numeros"),
    _e("{}: {} kg is more than the arm can carry ({} kg)",
       "{}: {} kg es mas de lo que el brazo puede cargar ({} kg)"),
    _e("{}: is now the block model, with the tool's URDF in model.urdf",
       "{}: ahora es el bloque model, con el URDF de la herramienta en model.urdf"),
    _e("{}: must be the name of a .urdf file, from the tool library's folder, e.g. "
       "my_tool/my_tool.urdf",
       "{}: debe ser el nombre de un archivo .urdf, desde la carpeta de la biblioteca de "
       "herramientas, p. ej. mi_herramienta/mi_herramienta.urdf"),
    _e("{}: needs the block model: the joint is one of the model's",
       "{}: necesita el bloque model: la union es una del modelo"),
    _e("{}: must be the name of a joint of the model", "{}: debe ser el nombre de una union "
       "del modelo"),
    _e("{}: '{}' is already moved by '{}'", "{}: '{}' ya la mueve '{}'"),
    _e("{}: cannot be 0", "{}: no puede ser 0"),
    _e("{}: must be a text, e.g. mm or kPa", "{}: debe ser un texto, p. ej. mm o kPa"),
    _e("{}: must be a text", "{}: debe ser un texto"),
    _e("{}: needs at least two points [raw, physical]",
       "{}: necesita al menos dos puntos [crudo, fisico]"),
    _e("{}: two points share a raw or a physical value",
       "{}: dos puntos comparten un valor crudo o fisico"),
    _e("{}: must keep going one way: the physical value rises, or falls, all along",
       "{}: debe ir siempre en un sentido: el valor fisico sube, o baja, en todo el tramo"),
    _e("{}: raw value {} is outside the signal's range {} to {}",
       "{}: el valor crudo {} esta fuera del rango de la senal, {} a {}"),
    _e("{}: must be [min, max] with min < max", "{}: debe ser [min, max] con min < max"),
    _e("{}: goes beyond what the calibration covers ({} to {})",
       "{}: va mas alla de lo que cubre la calibracion ({} a {})"),
    _e("{}: must be a block with one entry per channel",
       "{}: debe ser un bloque con una entrada por canal"),
    _e("{}: must be one of {}", "{}: debe ser uno de {}"),
    _e("{}: '{}' is not one of the arm's {}: {}", "{}: '{}' no es uno de los {} del brazo: {}"),
    _e("{}: '{}' is already used by '{}'", "{}: '{}' ya lo usa '{}'"),
    _e("{}: {} can only be read on {}", "{}: {} solo se puede leer en {}"),
    _e("{}: must be [min, max] within {} to {}", "{}: debe ser [min, max] dentro de {} a {}"),
    _e("{}: must be up, down or none", "{}: debe ser up, down o none"),
    _e("{}: must be high or low", "{}: debe ser high o low"),
    _e("{}: must be hold, off or a value inside the channel's range",
       "{}: debe ser hold, off o un valor dentro del rango del canal"),
    _e("{}: shares its PWM pair with '{}' and needs the same frequency ({} Hz against {} Hz)",
       "{}: comparte su par PWM con '{}' y necesita la misma frecuencia ({} Hz contra {} Hz)"),
    _e("{}: must be a block with one entry per stream",
       "{}: debe ser un bloque con una entrada por stream"),
    _e("{}: a stream needs topic and type, e.g. /wrist_cam/image_raw and sensor_msgs/Image",
       "{}: un stream necesita topic y type, p. ej. /wrist_cam/image_raw y sensor_msgs/Image"),
    _e("{}: must be a block with one entry per action",
       "{}: debe ser un bloque con una entrada por accion"),
    _e("{}: an action needs set, wait or until", "{}: una accion necesita set, wait o until"),
    _e("{}: must name outputs and their values", "{}: debe nombrar salidas y sus valores"),
    _e("{}: '{}' is not one of the tool's outputs",
       "{}: '{}' no es una de las salidas de la herramienta"),
    _e("{}: {} is digital: true or false", "{}: {} es digital: true o false"),
    _e("{}: {} needs a number", "{}: {} necesita un numero"),
    _e("{}: {} {} is outside its range {} to {}", "{}: {} {} esta fuera de su rango, {} a {}"),
    _e("{}: must name inputs and what to wait for", "{}: debe nombrar entradas y que esperar"),
    _e("{}: '{}' is not one of the tool's inputs",
       "{}: '{}' no es una de las entradas de la herramienta"),
    _e("{}: {}: true or false for a digital input, or '< 40', '> 12.5' for a measure",
       "{}: {}: true o false para una entrada digital, o '< 40', '> 12.5' para una medida"),
    _e("{}: must give values and their texts, e.g. 40: max limit",
       "{}: debe dar valores y sus textos, p. ej. 40: limite maximo"),
    _e("{}: '{}' is not a value of the channel", "{}: '{}' no es un valor del canal"),
    _e("{}: {} is outside the channel's range {} to {}",
       "{}: {} esta fuera del rango del canal, {} a {}"),
    _e("{}: the text at {} must be a text", "{}: el texto en {} debe ser un texto"),
    _e("{}: must name two of the tool's actions, e.g. [close, open]",
       "{}: debe nombrar dos acciones de la herramienta, p. ej. [close, open]"),
    # an action's argument (tool_schema `arg`, tool_manager, routine_manager)
    _e("{}: {} takes the argument, and the action declares none: add arg",
       "{}: {} toma el argumento, y la accion no declara ninguno: agrega arg"),
    _e("{}: {} is digital: it cannot take an argument",
       "{}: {} es digital: no puede tomar un argumento"),
    _e("{}: '{}' takes a value and has no default: the tool key gives none",
       "{}: '{}' toma un valor y no tiene default: la tecla de herramienta no da ninguno"),
    _e("{}: must be the unit of the value: the channel's, e.g. mm, or %",
       "{}: debe ser la unidad del valor: la del canal, p. ej. mm, o %"),
    _e("{}: no output takes it: write arg as the value of an output in set",
       "{}: ninguna salida lo toma: escribe arg como valor de una salida en set"),
    _e("{}: is {} and {} is in {}: use its unit, or %",
       "{}: es {} y {} esta en {}: usa su unidad, o %"),
    _e("{}: goes beyond what the output can take ({} to {} {})",
       "{}: va mas alla de lo que la salida admite ({} a {} {})"),
    _e("{}: {} is outside {} to {} {}", "{}: {} esta fuera de {} a {} {}"),
    _e("'{}' takes no value", "'{}' no toma valor"),
    _e("'{}' needs a value in {}: it has no default",
       "'{}' necesita un valor en {}: no tiene default"),
    _e("'{}' {} {} is outside {} to {} {}", "'{}' {} {} esta fuera de {} a {} {}"),
    _e("'{}': '{}' is not a number", "'{}': '{}' no es un numero"),

    # the door, about the tool (input_router)
    _e("a routine is running: the tool is the routine's until it ends",
       "hay una rutina en marcha: la herramienta es de la rutina hasta que termine"),
    _e("the arm is moving: change the tool when it is still",
       "el brazo se esta moviendo: cambia la herramienta cuando este quieto"),
    _e("the tool is changed only with the arm IDLE or DISABLED",
       "la herramienta se cambia solo con el brazo en IDLE o DESARMADO"),
    _e("the stop is latched: release it first, then change the tool",
       "el paro esta enclavado: liberalo primero, luego cambia la herramienta"),
    _e("use channel=value, e.g. jaw=25", "usa canal=valor, p. ej. jaw=25"),
    _e("'{}' is not a value: use action:number, e.g. close_to:22",
       "'{}' no es un valor: usa accion:numero, p. ej. close_to:22"),
    # putting the simulator's world back (link_manager reset_world)
    _e("only with the simulator connected", "solo con el simulador conectado"),
    _e("the tool is being changed: wait", "se esta cambiando la herramienta: espera"),
    _e("the file of world {} is not there", "el archivo del mundo {} no esta"),
    _e("cannot read world {}: {}", "no se puede leer el mundo {}: {}"),
    _e("world {} has nothing loose to put back", "el mundo {} no tiene nada suelto que reponer"),
    _e("Gazebo did not answer: {}", "Gazebo no respondio: {}"),
    _e("{} object(s) of {} put back: {}", "{} objeto(s) de {} repuestos: {}"),
    _e("nothing of {} to put back", "nada de {} que reponer"),
    _e("{}; removed, not in the file: {}", "{}; quitados, no estan en el archivo: {}"),
    _e("the Gazebo Python bindings are missing: {}",
       "faltan las bibliotecas de Python de Gazebo: {}"),
    _e("Gazebo did not answer: no list of its models",
       "Gazebo no respondio: no dio la lista de sus modelos"),
    _e("Gazebo did not remove {}", "Gazebo no quito {}"),
    _e("Gazebo did not remove {}; is it paused?", "Gazebo no quito {}; esta en pausa?"),
    _e("Gazebo refused to create {}", "Gazebo se nego a crear {}"),
    _e("Gazebo did not create {}", "Gazebo no creo {}"),
    _e("world {}: include not found: {}", "mundo {}: no se encuentra el include {}"),
    _e("world {}: {} not put back: {}", "mundo {}: {} no se repuso: {}"),
    _e("world {}: Gazebo did not put its static models back in place",
       "mundo {}: Gazebo no devolvio a su lugar sus modelos estaticos"),
    # why world_file cannot place an object
    _e("pose relative to {}: frames inside a model are not followed",
       "pose relativa a {}: no se siguen marcos dentro de un modelo"),
    _e("pose relative to {}, which is not in the world",
       "pose relativa a {}, que no esta en el mundo"),
    _e("poses relative to each other in a cycle: {}",
       "poses relativas entre si en un ciclo: {}"),
    _e("pose '{}' is not numbers", "la pose '{}' no son numeros"),
    _e("a quat_xyzw pose needs 7 numbers", "una pose quat_xyzw necesita 7 numeros"),
    _e("a pose needs 6 numbers, not {}", "una pose necesita 6 numeros, no {}"),
    _e("rotation_format {} is not known", "rotation_format {} no se conoce"),
    _e("'{}' is not a value: a number, or true / false",
       "'{}' no es un valor: un numero, o true / false"),
    _e("the sheet needs a name", "la ficha necesita un nombre"),
    _e("say which tool", "di que herramienta"),
    _e("the action needs a name", "la accion necesita un nombre"),

    # ----------------------------------------------------------------------
    # arm_control
    # ----------------------------------------------------------------------
    _e("arm_control ready: trajectories go to {} at {} ms per sample",
       "arm_control listo: las trayectorias van a {} a {} ms por muestra"),
    _e("executing trajectory {}", "ejecutando la trayectoria {}"),
    _e("trajectory refused: {}", "trayectoria rechazada: {}"),
    _e("trajectory aborted: {}", "trayectoria abortada: {}"),
    _e("trajectory cancelled at sample {} of {}",
       "trayectoria cancelada en la muestra {} de {}"),
    _e("trajectory cancelled before it started", "trayectoria cancelada antes de empezar"),
    _e("cancelled at sample {} of {}", "cancelada en la muestra {} de {}"),
    _e("cancelled before it started", "cancelada antes de empezar"),

    # a goal that is not a motion of this arm
    # una meta que no es un movimiento de este brazo
    _e("the joints are {}, and this arm's are {}",
       "las juntas son {}, y las de este brazo son {}"),
    _e("the trajectory has no points", "la trayectoria no tiene puntos"),
    _e("point {} has {} positions for {} joints",
       "el punto {} tiene {} posiciones para {} juntas"),
    _e("point {} has {} velocities for {} joints",
       "el punto {} tiene {} velocidades para {} juntas"),
    _e("the times do not grow at point {}", "los tiempos no crecen en el punto {}"),
    _e("the trajectory holds a value that is not a number",
       "la trayectoria tiene un valor que no es un numero"),
    _e("the trajectory starts {} rad from where the arm is; the most allowed is {}",
       "la trayectoria empieza a {} rad de donde esta el brazo; lo mas que se admite "
       "es {}"),
    _e("no /joint_states from the arm: where it is is unknown",
       "sin /joint_states del brazo: no se sabe donde esta"),

    # why a trajectory ended
    # por que termino una trayectoria
    _e("the arm's ring ran dry at sample {} of {}: the chunks did not arrive in time",
       "el anillo del brazo se vacio en la muestra {} de {}: los paquetes no llegaron "
       "a tiempo"),
    _e("the arm's physical stop was pressed at sample {} of {}",
       "se pulso el paro fisico del brazo en la muestra {} de {}"),
    _e("the arm refused a chunk at sample {} of {}",
       "el brazo rechazo un paquete en la muestra {} de {}"),
    _e("the arm stopped at sample {} of {} on a stop this node did not send",
       "el brazo paro en la muestra {} de {} por una parada que este nodo no mando"),
    _e("the arm holds at sample {} of {} with error {}",
       "el brazo se detuvo en la muestra {} de {} con el error {}"),
    _e("the arm dropped the trajectory at sample {} of {}: it now reports trajectory {}",
       "el brazo solto la trayectoria en la muestra {} de {}: ahora informa de la "
       "trayectoria {}"),
    _e("the arm's status went quiet for {} s at sample {} of {}",
       "el estado del brazo callo {} s en la muestra {} de {}"),
    _e("no status from the arm in {} s: is its session open?",
       "sin estado del brazo en {} s: esta abierta su sesion?"),
    _e("the arm did not stop the trajectory it held in {} s",
       "el brazo no paro en {} s la trayectoria que tenia"),
    _e("another trajectory is playing on the arm and does not stop",
       "hay otra trayectoria en marcha en el brazo y no para"),
    _e("preempted by a new trajectory at sample {} of {}",
       "sustituida por una trayectoria nueva en la muestra {} de {}"),
    _e("preempted by a new trajectory before it started",
       "sustituida por una trayectoria nueva antes de empezar"),
    _e("replaced by a newer trajectory before it started",
       "sustituida por otra mas nueva antes de empezar"),

    # the arm's emergency stop, as the firmware reports it
    # el paro de emergencia del brazo, tal y como lo informa el firmware
    _e("the arm is stopped: rearm first", "el brazo esta parado: rearma primero"),
    _e("the arm is stopped ({})", "el brazo esta parado ({})"),
    _e("physical button", "boton fisico"),
    _e("host stop", "paro del host"),
    _e("physical button and host stop", "boton fisico y paro del host"),
    _e("stop code {}", "paro de codigo {}"),
    _e("the arm's stop is released", "el paro del brazo se ha liberado"),
    _e("the arm's drives are de-energised", "los drivers del brazo estan desenergizados"),
    _e("the arm's drives are energised", "los drivers del brazo estan energizados"),
    _e("the arm's drivers {} are de-energised", "los drivers {} del brazo estan desenergizados"),
    _e("the arm's drivers energised: {} only", "drivers del brazo energizados: solo {}"),

    # contract version 2: who the firmware is, and whether the arm may be
    # armed (readiness.py: judge() and CHECK_TEXT)
    # version 2 del contrato: quien es el firmware, y si el brazo se puede
    # armar (readiness.py: judge() y CHECK_TEXT)
    _e("the arm's firmware is {}", "el firmware del brazo es {}"),
    _e("the arm's firmware is {}; this BARC speaks contract {}: it will not be armed",
       "el firmware del brazo es {}; este BARC habla el contrato {}: no se armara"),
    _e("the arm's firmware has not said who it is (no FirmwareInfo)",
       "el firmware del brazo no ha dicho quien es (sin FirmwareInfo)"),
    _e("the arm's firmware speaks contract {}, this BARC speaks {}: flash a matching "
       "firmware",
       "el firmware del brazo habla el contrato {}, este BARC habla el {}: graba un "
       "firmware que coincida"),
    _e("no status from the arm", "sin estado del brazo"),
    _e("arming checklist: {}", "lista de armado: {}"),
    _e("arming checklist: {}; {}", "lista de armado: {}; {}"),
    _e("the CAN bus to the encoders' node is down",
       "el bus CAN al nodo de los encoders esta caido"),
    _e("the encoders' node speaks another CAN protocol",
       "el nodo de los encoders habla otro protocolo CAN"),
    _e("an encoder is not reading", "un encoder no esta leyendo"),
    _e("the drivers are not in the state ordered",
       "los drivers no estan en el estado ordenado"),
    _e("the arm is tilted past its limit", "el brazo esta inclinado mas alla de su limite"),
    _e("the board's configuration is not valid: save it again",
       "la configuracion de la placa no es valida: guardala de nuevo"),
    _e("a stop is latched", "hay un paro enclavado"),

    # one encoder's zero (~/zero_joint, the GUI's Status > Joints > Set zero)
    # el cero de un encoder (~/zero_joint, Estado > Juntas > Fijar cero de la GUI)
    _e("J{} zero: the arm did not answer in {} s", "cero de J{}: el brazo no contesto en {} s"),
    # "J2 zero refused: ..." is spelled out: "{} refused: {}" has more fixed
    # text than "J{} zero {}" and would win.
    # "J2 zero refused: ..." va escrito entero: "{} refused: {}" tiene mas
    # texto fijo que "J{} zero {}" y ganaria.
    _e("J{} zero refused: {}", "cero de J{} rechazado: {}"),
    _e("J{} zero {}", "cero de J{}: {}"),
    _e("set and saved", "fijado y guardado"),
    _e("the arm is armed, disarm it first", "el brazo esta armado, desarmalo primero"),
    _e("that encoder is not reading", "ese encoder no esta leyendo"),
    _e("no such joint", "no existe esa junta"),
    _e("result {}", "resultado {}"),

    # each joint's control mode (~/set_control_mode, contract version 3, the
    # GUI's Status > Advanced > Control mode). "control mode refused: {}" has
    # more fixed text than "{} refused: {}" and wins; its reasons are spelled
    # out below or above (the firmware, the contract, armed).
    # el modo de control de cada junta (~/set_control_mode, version 3 del
    # contrato, Estado > Avanzado > Modo de control de la GUI). "control mode
    # refused: {}" tiene mas texto fijo que "{} refused: {}" y gana; sus
    # motivos van escritos abajo o arriba (el firmware, el contrato, armado).
    _e("control mode refused: {}", "modo de control rechazado: {}"),
    _e("control mode saved: {}", "modo de control guardado: {}"),
    _e("control mode: the arm did not answer in {} s",
       "modo de control: el brazo no contesto en {} s"),
    _e("every joint open loop", "todas las juntas en lazo abierto"),
    _e("every joint closed loop", "todas las juntas en lazo cerrado"),
    _e("closed loop {}; open loop {}", "lazo cerrado {}; lazo abierto {}"),
    _e("the arm has not reported its encoders yet",
       "el brazo aun no ha informado de sus encoders"),
    _e("the arm is moving: wait until it is still",
       "el brazo se esta moviendo: espera a que este quieto"),
    _e("the arm is moving", "el brazo se esta moviendo"),
    _e("every driver energised", "todos los drivers energizados"),
    # the stop stops the tool, it does not lock it (2026-12-01)
    # el paro detiene la herramienta, no la bloquea (2026-12-01)
    _e("'{}' stopped on '{}': the stop latched, each output did its on_estop",
       "'{}' detenida en '{}': el paro se enclavo, cada salida hizo su on_estop"),
    _e("the tool's node: {}", "el nodo de la herramienta: {}"),
    _e("the stop holds: each output did its on_estop; the tool can still be worked by "
       "hand from BARC",
       "el paro se mantiene: cada salida hizo su on_estop; la herramienta aun se puede "
       "manejar a mano desde BARC"),
    _e("every driver energised by hand, DISABLED: arm to work",
       "todos los drivers energizados a mano, DESARMADO: arma para trabajar"),
    _e("every driver energised by hand; DISABLED until the arm is armed again",
       "todos los drivers energizados a mano; DESARMADO hasta armar de nuevo el brazo"),
    _e("the arm is armed or moving, disarm it first",
       "el brazo esta armado o en movimiento, desarmalo primero"),
    _e("the board could not write its flash", "la placa no pudo escribir su flash"),

    # ----------------------------------------------------------------------
    # barc_translator
    # ----------------------------------------------------------------------
    _e("barc_translator ready; {} entries, languages: {}",
       "barc_translator listo; {} entradas, idiomas: {}"),
]


# The machine's vocabulary: the same in every language, on purpose.
#
# They are in the table although they do not change, and that is not
# redundant. Without an entry every "IDLE -> JOG" would count as an untranslated
# sentence and fill with noise the very list that says what IS missing. Here
# they say what they have to: recognised, and left as they are.
#
# El vocabulario de la maquina: igual en todos los idiomas, a proposito.
#
# Estan en la tabla aunque no cambien, y no sobran. Sin entrada, cada
# "IDLE -> JOG" contaria como una frase sin traducir y llenaria de ruido justo
# la lista que dice lo que SI falta. Aqui dicen lo que tienen que decir: se
# reconocen, y se dejan como estan.
MACHINE_WORDS = ("IDLE", "JOG", "MOVE", "ARRIVED", "UNREACHABLE", "AUTO", "ESTOP",
                 "ALARM", "TEACH", "NO_PORT", "DISCONNECTED", "TOOL_CHANGE")

for _word in MACHINE_WORDS:
    ENTRIES.append((_word, {"es": _word, "en": _word}))
    # "IDLE -> JOG", the change of mode as mode_manager logs it.
    # "IDLE -> JOG", el cambio de modo tal y como lo registra mode_manager.
    ENTRIES.append((_word + " -> {}", {"es": _word + " -> {}", "en": _word + " -> {}"}))
    # "JOG: jog", the mode and what keeps it busy.
    # "JOG: jog", el modo y lo que lo tiene ocupado.
    ENTRIES.append((_word + ": {}", {"es": _word + ": {}", "en": _word + ": {}"}))

# The nodes that send a heartbeat.
# Los nodos que envian latido.
BEATING_NODES = ("link_manager", "mode_manager", "motion_controller", "input_router",
                 "routine_manager", "tool_manager", "gamepad_driver", "barc_gui",
                 "barc_translator", "arm_control")

for _node in BEATING_NODES:
    # "link_manager: move_group closed, relaunching", the detail of the
    # watchdog's degraded-node alarm: the node's name and the detail it put in
    # its own heartbeat. The name stays; the detail is a sentence of that node,
    # already in this catalog, and is translated in its hole.
    # "link_manager: move_group closed, relaunching", el detalle de la alarma
    # de nodo degradado del watchdog: el nombre del nodo y el detalle que puso
    # en su propio latido. El nombre se queda; el detalle es una frase de ese
    # nodo, ya en este catalogo, y se traduce en su hueco.
    ENTRIES.append((_node + ": {}", {"es": _node + ": {}", "en": _node + ": {}"}))


def check():
    """Every entry has every language, the same holes in each, and plain ASCII.

    A hole too many in one language does not fail where it is written: it
    fails at substitution time, in that language, in front of whoever chose it.
    And the text here reaches every screen, so it keeps to the rule of the rest
    of the code: no accents, no enye.

    Cada entrada tiene todos los idiomas, los mismos huecos en cada uno, y solo
    ASCII.

    Un hueco de mas en un idioma no falla donde se escribe: falla al sustituir,
    en ese idioma, delante de quien lo eligio. Y el texto de aqui llega a todas
    las pantallas, asi que sigue la norma del resto del codigo: sin tildes ni
    enes.
    """
    problems = []
    seen = set()
    for key, texts in ENTRIES:
        if key in seen:
            problems.append(f"{key!r}: repeated entry")
        seen.add(key)
        missing = [lang for lang in LANGUAGES if lang not in texts]
        if missing:
            problems.append(f"{key!r}: missing {', '.join(missing)}")
            continue
        holes = key.count("{}")
        for lang, text in texts.items():
            if not text:
                problems.append(f"{key!r}: {lang} is empty")
            if text.count("{}") != holes:
                problems.append(f"{key!r}: {lang} has {text.count('{}')} holes "
                                f"and the key {holes}")
            if not text.isascii():
                problems.append(f"{key!r}: {lang} is not plain ASCII")
    return problems
