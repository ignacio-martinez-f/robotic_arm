# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""The texts of system_watchdog, in each language.

The key of each entry is the English text the node writes, exactly as it
writes it, with `{}` where it drops a value in; `_e` builds the entry with its
Spanish. The catalog joins this table with the others (catalog.py).
"""

from barc_translator.tables.entry import _e

ENTRIES = [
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
]
