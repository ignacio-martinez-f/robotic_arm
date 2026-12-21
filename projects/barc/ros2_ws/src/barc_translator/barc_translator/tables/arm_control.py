# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""The texts of arm_control, in each language.

The key of each entry is the English text the node writes, exactly as it
writes it, with `{}` where it drops a value in; `_e` builds the entry with its
Spanish. The catalog joins this table with the others (catalog.py).
"""

from barc_translator.tables.entry import _e

ENTRIES = [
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
    _e("J{} zero: the arm did not answer in {} s", "cero de J{}: el brazo no contesto en {} s"),
    # "J2 zero refused: ..." is spelled out: "{} refused: {}" has more fixed
    # text than "J{} zero {}" and would win.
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
    # the stop stops the tool, it does not lock it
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
]
