# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""The texts of gamepad_driver, in each language.

The key of each entry is the English text the node writes, exactly as it
writes it, with `{}` where it drops a value in; `_e` builds the entry with its
Spanish. The catalog joins this table with the others (catalog.py).
"""

from barc_translator.tables.entry import _e

ENTRIES = [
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
]
