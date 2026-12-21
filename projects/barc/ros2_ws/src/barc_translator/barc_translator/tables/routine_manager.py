# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""The texts of routine_manager, in each language.

The key of each entry is the English text the node writes, exactly as it
writes it, with `{}` where it drops a value in; `_e` builds the entry with its
Spanish. The catalog joins this table with the others (catalog.py).
"""

from barc_translator.tables.entry import _e

ENTRIES = [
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
    _e("'{}': {}", "'{}': {}"),
    _e("'{}' updated at index {} in '{}'", "'{}' actualizado en el indice {} de '{}'"),
    _e("'{}' appended at index {} in '{}'", "'{}' anadido en el indice {} de '{}'"),
    _e("'{}' inserted at index {} in '{}'", "'{}' insertado en el indice {} de '{}'"),
    _e("no point '{}' in '{}'", "no hay ningun punto '{}' en '{}'"),
    _e("point '{}' deleted", "punto '{}' borrado"),
    _e("point '{}' updated", "punto '{}' actualizado"),
    _e("point '{}' moved to {}", "punto '{}' movido a {}"),
    _e("point renamed to '{}'", "punto renombrado a '{}'"),
]
