# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""The catalog is consistent, and a text comes out whole in the other language.

check() is what keeps a hole missing in one language from failing in front of
the operator; the translations below pin the matching rules the node relies
on: anchored patterns, the most specific first, and a nested sentence
translated inside its hole.
"""

from barc_translator.catalog import check, ENTRIES, FIRMWARE_ENTRIES
from barc_translator.matcher import Translator


def test_catalog_is_consistent():
    problems = check()
    assert not problems, "\n".join(problems)


def test_matching():
    tr = Translator()
    # Exact entry.
    assert tr("goal reached", "es") == ("meta alcanzada", True)
    # English asked, English back.
    assert tr("goal reached", "en") == ("goal reached", True)
    # The longer pattern wins.
    assert tr("routine 'demo' started, cycling", "es") == ("rutina 'demo' lanzada en ciclo", True)
    assert tr("routine 'demo' started", "es") == ("rutina 'demo' lanzada", True)
    # A catalog sentence inside a hole is translated too; a name is not.
    assert tr("connecting over SIM: waiting for /clock", "es") == (
        "conectando por SIM: esperando /clock", True)
    # Machine vocabulary is recognised and left alone.
    assert tr("IDLE -> JOG", "es") == ("IDLE -> JOG", True)
    # The watchdog's degraded-node alarm: the node's name stays, its detail is
    # translated.
    assert tr("link_manager: move_group closed, relaunching", "es") == (
        "link_manager: move_group se cerro, relanzando", True)
    # Unknown text goes back as it came, marked unknown.
    assert tr("something no node says", "es") == ("something no node says", False)


def test_refusal():
    tr = Translator()
    # input_router and gamepad_driver log a refusal as "<action> refused:
    # <reason>"; the reason is a sentence of its own node and is translated in
    # its hole.
    assert tr("clear_alarm refused: no alarm to clear", "es") == (
        "clear_alarm rechazado: no hay alarma que borrar", True)
    assert tr("rearm refused: no link to the arm: cannot rearm", "es") == (
        "rearm rechazado: sin enlace con el brazo: no se puede rearmar", True)
    # Without a reason.
    assert tr("clear_alarm: refused", "es") == ("clear_alarm: rechazado", True)


def test_motion_refusals():
    tr = Translator()
    # A motion refused at the door, framed by the caller.
    assert tr("jog refused: no port is open: choose one and open it first", "es") == (
        "jog rechazado: no hay puerto abierto: elige uno y abrelo primero", True)
    assert tr("goto refused: the arm has just arrived: wait until it is IDLE again",
              "es") == ("goto rechazado: el brazo acaba de llegar: espera a que vuelva "
                        "a IDLE", True)
    # motion_controller: a step it could not make, with the mode's reason nested.
    assert tr("jog refused: jog not allowed in the current mode", "es") == (
        "jog rechazado: jog no se permite en el modo actual", True)
    # The wrist nearly straight: why, and the two ways out.
    assert tr("jog refused: the wrist is nearly straight (joint_5 at 5 degrees) and a "
              "step of 15 mm would turn joint_6 38 degrees, where this step allows 29; "
              "try a shorter step, or move joint_5 further from zero with a joint jog "
              "first", "es") == (
        "jog rechazado: la muneca esta casi recta (joint_5 a 5 grados) y un paso de "
        "15 mm giraria joint_6 38 grados, cuando este paso admite 29; prueba un paso "
        "mas corto, o saca mas joint_5 de cero con un jog articular antes", True)


def test_arm_stop():
    tr = Translator()
    # The goal's result framed by arm_control, the reason nested in its hole,
    # and the source nested in the reason's.
    assert tr("trajectory aborted: the arm is stopped (host stop)", "es") == (
        "trayectoria abortada: el brazo esta parado (paro del host)", True)
    assert tr("trajectory refused: the arm is stopped: rearm first", "es") == (
        "trayectoria rechazada: el brazo esta parado: rearma primero", True)
    assert tr("arm_control: the arm is stopped (physical button and host stop)",
              "es") == ("arm_control: el brazo esta parado (boton fisico y paro "
                        "del host)", True)
    assert tr("STOP sent to the arm over USB", "es") == (
        "PARO enviado al brazo por USB", True)


def test_pad_detection():
    tr = Translator()
    # gamepad_driver says which pad it found, and when one goes quiet.
    assert tr("pad 'Xbox Wireless Controller', xbox_bt layout", "es") == (
        "mando 'Xbox Wireless Controller', tabla xbox_bt", True)
    assert tr("unknown pad 'Some Pad' (0003:1234:abcd); read with the glap layout",
              "es") == ("mando desconocido 'Some Pad' (0003:1234:abcd); se lee con la "
                        "tabla glap", True)
    assert tr("the pad went quiet: jog stopped and pad disarmed", "es") == (
        "el mando dejo de responder: jog detenido y mando desarmado", True)


def test_arm_readiness():
    tr = Translator()
    # mode_manager refusing the arming with arm_control's reason, and the same
    # refusal framed by input_router ("enable" is a word of the catalog too):
    # the checklist still comes out whole.
    assert tr("the arm cannot be armed: arming checklist: an encoder is not reading",
              "es") == ("el brazo no se puede armar: lista de armado: un encoder no "
                        "esta leyendo", True)
    assert tr("enable refused: the arm cannot be armed: arming checklist: a stop is "
              "latched; the arm is tilted past its limit", "es") == (
        "armar rechazado: el brazo no se puede armar: lista de armado: hay un paro "
        "enclavado; el brazo esta inclinado mas alla de su limite", True)
    assert tr("the arm cannot be armed: the arm's firmware speaks contract 2, this BARC "
              "speaks 3: flash a matching firmware", "es") == (
        "el brazo no se puede armar: el firmware del brazo habla el contrato 2, este "
        "BARC habla el 3: graba un firmware que coincida", True)
    # One driver by hand, and one encoder's zero.
    assert tr("J3 de-energised", "es") == ("J3 desenergizado", True)
    assert tr("J3 energised", "es") == ("J3 energizado", True)
    assert tr("every driver de-energised by hand, DISABLED: arm to work", "es") == (
        "todos los drivers desenergizados a mano, DESARMADO: arma para trabajar", True)
    assert tr("every driver energised by hand, DISABLED: arm to work", "es") == (
        "todos los drivers energizados a mano, DESARMADO: arma para trabajar", True)
    assert tr("J2 zero refused: the arm is moving", "es") == (
        "cero de J2 rechazado: el brazo se esta moviendo", True)
    assert tr("J3 de-energised by hand, DISABLED: arm to work", "es") == (
        "J3 desenergizado a mano, DESARMADO: arma para trabajar", True)
    assert tr("stop released, DISABLED: rearm to work", "es") == (
        "paro liberado, DESARMADO: rearma para trabajar", True)
    assert tr("J2 zero set and saved", "es") == ("cero de J2: fijado y guardado", True)
    assert tr("J2 zero refused: the arm is armed, disarm it first", "es") == (
        "cero de J2 rechazado: el brazo esta armado, desarmalo primero", True)
    assert tr("J5 zero refused: the CAN bus to the encoders' node is down", "es") == (
        "cero de J5 rechazado: el bus CAN al nodo de los encoders esta caido", True)
    assert tr("J2 zero: the arm did not answer in 3 s", "es") == (
        "cero de J2: el brazo no contesto en 3 s", True)
    # Each joint's control mode (contract 3).
    assert tr("control mode saved: closed loop J1, J2, J3, J5; open loop J4, J6", "es") == (
        "modo de control guardado: lazo cerrado J1, J2, J3, J5; lazo abierto J4, J6", True)
    assert tr("control mode saved: every joint open loop", "es") == (
        "modo de control guardado: todas las juntas en lazo abierto", True)
    assert tr("control mode refused: the arm is armed, disarm it first", "es") == (
        "modo de control rechazado: el brazo esta armado, desarmalo primero", True)
    assert tr("control mode refused: the arm is moving", "es") == (
        "modo de control rechazado: el brazo se esta moviendo", True)
    assert tr("control mode refused: the arm's firmware speaks contract 2, this BARC "
              "speaks 3: flash a matching firmware", "es") == (
        "modo de control rechazado: el firmware del brazo habla el contrato 2, este "
        "BARC habla el 3: graba un firmware que coincida", True)
    assert tr("control mode: the arm did not answer in 3 s", "es") == (
        "modo de control: el brazo no contesto en 3 s", True)


def test_base_correction_nested():
    tr = Translator()
    # The arm's base correction ignored: the reason, itself an entry of
    # another table, is translated inside the hole.
    assert tr("base correction in /d/base_correction.yaml ignored, the arm model "
              "stays the CAD's: 'x_mm' is not a number", "es") == (
        "correccion de la base en /d/base_correction.yaml ignorada, el modelo del "
        "brazo queda el del CAD: 'x_mm' no es un numero", True)



def _sample(key):
    """A text the key's pattern matches: each hole holds a number."""
    return key.replace("{}", "3")


def test_firmware_patterns_first():
    tr = Translator()
    firmware = {key for key, _ in FIRMWARE_ENTRIES}
    # Every pattern of a firmware table is tried before any other pattern
    # (the compiled patterns keep the very dicts of their entries).
    own = {id(texts) for _, texts in FIRMWARE_ENTRIES}
    ranks = [id(texts) not in own for _, texts in tr._patterns]
    assert ranks == sorted(ranks)
    # So a firmware line gets its own entry, never a node's general one such
    # as "{} refused: {}" (link_manager), which also matches it.
    assert tr("node: J3 zero refused: unknown reason", "es") == (
        "nodo: cero de J3 rechazado: razon desconocida", True)
    assert tr("node: tool T2 outputs refused (link down or no configuration)", "es") == (
        "nodo: salidas de T2 rechazadas (enlace caido o sin configuracion)", True)
    for key, texts in FIRMWARE_ENTRIES:
        assert tr(_sample(key), "es") == (_sample(texts["es"]), True), key
    # And the order takes nothing from the other tables: no firmware pattern
    # matches a line of another node.
    patterns = [rx for rx, _ in tr._patterns[:sum(not r for r in ranks)]]
    for key, _ in ENTRIES:
        if key not in firmware:
            assert not any(rx.match(_sample(key)) for rx in patterns), key


def test_tool_reload():
    tr = Translator()
    # link_manager relaunching the planner for the fitted tool, as connected.py
    # builds it: the detail is motion_controller's sentence, translated in its
    # hole, and the simulator's variant adds the respawned arm.
    detail = ("the planner's TCP is (0.0, 0.0, 120.5) mm from the flange and the "
              "tool's (0.0, 0.0, 170.5) mm")
    assert tr(f"the planner has another tool ({detail}); relaunching move_group with "
              "the fitted one, and the simulated arm with it", "es") == (
        "el planificador tiene otra herramienta (el TCP del planificador esta a "
        "(0.0, 0.0, 120.5) mm de la brida y el de la herramienta a (0.0, 0.0, 170.5) "
        "mm); relanzando move_group con la montada, y el brazo simulado con ella", True)
    assert tr(f"the planner has another tool ({detail}); relaunching move_group with "
              "the fitted one", "es")[1]
