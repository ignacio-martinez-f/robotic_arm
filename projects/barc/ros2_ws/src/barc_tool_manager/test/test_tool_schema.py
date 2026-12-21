# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""tool_schema: the sheets the repo ships are right, and wrong ones say why.

Read against the repo's own tool_ports.yaml and example sheets, not copies:
a copy goes stale, and what has to stay right is what a new installation gets.
"""

import os

import pytest
import yaml

from barc_tool_manager import tool_schema as schema

CONFIG = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                      *([os.pardir] * 4), "config")
EXAMPLES = os.path.join(CONFIG, "tools")


@pytest.fixture(scope="module")
def ports():
    with open(os.path.join(CONFIG, "tool_ports.yaml"), encoding="utf-8") as fh:
        return schema.parse_ports(yaml.safe_load(fh))


def sheet(text):
    data, errors = schema.load_text(text)
    assert errors == []
    return data


def errors_of(text, ports, name="t"):
    return schema.validate(name, sheet(text), ports)


BASE = """
info: {description: x, supply_v: 5.0}
mount: {tcp_mm: [100, 0, 0], rpy_deg: [0, 0, 0], mass_kg: 0.1, com_mm: [10, 0, 0]}
"""
SERVO = """
  jaw: {port: output1, signal: servo, unit: mm, calibration: [[1000, 0], [2000, 40]],
        range: [0, 40], speed: 80}
"""


def test_the_shipped_examples_are_right(ports):
    names = [f for f in os.listdir(EXAMPLES) if f.endswith(".yaml")]
    assert "ar4_gripper.yaml" in names
    for f in names:
        with open(os.path.join(EXAMPLES, f), encoding="utf-8") as fh:
            assert errors_of(fh.read(), ports, f[:-5]) == [], f


def test_the_templates_are_right(ports):
    assert errors_of(schema.TEMPLATES["tool"], ports) == []
    text = (schema.TEMPLATES["tool"].replace("outputs:\n", "outputs:\n"
                                             + schema.TEMPLATES["output_servo"])
            .replace("inputs:\n", "inputs:\n" + schema.TEMPLATES["input_digital"])
            .replace("actions:\n", "actions:\n" + schema.TEMPLATES["action"]))
    assert errors_of(text, ports) == []


def test_ports_are_the_arms(ports):
    assert list(ports["outputs"]) == [f"output{i}" for i in range(1, 6)]
    assert list(ports["inputs"]) == [f"input{i}" for i in range(1, 6)]
    assert ports["payload_kg"] == pytest.approx(0.30)


def test_unknown_blocks_and_fields_are_errors(ports):
    errs = errors_of(BASE + "colour: red\n", ports)
    assert any("unknown block 'colour'" in e for e in errs)
    errs = errors_of(BASE.replace("mass_kg", "masa_kg"), ports)
    assert any("unknown field 'masa_kg'" in e for e in errs)


def test_a_port_the_arm_does_not_have(ports):
    errs = errors_of(BASE + "outputs:\n" + SERVO.replace("output1", "output9"), ports)
    assert any("'output9' is not one of the arm's outputs" in e for e in errs)


def test_one_channel_per_port(ports):
    text = BASE + "outputs:\n" + SERVO + SERVO.replace("jaw", "other")
    assert any("already used by 'jaw'" in e for e in errors_of(text, ports))


def test_a_pair_shares_its_frequency(ports):
    pwm = """
  pump: {port: output2, signal: pwm, freq_hz: 20000, unit: "%",
         calibration: [[0, 0], [100, 100]], range: [0, 100]}
"""
    errs = errors_of(BASE + "outputs:\n" + SERVO + pwm, ports)
    assert any("needs the same frequency" in e for e in errs)
    # Two servos on one pair is what a pair is for.
    two = SERVO + SERVO.replace("jaw", "jaw2").replace("output1", "output2")
    assert errors_of(BASE + "outputs:\n" + two, ports) == []


def test_measuring_inputs_only_where_the_board_can(ports):
    inp = """
  d: {port: input1, signal: pwm_in, unit: mm, calibration: [[0, 0], [100, 100]],
      range: [0, 100]}
"""
    errs = errors_of(BASE + "inputs:\n" + inp, ports)
    assert any("can only be read on input3, input5" in e for e in errs)
    assert errors_of(BASE + "inputs:\n" + inp.replace("input1", "input3"), ports) == []


def test_the_pulse_and_the_calibration_agree(ports):
    errs = errors_of(BASE + "outputs:\n" + SERVO.replace("1000", "300"), ports)
    assert any("raw value 300 is outside" in e for e in errs)
    errs = errors_of(BASE + "outputs:\n" + SERVO.replace("range: [0, 40]",
                                                          "range: [0, 60]"), ports)
    assert any("goes beyond what the calibration covers" in e for e in errs)


def test_too_heavy(ports):
    errs = errors_of(BASE.replace("0.1, com", "0.5, com"), ports)
    assert any("more than the arm can carry" in e for e in errs)


def test_actions_name_what_the_tool_has(ports):
    text = BASE + "outputs:\n" + SERVO + """
actions:
  a: {set: {jaw: 50}}
  b: {set: {claw: 1}}
  c: {until: {part: true}}
  d: {description: nothing}
  toggle: [a]
"""
    errs = errors_of(text, ports)
    assert any("jaw 50 is outside its range" in e for e in errs)
    assert any("'claw' is not one of the tool's outputs" in e for e in errs)
    assert any("'part' is not one of the tool's inputs" in e for e in errs)
    assert any("needs set, wait or until" in e for e in errs)
    assert any("must name two of the tool's actions" in e for e in errs)


def test_names_and_clashes(ports):
    assert any("letters, digits" in e for e in schema.validate("a b", sheet(BASE), ports))
    assert any("already in the library" in e
               for e in schema.validate("t", sheet(BASE), ports, others=["t"]))


def test_off_reads_as_off(ports):
    # YAML reads a bare `off` as false: for a servo it can only mean off.
    text = BASE + "outputs:\n" + SERVO.replace("speed: 80", "speed: 80, on_estop: off")
    assert errors_of(text, ports) == []
    assert schema.estop_value(False, "servo") == "off"


def test_calibration_both_ways():
    c = schema.Calibration([[1900, 0.0], [1050, 40.0]])      # mirrored
    assert c.to_raw(0.0) == pytest.approx(1900)
    assert c.to_raw(40.0) == pytest.approx(1050)
    assert c.to_physical(1475) == pytest.approx(20.0)
    assert c.to_physical(3000) == pytest.approx(0.0)          # held at the end
    three = schema.Calibration([[0, 0], [50, 10], [100, 40]])
    assert three.to_physical(75) == pytest.approx(25.0)


def test_the_old_library_migrates(ports):
    old = {"description": "AR4", "tcp_offset": [0.1, 0, 0], "tcp_rotation_rpy": [0, 0, 0],
           "mass": 0.076, "com_offset": 0.015,
           "actions": {"open": {"duration": 0.6}, "close": {"duration": 0.6}},
           "toggle": ["close", "open"]}
    assert schema.is_legacy(old)
    new = schema.migrate_legacy(old)
    assert new["mount"]["tcp_mm"] == [100.0, 0.0, 0.0]
    assert new["actions"]["open"] == {"wait": 0.6}
    assert new["actions"]["toggle"] == ["close", "open"]
    text = schema.dump(new)
    assert schema.validate("ar4", sheet(text), ports) == []
    assert sheet(text) == new


def test_saving_an_action_keeps_the_sheet(ports):
    with open(os.path.join(EXAMPLES, "ar4_gripper.yaml"), encoding="utf-8") as fh:
        text = fh.read()
    out, kept = schema.add_action(text, "screw", {"jaw": 8.0})
    assert kept
    assert text.split("actions:")[0] in out          # comments and blocks as they were
    data = sheet(out)
    assert data["actions"]["screw"] == {"set": {"jaw": 8.0}, "saved": True}
    assert list(data["actions"])[-2:] == ["toggle", "initial"]   # they stay last
    assert schema.validate("ar4_gripper", data, ports) == []


def test_if_texts(ports):
    # The operator writes `if` texts in their own language: the accents check
    # that non-ASCII text passes through YAML and if_text unchanged.
    text = BASE + "outputs:\n" + SERVO.replace(
        "speed: 80", "speed: 80,\n        if: {0: cerrada, 40: límite máximo}")
    assert errors_of(text, ports) == []
    ch = sheet(text)["outputs"]["jaw"]
    assert schema.if_text(ch, 40.0) == "límite máximo"
    assert schema.if_text(ch, 39.9) == "límite máximo"    # within the tolerance
    assert schema.if_text(ch, 20.0) == ""
    bad = BASE + "outputs:\n" + SERVO.replace("speed: 80", "speed: 80, if: {60: lejos}")
    assert any("60 is outside the channel's range" in e for e in errors_of(bad, ports))
    bad = BASE + "outputs:\n" + SERVO.replace("speed: 80", "speed: 80, if: {x: lejos}")
    assert any("is not a value of the channel" in e for e in errors_of(bad, ports))


def test_the_model_block_and_the_joints(ports):
    model = "model: {urdf: g/g.urdf, xyz_mm: [0, 0, 1], rpy_deg: [0, 0, 0]}\n"
    joint = SERVO.rstrip("}\n") + ",\n        joint: {name: g_jaw_1_joint, per_unit: 0.0005}}\n"
    assert errors_of(BASE + model + "outputs:" + joint, ports) == []
    # a joint needs a model to be a joint of
    assert any("needs the block model" in e
               for e in errors_of(BASE + "outputs:" + joint, ports))
    assert any("model.urdf" in e for e in errors_of(BASE + "model: {urdf: g.stl}\n", ports))
    assert any("model.urdf: is missing" in e for e in errors_of(BASE + "model: {}\n", ports))
    bad = joint.replace("per_unit: 0.0005", "per_unit: 0")
    assert any("cannot be 0" in e for e in errors_of(BASE + model + "outputs:" + bad, ports))
    # a field that belongs to the model block is refused with a pointer to it
    old = BASE.replace("com_mm: [10, 0, 0]}", "com_mm: [10, 0, 0], mesh: g.stl}")
    assert any("block model" in e for e in errors_of(old, ports))
    # dump keeps the block where it belongs
    text = schema.dump(sheet(BASE + model + "outputs:" + joint))
    assert text.index("mount:") < text.index("model:") < text.index("outputs:")


def test_action_arguments(ports):
    def acts(text):
        return BASE + "outputs:" + SERVO + "actions:\n" + text

    ok = acts("""  close_to: {arg: {unit: mm, range: [0, 30], default: 20}, set: {jaw: arg}}
  close_pct: {arg: {unit: "%", default: 70}, set: {jaw: arg}}
  open: {set: {jaw: 40}}
  toggle: [open, close_pct]
""")
    assert errors_of(ok, ports) == []
    data = sheet(ok)
    outs = data["outputs"]
    a = data["actions"]
    assert schema.action_arg(a["open"], outs) is None
    assert schema.action_arg(a["close_to"], outs) == {
        "unit": "mm", "lo": 0.0, "hi": 30.0, "default": 20.0, "percent": False}
    # the range of a % argument is 0-100; a mm one without range, the output's
    assert schema.action_arg(a["close_pct"], outs)["hi"] == 100.0
    no_range = {"arg": {"unit": "mm"}, "set": {"jaw": "arg"}}
    assert schema.action_arg(no_range, outs)["hi"] == 40.0
    # resolving: given, default, percent, out of range, none and no default
    assert schema.resolve_set(a["close_to"], outs, 12.5) == ({"jaw": 12.5}, "")
    assert schema.resolve_set(a["close_to"], outs) == ({"jaw": 20.0}, "")
    assert schema.resolve_set(a["close_pct"], outs, 50) == ({"jaw": 20.0}, "")
    assert schema.resolve_set(a["close_to"], outs, 35)[0] is None
    assert schema.resolve_set(no_range, outs)[0] is None
    assert schema.resolve_set(a["open"], outs, 99) == ({"jaw": 40}, "")

    def wrong(text, what):
        assert any(what in e for e in errors_of(acts(text), ports)), (text, what)

    wrong("  x: {set: {jaw: arg}}\n", "declares none")
    wrong("  x: {arg: {unit: mm}, set: {jaw: 10}}\n", "no output takes it")
    wrong("  x: {arg: {unit: deg}, set: {jaw: arg}}\n", "use its unit")
    wrong("  x: {arg: {unit: mm, range: [0, 50]}, set: {jaw: arg}}\n", "goes beyond")
    wrong("  x: {arg: {unit: mm, default: 45}, set: {jaw: arg}}\n", "is outside")
    wrong("  x: {arg: {unit: mm, step: 1}, set: {jaw: arg}}\n", "unknown field 'step'")
    wrong("  x: {arg: {unit: mm}, set: {jaw: arg}}\n  y: {set: {jaw: 0}}\n"
          "  toggle: [x, y]\n", "has no default")


def test_the_action_template_with_an_argument(ports):
    text = (schema.TEMPLATES["tool"].replace("outputs:\n", "outputs:\n"
                                             + schema.TEMPLATES["output_servo"])
            .replace("actions:\n", "actions:\n" + schema.TEMPLATES["action_arg"]))
    assert errors_of(text, ports) == []


def test_the_shipped_gripper_model():
    """The example ar4_gripper's model loads, and its jaw joint is the one its sheet drives."""
    from barc_utils.tool_model import ToolModel
    with open(os.path.join(EXAMPLES, "ar4_gripper.yaml"), encoding="utf-8") as fh:
        sheet = yaml.safe_load(fh)
    model = ToolModel(os.path.join(EXAMPLES, sheet["model"]["urdf"]))
    assert model.root == "ar4_gripper_base"
    assert model.movable() == [sheet["outputs"]["jaw"]["joint"]["name"]]
    assert os.path.isfile(os.path.join(EXAMPLES, "ar4_gripper", "README.md"))


def test_the_initial_action(ports):
    """`initial` names one of the actions, given no value: BARC does it alone."""
    good = BASE + "outputs:\n" + SERVO + """
actions:
  open: {set: {jaw: 40}}
  close: {set: {jaw: 0}}
  toggle: [close, open]
  initial: open
"""
    assert errors_of(good, ports) == []
    bad = good.replace("initial: open", "initial: wave")
    assert any("actions.initial" in e and "must name one of" in e
               for e in errors_of(bad, ports))
    needs = good.replace("open: {set: {jaw: 40}}", "open: {arg: {unit: mm}, set: {jaw: arg}}")
    assert any("actions.initial" in e and "has no default" in e
               for e in errors_of(needs.replace("  toggle: [close, open]\n", ""), ports))


def test_saving_an_action_keeps_toggle_and_initial_last(ports):
    with open(os.path.join(EXAMPLES, "ar4_gripper.yaml"), encoding="utf-8") as fh:
        text = fh.read()
    assert "initial: open" in text
    out, kept = schema.add_action(text, "screw", {"jaw": 8.0})
    assert kept
    assert list(sheet(out)["actions"])[-2:] == ["toggle", "initial"]
    data = sheet(text)
    data["actions"].pop("toggle")
    out, kept = schema.add_action(schema.dump(data), "screw", {"jaw": 8.0})
    assert list(sheet(out)["actions"])[-1] == "initial"


def test_saved_marks_an_action_added_later(ports):
    # `saved` is what Save as action writes; the GUI shows those below the
    # sheet's own. Only true or false.
    with open(os.path.join(EXAMPLES, "ar4_gripper.yaml"), encoding="utf-8") as fh:
        data = sheet(fh.read())
    assert data["actions"]["open_9"]["saved"] is True
    assert "saved" not in data["actions"]["open"]
    data["actions"]["open"]["saved"] = False
    assert schema.validate("ar4_gripper", data, ports) == []
    data["actions"]["open"]["saved"] = "yes"
    errors = schema.validate("ar4_gripper", data, ports)
    assert any("actions.open.saved" in str(e) for e in errors)


# A servo gripper calibrated by hand: 0 mm is the pulse it squeezes at, the
# rest measured opening (measured on the AR4 gripper, 2026-11-27).
CALIBRATED = """
  jaw: {port: output1, signal: servo, pulse_us: [500, 1166], unit: mm,
        calibration: [[500, 0.0], [611, 2.0], [722, 9.0], [1166, 27.7]],
        range: [0, 27.7], speed: 30}
"""


def test_then_and_squeeze_are_checked(ports):
    ok = BASE + "outputs:\n" + CALIBRATED + """actions:
  close: {set: {jaw: 0}, then: {jaw: 2.0}}
  grip:
    arg: {unit: mm, range: [2, 27.7], default: 20}
    set: {jaw: arg}
    squeeze_us: {jaw: -166}
"""
    assert errors_of(ok, ports) == []
    bad = BASE + "outputs:\n" + CALIBRATED + """actions:
  a: {then: {jaw: 2.0}, wait: 1}
  b: {set: {jaw: 2}, then: {jaw: 40}}
  c: {set: {jaw: 2}, squeeze_us: {claw: -100}}
  d: {wait: 1, squeeze_us: {jaw: -100}}
  e: {set: {jaw: 2}, squeeze_us: {jaw: 0}}
  f: {set: {jaw: 2}, then: {jaw: arg}}
"""
    errs = errors_of(bad, ports)
    for where in ("actions.a.then", "actions.b.then", "actions.c.squeeze_us",
                  "actions.d.squeeze_us", "actions.e.squeeze_us", "actions.f.then"):
        assert any(e.startswith(where) for e in errs), (where, errs)


def test_the_steps_of_an_action():
    outs = {"jaw": {"range": [0, 27.7]}}
    close = {"set": {"jaw": 0}, "then": {"jaw": 2.0}}
    grip = {"arg": {"unit": "mm", "default": 20}, "set": {"jaw": "arg"},
            "squeeze_us": {"jaw": -166}}
    late = {"arg": {"unit": "mm", "default": 5}, "set": {"jaw": 0}, "then": {"jaw": "arg"}}
    assert schema.resolve_steps(close, outs) == ([{"jaw": 0}, {"jaw": 2.0}], "")
    assert schema.resolve_steps(grip, outs, 24) == ([{"jaw": 24.0}], "")
    # the argument may go in then; its range is the outputs' there too
    assert schema.resolve_steps(late, outs, 9) == ([{"jaw": 0}, {"jaw": 9.0}], "")
    assert schema.resolve_steps(late, outs, 30)[0] is None
    # resolve_set keeps saying the first one
    assert schema.resolve_set(close, outs) == ({"jaw": 0}, "")


def test_the_squeeze_moves_the_pulse_and_stops_at_its_end():
    ch = yaml.safe_load("x:" + CALIBRATED)["x"]["jaw"]
    # the pulse of 24 mm, 166 us less
    got = schema.squeezed(ch, 24.0, -166)
    cal = schema.Calibration(ch["calibration"])
    assert abs(cal.to_raw(got) - (cal.to_raw(24.0) - 166)) < 1e-6
    # a thin part: the push stops at 500 us, the end of pulse_us (0 mm here)
    assert schema.squeezed(ch, 5.0, -166) == 0.0
    # and opening past pulse_us is cut too
    assert schema.squeezed(ch, 27.0, +500) == 27.7
