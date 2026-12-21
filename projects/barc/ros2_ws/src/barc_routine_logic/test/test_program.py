# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""The compiler: a routine file into the flat list of steps that runs."""

import yaml

from barc_routine_logic import expr as E
from barc_routine_logic import fields as F
from barc_routine_logic.program import compile_routine, forbidden_pub, uses_logic

JOINTS = [f"joint_{i}" for i in range(1, 7)]
HOME = [0.0, 0.0, -0.14, 0.0, 0.14, 0.0]


def build(text):
    return compile_routine(yaml.safe_load(text), JOINTS, HOME)


def reasons(c):
    return c.header_problems + [r for _, r in c.step_problems]


EXAMPLE = """
name: t
signals:
  deadman: {sub: /pendant/deadman, type: std_msgs/msg/Bool, stale: 0.3}
  front:   {sub: /lidar/front, type: sensor_msgs/msg/LaserScan, field: "ranges[0]"}
  seen:    {sub: /vision/label, type: std_msgs/msg/String}
  status:  {pub: /cell/status, type: std_msgs/msg/String}
  lamp:    {pub: /cell/lamp, type: std_msgs/msg/Bool}
  fan:     {pub: /cell/fan, type: std_msgs/msg/Float32}
  where:   {pub: /cell/where, type: geometry_msgs/msg/PoseStamped}
variables: {count: 0, touched: false, note: ""}
points:
  - wait_until: deadman
    timeout: 10
    on_timeout:
      - publish: {status: "nobody holds the dead-man"}
      - end
  - name: above
    position: {x: 0.3, y: 0.0, z: 0.2}
  - set: {count: count + 1, touched: true, note: "first"}
  - set: {note: {expr: "'n=' + str(count)"}}
  - publish: {status: "touched", lamp: true, fan: "count / 10"}
  - read_pose: here
  - publish: {where: here}
  - action: close
    wait: true
  - wait: 1.5
  - home
  - fail: "no contact"
"""


def test_the_example_compiles():
    """The example routine compiles with no problem into the expected steps."""
    c = build(EXAMPLE)
    assert reasons(c) == []
    ops = [(s["kind"], s["op"]) for s in c.steps]
    assert ops == [
        ("logic", "WAIT_UNTIL"), ("logic", "JUMP"),
        ("logic", "PUBLISH"), ("logic", "END"),
        ("move", ""), ("logic", "SET"), ("logic", "SET"), ("logic", "PUBLISH"),
        ("logic", "READ_POSE"), ("logic", "PUBLISH"), ("tool", ""), ("logic", "WAIT"),
        ("move", ""), ("logic", "FAIL")]
    wu, jump = c.steps[0], c.steps[1]
    assert wu["has_timeout"] and wu["seconds"] == 10.0
    assert wu["jump_to"] == 2                      # into on_timeout
    assert jump["jump_to"] == 4                    # over it
    assert c.steps[2]["depth"] == 1
    assert not c.one_to_one
    # Literal text for a string target; expressions for the rest.
    assert c.steps[5]["exprs"] == ["count + 1", "true", '"first"']
    assert c.steps[6]["exprs"] == ["'n=' + str(count)"]
    assert c.steps[7]["names"] == ["status", "lamp", "fan"]
    assert c.steps[12]["src"]["joint_positions"] == HOME
    assert c.steps[13]["text"] == "no contact"
    types = {s["name"]: s["value_type"] for s in c.signals}
    assert types == {"deadman": E.BOOL, "front": E.NUM, "seen": E.STR, "status": E.STR,
                     "lamp": E.BOOL, "fan": E.NUM, "where": E.POSE}
    assert {v["name"]: v["type"] for v in c.variables} == {
        "count": E.NUM, "touched": E.BOOL, "note": E.STR, "here": E.POSE}


def test_flat_routines_stay_one_to_one():
    c = build("points: [{wait: 1}, {name: a, position: {x: 0.3}}, end]")
    assert reasons(c) == [] and c.one_to_one and len(c.steps) == 3


def test_header_problems():
    """Each bad `signals:`/`variables:` entry is reported as a header problem."""
    c = build("""
signals:
  If: {sub: /a, type: std_msgs/msg/Bool}
  a: {sub: /a, pub: /b, type: std_msgs/msg/Bool}
  b: {sub: a, type: std_msgs/msg/Bool}
  c: {sub: /c, type: nope/msg/Nope}
  d: {sub: /d, type: sensor_msgs/msg/LaserScan}
  e: {sub: /e, type: sensor_msgs/msg/LaserScan, field: ranges}
  f: {sub: /f, type: std_msgs/msg/Bool, qos: fast}
  g: {pub: /g, type: barc_interfaces/msg/SystemState, field: mode}
  h: {pub: /estop_button, type: std_msgs/msg/Bool}
  i: {pub: /i, type: std_msgs/msg/Bool, stale: 1}
  if: {sub: /x, type: std_msgs/msg/Bool}
variables: {k: [1, 2], ok: 1}
watch: []
points: []
""")
    text = "\n".join(reasons(c))
    for why in ["'If': a name is lowercase", "one of the two", "'a' is not a topic",
                "not installed", "needs 'field'", "is a list", "qos 'fast'",
                "BARC's own messages", "one of BARC's own topics", "for signals it reads",
                "'if' is a reserved word", "variable 'k'"]:
        assert why in text, why


def test_step_problems():
    """Each bad step is reported with its reason."""
    c = build("""
signals:
  deadman: {sub: /d, type: std_msgs/msg/Bool}
  lamp: {pub: /l, type: std_msgs/msg/Bool}
variables: {count: 0}
points:
  - wait_until: count + 1
  - wait_until: lamp
  - wait: -1
  - wait: "count"
  - set: {deadman: true}
  - set: {count: "yes"}
  - set: {nobody: 1}
  - publish: {deadman: true}
  - publish: {lamp: 3}
  - fail: ""
  - if: deadman
    then: [end]
  - name: p
    position: {x: "0.1 + 0.2"}
  - name: q
    position: {x: 0.1}
    stop_when: deadman
  - pause
  - wait_until: deadman
    on_timeout: [end]
  - {wait: 1, set: {count: 1}}
  - {wait: 1, colour: red}
""")
    text = "\n".join(reasons(c))
    for why in ["a boolean is needed", "'lamp' is a signal the routine writes",
                "'wait' is -1: it goes from 0", "'deadman' is a signal it reads",
                "'yes' is not a signal",
                "'nobody' is not a variable", "not one it writes", "it is a boolean, given a number",
                "takes the reason", "needs a 'timeout'",
                "one step does one thing", "unknown key(s) here: colour"]:
        assert why in text, why
    # Nothing is refused with a stage number.
    assert "stage" not in text
    assert c.steps[3]["exprs"] == ["count"]


def test_uses_logic():
    assert not uses_logic({"points": [{"name": "a", "position": {"x": 1}},
                                      {"action": "close", "wait": True}]})
    assert uses_logic({"points": ["end"]})
    assert uses_logic({"points": [{"wait": 2}]})
    assert uses_logic({"signals": {}, "points": []})


def test_forbidden_pub():
    assert forbidden_pub("/cell/lamp", "std_msgs/msg/Bool") == ""
    assert forbidden_pub("/barcode", "std_msgs/msg/String") == ""
    assert forbidden_pub("/arm_drives", "std_msgs/msg/Bool")
    assert forbidden_pub("/x", "arm_interfaces/msg/Drives")


def test_fields_read_and_build():
    """A field path reads out of a message and builds into a new one."""
    from sensor_msgs.msg import LaserScan
    from std_msgs.msg import Float32
    assert F.field_type(LaserScan, "ranges[0]") == E.NUM
    assert F.field_type(LaserScan, "header.frame_id") == E.STR
    msg = LaserScan(ranges=[1.5, 2.0])
    assert F.extract(msg, "ranges[1]") == 2.0
    assert F.extract(msg, "ranges[5]") is E.UNKNOWN
    built = F.build(Float32, "data", 0.25)
    assert abs(built.data - 0.25) < 1e-6
    scan = F.build(LaserScan, "ranges[2]", 3.0)
    assert list(scan.ranges)[2] == 3.0


def test_poses_round_trip():
    """A pose written into a message and read back gives the same numbers."""
    from geometry_msgs.msg import PoseStamped
    pose = {"x": 0.3, "y": -0.1, "z": 0.2, "roll": 10.0, "pitch": 20.0, "yaw": 30.0}
    msg = F.pose_msg(PoseStamped, "geometry_msgs/msg/PoseStamped", pose, JOINTS)
    back = F.pose_of(msg, "geometry_msgs/msg/PoseStamped", JOINTS, 1.0)
    for k, v in pose.items():
        assert abs(back[k] - v) < 1e-9, k
    from sensor_msgs.msg import JointState
    js = JointState(name=["joint_2", "joint_1"], position=[0.2, 0.1])
    p = F.pose_of(js, "sensor_msgs/msg/JointState", JOINTS, 0.0)
    assert p["j1"] == 0.1 and p["j2"] == 0.2 and p["j3"] is None


def ops(c):
    return [s["op"] or s["kind"] for s in c.steps]


def test_if_and_while_become_jumps():
    """`if`, `while`, `break` and `continue` compile to the expected jumps."""
    c = build("""
signals:
  ready: {sub: /r, type: std_msgs/msg/Bool}
variables: {n: 0}
points:
  - if: ready
    then:
      - set: {n: 1}
    else:
      - if: n > 3
        then: [end]
  - while: n < 5
    max_passes: 20
    do:
      - set: {n: n + 1}
      - if: n == 2
        then: [continue]
      - if: n == 4
        then: [break]
  - wait: 1
""")
    assert reasons(c) == []
    assert ops(c) == ["BRANCH", "SET", "JUMP", "BRANCH", "END",
                      "LOOP", "SET", "BRANCH", "JUMP", "BRANCH", "JUMP", "JUMP", "WAIT"]
    st = c.steps
    assert st[0]["jump_to"] == 3 and st[2]["jump_to"] == 5      # else / over it
    assert st[3]["jump_to"] == 5                                # inner if, no else
    assert st[5]["jump_to"] == 12 and st[5]["exprs"] == ["20.0"]
    assert st[8]["jump_to"] == 5                                # continue: the head
    assert st[10]["jump_to"] == 12                              # break: after
    assert st[11]["jump_to"] == 5                               # again
    assert st[1]["depth"] == 1 and st[4]["depth"] == 2
    assert not c.one_to_one


def test_subroutines():
    """Subroutines compile to an entry, a RETURN and CALLs that jump to it."""
    c = build("""
signals:
  probe: {sub: /p, type: std_msgs/msg/Bool}
variables: {z1: 0.0, label: ""}
subroutines:
  touch_at:
    params: {x: 0.0, y: 0.0}
    locals: {k: 0}
    returns: number
    steps:
      - name: above
        position: {x: x, y: y, z: 0.2}
      - call: say
        args: {text: "touching"}
      - return: tcp.z + k
  say:
    params: {text: ""}
    steps:
      - set: {label: text}
points:
  - call: touch_at
    args: {x: 0.3}
    result: z1
  - call: say
""")
    assert reasons(c) == []
    assert ops(c) == ["CALL", "CALL", "JUMP", "move", "CALL", "RETURN", "RETURN",
                      "SET", "RETURN"]
    st = c.steps
    assert st[0]["jump_to"] == 3 and st[0]["text"] == "z1"
    assert st[0]["names"] == ["x"] and st[0]["exprs"] == ["0.3"]
    assert st[1]["jump_to"] == 7 and st[4]["jump_to"] == 7
    assert st[2]["jump_to"] == len(st)                          # the end of the lap
    assert st[4]["exprs"] == ['"touching"']                     # a string param: literal
    assert st[3]["scope"] == "touch_at" and st[7]["scope"] == "say"
    assert st[0]["scope"] == ""
    assert st[3]["names"] == ["position.x", "position.y"]
    scoped = {(v["scope"], v["name"]): v["param"] for v in c.variables if v["scope"]}
    assert scoped == {("touch_at", "x"): True, ("touch_at", "y"): True,
                      ("touch_at", "k"): False, ("say", "text"): True}


def test_subroutine_problems():
    """Bad subroutines, calls and returns are reported."""
    c = build("""
variables: {s: "", n: 0}
subroutines:
  a:
    steps: [{call: b}]
  b:
    steps: [{call: a}]
  f:
    params: {v: 0}
    returns: number
    steps:
      - return
      - break
  g:
    steps:
      - return: 3
  h:
    returns: thing
    steps: []
points:
  - call: f
    args: {w: 1}
  - call: f
    result: s
  - call: g
    result: n
  - call: nobody
  - return
  - continue
""")
    text = "\n".join(reasons(c))
    for why in ["calls itself (a > b > a)", "'returns' is one of",
                "'f' returns a number: say which", "only inside a 'while' of the same",
                "'g' returns nothing", "'f' has no parameter 'w' (it has v)",
                "'s' is a string, 'f' returns a number", "'g' returns nothing: no 'result'",
                "there is no subroutine 'nobody'", "'return' is only inside a subroutine",
                "'continue' is only inside a 'while'"]:
        assert why in text, why


def test_computed_points_and_move_by():
    """Computed points and `move_by` keep their expressions in names/exprs."""
    c = build("""
variables: {row: 0, x0: 0.25}
points:
  - read_pose: hit
  - name: slot
    position: {x: "x0 + row * 40 / 1000", y: 0.1, z: 0.2}
    velocity_scaling: "0.1 * 2"
  - name: back
    at: hit
    motion: LIN
  - move_by: {z: 0.005, yaw: "row * 10"}
    frame: tool
    velocity_scaling: 0.05
  - wait_until: true
    timeout: "row + 2"
""")
    assert reasons(c) == []
    slot, back, mb, wu = c.steps[1], c.steps[2], c.steps[3], c.steps[4]
    assert slot["names"] == ["velocity_scaling", "position.x"]
    assert slot["src"]["position"] == {"x": 0.0, "y": 0.1, "z": 0.2}
    assert slot["src"]["velocity_scaling"] == 0.0
    assert back["names"] == ["at"] and back["exprs"] == ["hit"]
    assert back["src"]["position"] == {"x": 0.0, "y": 0.0, "z": 0.0} and "at" not in back["src"]
    assert mb["op"] == "MOVE_BY" and mb["text"] == "tool" and mb["motion"] == "LIN"
    assert mb["names"] == ["z", "yaw", "velocity_scaling"]
    assert mb["exprs"] == ["0.005", "row * 10", "0.05"]
    assert wu["has_timeout"] and wu["exprs"] == ["row + 2"]
    assert c.one_to_one
    assert uses_logic({"points": [{"name": "a", "position": {"x": "0.1 + 0.2"}}]})
    assert uses_logic({"points": [{"name": "a", "at": "p"}]})


def test_computed_problems():
    """Bad computed points and `move_by` are reported."""
    c = build("""
variables: {s: "x", n: 0}
points:
  - read_pose: hit
  - name: a
    at: hit
    position: {x: 0.1}
  - name: b
    position: {x: "s"}
  - name: c
    at: n
  - move_by: {w: 1}
  - move_by: {z: 0.01}
    frame: world
  - move_by: {z: 0.01}
    motion: CIRC
  - move_by: {z: 0.01}
    velocity_scaling: 2
  - move_by: {z: 0.01}
    stop_when: true
  - while: true
    max_passes: 2.5
    do: []
  - name: d
    joint_positions: [0, "n", 0, 0, 0, 0]
""")
    text = "\n".join(reasons(c))
    for why in ["'at' gives the whole pose: not with position", "'position.x': 's' is a string",
                "'at': 'n' is a number", "takes x, y, z, roll, pitch, yaw, not w",
                "'frame' is base or tool", "'motion' is LIN or PTP",
                "'velocity_scaling' is 2: it goes above 0 up to 1",
                "'max_passes' is a whole number",
                "computed joints are not in the language"]:
        assert why in text, why


def test_watches_and_guarded_moves():
    """The `watch:` header and the guards of a move compile as described."""
    c = build("""
signals:
  probe: {sub: /p, type: std_msgs/msg/Bool}
  deadman: {sub: /d, type: std_msgs/msg/Bool}
  door: {sub: /door, type: std_msgs/msg/Bool}
  status: {pub: /s, type: std_msgs/msg/String}
watch:
  - when: not deadman
    do: [pause]
    resume_when: deadman
  - when: door
    do: [stop]
  - when: probe and not hit.hit
    do:
      - publish: {status: "touched"}
      - move_by: {z: 0.01}
    then: resume
points:
  - name: down
    position: {x: 0.3, y: 0.0, z: 0.1}
    stop_when: probe
    capture: hit
  - move_by: {z: -0.02}
    stop_when: probe
    capture: hit2
  - pause
  - if: hit.hit and hit2.hit
    then: [end]
""")
    assert reasons(c) == []
    assert [w["action"] for w in c.watches] == ["pause", "stop", "steps"]
    pause, stop, steps = c.watches
    assert pause["resume_when"] == "deadman" and not pause["resume"]
    assert steps["resume"] and steps["when"] == "probe and not hit.hit"
    st = c.steps
    assert st[0]["stop_when"] == "probe" and st[0]["capture"] == "hit"
    assert "stop_when" not in st[0]["src"] and "capture" not in st[0]["src"]
    assert st[1]["op"] == "MOVE_BY" and st[1]["capture"] == "hit2"
    assert st[2]["op"] == "PAUSE"
    # The watch's steps after the points, reached only when it fires.
    assert st[steps["entry"]]["op"] == "PUBLISH"
    assert st[-1]["op"] == "RETURN" and st[-1]["label"] == "(end of watch 2)"
    end = [s for s in st if s["label"] == "(end of the points)"][0]
    assert end["jump_to"] == len(st)
    names = {v["name"]: v["type"] for v in c.variables}
    assert names["hit"] == E.POSE and names["hit2"] == E.POSE


def test_watch_problems():
    """Bad `watch:` entries are reported."""
    c = build("""
signals:
  probe: {sub: /p, type: std_msgs/msg/Bool}
variables: {n: 0}
watch:
  - when: n + 1
    do: [pause]
  - when: probe
    do: [stop]
    resume_when: probe
  - when: probe
    do: [pause]
    then: resume
  - when: probe
  - when: probe
    do: [{return: 1}, break]
  - {when: probe, do: [stop], colour: red}
points:
  - name: a
    position: {x: 0.3}
    capture: here
  - name: b
    position: {x: 0.3}
    stop_when: n
""")
    text = "\n".join(reasons(c))
    for why in ["watch 0: 'when': 'n + 1' is a number", "watch 1: 'resume_when' goes with",
                "watch 2: 'then' is 'resume'", "watch 3: 'do' is a list",
                "a watch's steps end by themselves", "'break' is only inside a 'while'",
                "watch 5: unknown key(s) colour", "'capture' goes with 'stop_when'",
                "'n' is a number, a boolean is needed"]:
        assert why in text, why
