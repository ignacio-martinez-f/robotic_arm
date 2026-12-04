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
                "'if' is a reserved word", "variable 'k'", "'watch:' comes in stage 3"]:
        assert why in text, why


def test_step_problems():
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
                "a number from 0 up", "comes in stage 2", "'deadman' is a signal it reads",
                "'count': 'yes' is not a signal" if False else "'yes' is not a signal",
                "'nobody' is not a variable", "not one it writes", "it is a boolean, given a number",
                "takes the reason", "'if' comes in stage 2", "expressions in a point come in stage 2",
                "'stop_when' comes in stage 3", "comes in stage 3", "needs a 'timeout'",
                "one step does one thing", "unknown key(s) here: colour"]:
        assert why in text, why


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
