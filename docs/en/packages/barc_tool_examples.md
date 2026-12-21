> Spanish version: [../../es/packages/barc_tool_examples.md](../../es/packages/barc_tool_examples.md)

# barc_tool_examples

**External tools for BARC, written with `barc_tool_sdk`, to copy from.**

The package folder is
[`projects/barc/ros2_ws/src/barc_tool_examples/`](../../../projects/barc/ros2_ws/src/barc_tool_examples/).
The guide to writing a tool's node is [`barc_tool_sdk`](barc_tool_sdk.md).
Nothing here runs unless a tool's sheet starts it, or it is started by hand.

| Example | Way | Python | C++ |
|---------|-----|--------|-----|
| Screwdriver that stops at a torque (simulated hardware) | From scratch | `scripts/screwdriver.py`, installed as `screwdriver_py` | `src/screwdriver.cpp`, built as `screwdriver_cpp` |
| Gripper on ros2_control's `parallel_gripper_controller` (mock hardware) | Adapter | `scripts/gripper_adapter.py`, installed as `gripper_adapter_py` | `src/gripper_adapter.cpp`, built as `gripper_adapter_cpp` |

The Python and C++ versions of each example keep the same contract and
behaviour, and the same tests hold both to it. There is one known difference:
the gripper adapter, when the driver's result carries no position and no joint
state has been heard yet, raises in Python and answers `0.0` mm in C++. It
cannot happen in practice, because the adapter is ready only after a joint
state was heard.

## Files of the package

| Path | What it holds |
|------|---------------|
| `scripts/screwdriver.py`, `src/screwdriver.cpp` | The screwdriver, in Python and in C++. |
| `scripts/gripper_adapter.py`, `src/gripper_adapter.cpp` | The gripper adapter, in Python and in C++. |
| `sheets/example_screwdriver.yaml`, `sheets/example_gripper.yaml` | Their tool sheets. |
| `gripper_driver/gripper_driver.launch.py` | The stand-in for a maker's gripper driver: ros2_control on mock hardware. |
| `gripper_driver/controllers.yaml`, `gripper_driver/gripper.urdf` | The stand-in driver's controllers and its model. |
| `CMakeLists.txt`, `package.xml` | Build, installation of the scripts under the names above, of `gripper_driver/` and of `sheets/` into the package's share folder, and the tests. |
| `test/test_contract.py` | The examples played against the contract, as BARC sees it. |
| `test/test_generated.py` | What `new_tool` writes, built and started. |
| `test/test_check.py` | `check` on the examples' sheets and on broken tools. |
| `test/test_flake8.py` | The flake8 check of the package, for defects only. |

## The screwdriver

A simulated screwdriver, written from scratch. It has no real hardware: it
runs only with `simulated:=true`, and without it sets a fault saying so
instead of pretending to be ready.

```bash
ros2 run barc_tool_examples screwdriver_py --ros-args -p simulated:=true
ros2 action send_goal --feedback /screwdriver/execute barc_interfaces/action/ToolAction \
  "{action: screw, has_value: true, value: 1.2}"
```

It serves the actions of `sheets/example_screwdriver.yaml`, on the node
`/screwdriver`:

| Action | What it does | Sheet |
|--------|--------------|-------|
| `screw` | Turns until the torque reaches the goal's value [N·m]; 1.0 N·m when the goal carries none. Gives feedback while it turns. | Value in N·m, range 0.2 to 2.0, default 1.0; `timeout` 15 s; results `torque` (N·m) and `turns`. |
| `unscrew` | Turns back until no turns are left. Gives feedback. | `timeout` 15 s; result `turns`. |

The sheet also has `toggle: [screw, unscrew]`. The simulated motor turns at 4
turns/s; the torque builds, at 2 N·m/s, only once the screw has seated, after 5
turns. The node shows two live values, `torque` (N·m) and `turns`. The sheet
has a single `start` entry, the node itself, ready when `/screwdriver` appears,
and `ready_timeout` 15 s.

On the stop, or when it is cancelled, a running action ends with an error that
says where it stopped (`stopped at <torque> N·m, <turns> turns`). `on_estop()`
only sets the status: the simulated motor turns only inside the actions, and
they end by themselves.

## The gripper adapter

The adapter needs its driver. `gripper_driver/gripper_driver.launch.py` stands
for a maker's ROS 2 driver: ros2_control with the controller type of
`gripper_driver/controllers.yaml`
(`parallel_gripper_action_controller/GripperActionController`) on mock
hardware, all of it under the namespace `example_gripper` (the launch
argument `namespace`), so that its `joint_states`, `robot_description` and tf
never mix with the arm's. The model has one prismatic joint,
`gripper_finger_joint`, with a travel of 0 to 0.04 m: each finger travels half
of the opening, 80 mm in all, and the model starts fully open.

```bash
ros2 launch barc_tool_examples gripper_driver.launch.py
ros2 run barc_tool_examples gripper_adapter_py
ros2 action send_goal /gripper_adapter/execute barc_interfaces/action/ToolAction \
  "{action: close_to, has_value: true, value: 30}"
```

The adapter turns each BARC action into a goal of the driver's
`control_msgs/action/ParallelGripperCommand`, and the driver's answer into the
action's results. It serves, on the node `/gripper_adapter`:

| Action | Moves to | Sheet |
|--------|----------|-------|
| `open` | `max_opening_mm`. | `timeout` 5 s. |
| `close` | 0, or until a part stops the fingers. | `timeout` 5 s. |
| `close_to` | The goal's value [mm]. | Value in mm, range 0 to 80, default 40; `timeout` 5 s. |

All three return `opening` (mm), `gripped` (a part stopped the fingers before
the goal) and `reached`. The sheet also has `toggle: [close, open]` and
`initial: open`.

Its parameters, with the value they take when the sheet gives none:

| Parameter | Default | What |
|-----------|---------|------|
| `gripper_action` | `/example_gripper/gripper_controller/gripper_cmd` | The driver's action server. |
| `joint` | `gripper_finger_joint` | The finger joint, in the driver and in `joint_states`. |
| `joint_states` | `/example_gripper/joint_states` | The driver's joint states topic. |
| `max_opening_mm` | `80.0` | The full opening [mm]: the target of `open`. |
| `max_effort` | `20.0` | The effort the driver may use (N for a prismatic joint). |

The adapter is ready only while the driver's action server is up and its
joint states keep coming (more than 1 s without them and it takes the driver
as gone); otherwise its status is "waiting for the driver (<action name>)" and
its actions are refused. It shows the live value `opening` (mm), read from the
joint states. On the stop it cancels the driver's goal that is running; it
sends the gripper no other command. Whether the gripper is real or simulated
is the driver's business: the sheet's `start` launches it one way or the other.

## The sheets

`sheets/` is installed under the package's share folder. `example_screwdriver.yaml`
has one `start` entry (the node). `example_gripper.yaml` has two: the driver's
launch file (ready when the driver's action appears), then the adapter (ready
when `/gripper_adapter` appears), with `ready_timeout` 30 s. `check` starts a
tool from its sheet:

```bash
ros2 run barc_tool_sdk check $(ros2 pkg prefix barc_tool_examples)/share/barc_tool_examples/sheets/example_screwdriver.yaml
```

The sheets name the Python executables (`screwdriver_py`,
`gripper_adapter_py`). To run the C++ ones, change `_py` to `_cpp` in the
copy of the sheet, as `test_check.py` does.

## Tests

```
colcon test --packages-select barc_tool_examples
```

- `test_contract.py` plays BARC against the examples, started as BARC starts a
  tool, in a ROS domain of its own. For the screwdriver, in both languages:
  the state, that it arrives again while nothing changes, an action with its
  results and progress, an unknown action, one action at a time, cancelling,
  the stop without BARC cancelling (with the refusal while it is latched and
  the recovery once released), and the node without its hardware. For the
  adapter, in both languages: that it waits for its driver, that it drives
  the gripper through it, and that it notices the driver gone. The same tests
  on both languages are the proof that both SDKs keep one contract.
- `test_generated.py` builds the four kinds of package `new_tool` writes
  (Python and C++, from scratch and adapter) in a workspace of its own, and
  starts each node.
- `test_check.py` runs `check` on both sheets in both languages, on a sheet
  asking for an action the node does not serve, and on a node that never comes.
- `test_flake8.py` is the flake8 check for defects.
