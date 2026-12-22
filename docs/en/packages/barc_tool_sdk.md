> Spanish version: [../../es/packages/barc_tool_sdk.md](../../es/packages/barc_tool_sdk.md)
> Both files have the same structure; change them together.

# barc_tool_sdk

**BARC's side of an external tool's node, written once, in Python and C++ with
the same names.**

The package folder is
[`projects/barc/ros2_ws/src/barc_tool_sdk/`](../../../projects/barc/ros2_ws/src/barc_tool_sdk/).
This page is the guide for whoever writes the node of a tool with logic of its
own: a screwdriver that controls its torque, a camera that looks for parts, a
commercial gripper with its own driver. The design from the side of the tool's
sheet is in
[`projects/barc/config/tools/README.md`](../../../projects/barc/config/tools/README.md),
section "External tools".

**BARC knows nothing of your hardware, and your hardware knows nothing of
BARC.** Between the two there is a fixed contract, and this package writes
BARC's half of it. You write the tool: subclass `BarcTool`, register one method
per action of the tool's sheet, and end `main()` with `run()`.

Working examples, held to the contract by their tests, are in
[`barc_tool_examples`](barc_tool_examples.md): a driver from scratch and an
adapter to an existing ROS 2 driver.

## Files of the package

| Path | What it holds |
|------|---------------|
| `barc_tool_sdk/barc_tool.py` | Python: `BarcTool`, `Goal`, `ToolError`, `run`. |
| `barc_tool_sdk/__init__.py` | Exports `BarcTool`, `Goal`, `ToolError` and `run`. |
| `include/barc_tool_sdk/barc_tool.hpp`, `src/barc_tool.cpp` | C++: `BarcTool`, `Goal`, `Result`, `Value`, `run<T>`. Built as the library `barc_tool_sdk::barc_tool_sdk`. |
| `barc_tool_sdk/sheet.py` | An external sheet's `driver` block and actions, read and checked. `barc_tool_manager`'s validator uses it too. |
| `barc_tool_sdk/processes.py` | The `start` entries brought up in order and down in reverse, each in its own process group. `barc_tool_manager` uses it too. |
| `barc_tool_sdk/check.py` | The checker: `ros2 run barc_tool_sdk check SHEET ...`. |
| `barc_tool_sdk/new_tool.py` | The generator: `ros2 run barc_tool_sdk new_tool NAME ...`. |
| `scripts/check`, `scripts/new_tool` | The entry points of the two commands. |
| `CMakeLists.txt`, `package.xml` | Build of the C++ library, installation of the Python module and the two commands, the tests. |
| `NEW_TOOL_NODE.md` | A pointer to this page. |
| `test/test_python_sdk.py` | What the Python SDK asks of a tool, and what it turns results into. |
| `test/test_new_tool.py` | What the generator writes, read. |
| `test/test_sheet.py` | The sheet's checks, and the command each entry runs. |
| `test/test_flake8.py` | The flake8 check of the package, for defects only (`F,E9`). |

## Before the commands: the environment

The commands of this page (`ros2 run barc_tool_sdk ...`,
`ros2 run barc_tool_examples ...`) need BARC's workspace loaded in the
terminal. The BARC scripts (`launch_barc.sh`, `barc_cmd.sh`) load it
themselves; a terminal of your own does not:

```bash
source /opt/ros/jazzy/setup.bash
source <repo>/projects/barc/ros2_ws/install/setup.bash
```

Without the second line ROS answers `Package 'barc_tool_sdk' not found`. To
avoid typing it, put both lines at the end of `~/.bashrc`, in that order.

**Other Python environments.** BARC's commands and the examples start with
`#!/usr/bin/python3`, the system Python. An environment that puts another
`python3` first on the `PATH` (an activated virtual environment, or another
environment's setup script such as ESP-IDF's export script) changes which
interpreter a script starting with `#!/usr/bin/env python3` runs on. In a
loose script, use `#!/usr/bin/python3`.

## Start in a minute: `new_tool`

The generator writes the whole package, with BARC's half already in place and
one empty method per action:

```bash
cd <workspace>/src        # or BARC's ros2_ws/src
ros2 run barc_tool_sdk new_tool my_tool                       # Python, from scratch
ros2 run barc_tool_sdk new_tool my_tool --lang cpp            # C++
ros2 run barc_tool_sdk new_tool my_gripper --adapter          # an adapter
cd .. && colcon build --packages-select my_tool
ros2 run my_tool my_tool_node --ros-args -p simulated:=true
```

| Option | What it does |
|--------|--------------|
| `NAME` | The name of the package and of the node: lower case letters, digits and `_`, starting with a letter. The executable is `NAME_node`. |
| `--lang python` / `--lang cpp` | The language (default: Python). |
| `--adapter` | An adapter: the node carries a client of a `std_srvs/Trigger` service that stands for the driver, to be replaced with the action, topic or service of the real driver, and it is ready only while that driver is up. |
| `--sheet FILE` | The actions come from that sheet. |
| *(no `--sheet`)* | When BARC's tool library has `NAME.yaml`, the actions come from it. |
| `--actions a,b,c` | The actions, when there is no sheet. With no sheet and no `--actions`: one action, `run`. Ignored (and said so) when a sheet is used. |
| `--dest DIR` | Where to write the package (default: the current folder). |
| `--no-sheet` | Do not write a draft sheet in the library. |

The library is the `tools` folder of BARC's data folder: `$BARC_DATA_DIR`
when it is set, else `$XDG_DATA_HOME/barc`, else `~/.local/share/barc`.

What it writes:

- **The package.** `package.xml`, `setup.py`, `setup.cfg` and the `resource`
  marker (Python) or `CMakeLists.txt` (C++), the node `NAME_node.py` or
  `src/NAME_node.cpp`, and a `README.md` with a table of the actions. It
  builds and starts as it is.
- **One method per action.** When the action comes from a sheet, the method's
  comment gives its value (unit, range and default) and the `results` the
  sheet expects. From scratch, each method answers "is not written yet" until
  you fill it in. In an adapter, each method already calls the driver (the
  `Trigger` stand-in).
- **A draft sheet** in the library (`NAME.yaml`), when there is none and
  `--no-sheet` is not given: `driver: external`, the `node` and a `start`
  list already pointing at the package (for an adapter, with the driver's
  entry first), and the actions. The description, the supply voltage, the
  mount and the `timeout`s stay as `TODO`.

It overwrites nothing: when the package folder exists it stops; when the sheet
exists it reads it and leaves it alone. The `toggle` actions of a sheet (lists
of other actions) and its `initial` entry (the action BARC does on its own on
connecting and on fitting) get no method, because they name the other actions.
When an action's name clashes with a word of the language or with a name of
`BarcTool` or of the ROS 2 node, the method is called `<action>_action`.

## First: own driver or adapter?

| Way | When | What you write |
|-----|------|----------------|
| **Adapter** | The tool already has a ROS 2 driver, from its maker or the community. | A short node that translates each BARC action into an action, topic or service of the driver, and the driver's answer into a result. |
| **Driver from scratch** | Nothing exists. | A node that talks to the hardware: a serial port, USB, the maker's library. |

**Look for a driver first.** An adapter is short, the driver has been tried by
others, and it keeps serving outside BARC. Both ways use the same template and,
for BARC, they are the same.

Working examples, in `barc_tool_examples`:

| Example | Way | Python | C++ |
|---------|-----|--------|-----|
| Screwdriver with torque (simulated hardware) | From scratch | `scripts/screwdriver.py` | `src/screwdriver.cpp` |
| Gripper on `parallel_gripper_controller` (ros2_control driver on mock hardware) | Adapter | `scripts/gripper_adapter.py` | `src/gripper_adapter.cpp` |

### What an adapter is

The gripper example shows the whole pattern. The "maker's driver" is
ros2_control's `parallel_gripper_controller`, running here on mock hardware
(`gripper_driver/gripper_driver.launch.py`), so it works on any machine. The
driver knows nothing of BARC. The adapter:

- **Translates each action into one of the driver's.** `open`, `close` and
  `close_to` become a goal of `control_msgs/action/ParallelGripperCommand`, and
  the driver's answer (`reached_goal`, `stalled`, the position) becomes the
  result: `opening` (mm), `gripped` (a part stopped it before the goal) and
  `reached`.
- **Translates the driver's state into BARC's.** It reads the driver's
  `joint_states` and publishes the live opening with `set_value`.
- **Is ready only with the driver up.** When the driver does not answer or
  goes away, the status becomes "waiting for the driver" and its actions are
  refused. Asking the ROS graph whether the driver's action exists is not
  enough to know the driver is alive: the graph can take far longer to notice a
  process that died. The adapter also watches something the driver publishes
  all the time (here `joint_states`), and with more than 1 s without it takes
  the driver as gone.
- **On the stop, cancels the driver's goal.** The gripper stops where it is;
  the adapter sends it no other command.
- **Takes where the driver is as parameters** (`gripper_action`, `joint`,
  `joint_states`, `max_opening_mm`, `max_effort`): the sheet sets them with
  `params` in each installation, without touching the code.
- **Leaves the simulation to the driver.** Whether the gripper is real or
  simulated is decided by how the driver is launched, not by the adapter.

What changes from one adapter to another is only the translation: the type of
the driver's action, topic or service, and how the units are converted.

## The template

The lines marked `BARC` are the link with BARC and are the same in every tool.
Everything else is yours.

### Python

```python
#!/usr/bin/python3
from barc_tool_sdk import BarcTool, ToolError, run      # BARC

# Your imports: whatever the tool needs
import serial


class MyTool(BarcTool):

    def __init__(self):
        super().__init__("my_tool")                  # BARC: the sheet's driver.node
        # Yours: connect to the hardware
        self.port = serial.Serial("/dev/ttyUSB0", 115200)
        self.set_ready(True)                         # BARC: actions may come now

    @BarcTool.action("grip")                         # BARC: one method per sheet action
    def grip(self, goal):
        ...                                          # yours
        if goal.stopped:                             # cancelled, the stop or shutdown
            raise ToolError("stopped")               # the text reaches the operator
        goal.feedback(0.5, "closing")                # progress 0..1
        return {"force": (12.5, "N"), "gripped": True}   # the sheet's `results`

    def on_estop(self):                              # BARC: mandatory
        self.port.write(b"STOP\n")                   # yours: make it safe, AT ONCE


def main():
    run(MyTool)                                      # BARC
```

### C++

```cpp
#include <barc_tool_sdk/barc_tool.hpp>               // BARC

class MyTool : public barc_tool_sdk::BarcTool
{
public:
  using Goal = barc_tool_sdk::Goal;
  using Result = barc_tool_sdk::Result;

  MyTool() : BarcTool("my_tool")                      // BARC: the sheet's driver.node
  {
    // Yours: connect to the hardware
    register_action("grip", [this](Goal & g) {return grip(g);});   // BARC
    set_ready(true);                                  // BARC
  }
  void on_estop() override { /* yours: make it safe, AT ONCE */ }  // BARC: mandatory

private:
  Result grip(Goal & goal)
  {
    if (goal.stopped()) {return Result::fail("stopped");}
    goal.feedback(0.5, "closing");
    return Result::ok({{"force", 12.5, "N"}, {"gripped", true}});
  }
};

int main(int argc, char ** argv) {return barc_tool_sdk::run<MyTool>(argc, argv);}   // BARC
```

## The API

The same names in both languages:

| Python | C++ | What it is |
|--------|-----|------------|
| `@BarcTool.action("name")` | `register_action("name", handler)` | Registers the method of one action of the sheet. In C++ the handler is a `std::function<Result(Goal &)>`. |
| `goal.action`, `goal.value`, `goal.has_value` | `goal.action`, `goal.value`, `goal.has_value` | What was asked. `value` is in the sheet's unit, already checked against the sheet's range. In Python `value` is `None` when none was given; in C++ it is `0.0` and `has_value` is false. |
| `goal.timeout` | `goal.timeout` | [s] when BARC will cancel the action; 0 means no limit. |
| `goal.stopped` | `goal.stopped()` | Whether the action must end now: it was cancelled (BARC also cancels at the timeout), the stop is latched, or the node is shutting down. |
| `goal.wait(s)` | `goal.wait(s)` | Sleeps, but wakes as soon as `stopped` is true: it returns `False` / `false` when it was stopped, `True` / `true` when the time passed. Use it instead of `sleep`. |
| `goal.feedback(p, status)` | `goal.feedback(p, status)` | Progress 0..1 (negative: cannot tell) and what it is doing. |
| return a `dict` | `Result::ok({...})` | Done, with its named values. C++ also takes a message: `Result::ok(values, message)`. |
| `raise ToolError("...")` | `Result::fail("...")` | It could not. The text, in English, is for the operator. |
| `set_ready(bool)` | `set_ready(bool)` | Whether it can take actions (hardware found, homed...). |
| `set_status("...")` | `set_status("...")` | A short line for the operator. |
| `set_value(name, v, unit)` | `set_value(name, v, unit)` | A live reading for the Tool tab: a number, a bool or a text. The first time a name is set fixes its place in the list. |
| `clear_value(name)` | `clear_value(name)` | Stops showing a live reading. |
| `set_fault("...")` / `set_fault("")` | the same | Why it cannot work, in English; `""` when it is fine again. While there is a fault, actions are refused and the state says not ready. |
| `self.simulated` | `simulated()` | `true` in the simulator: the node simulates its hardware. |
| `self.tool_name` | `tool_name()` | The sheet it implements. |
| `self.estop` | `estop()` | Whether the stop is latched now. |
| `self.context.ok()` (rclpy's own) | `running()` | Whether ROS is still up for this node; false while it shuts down. |
| `on_estop()` | `on_estop()` | **Mandatory.** Called each time the stop latches. |
| `on_shutdown()` | `on_shutdown()` | Optional. The node is closing (BARC removed the tool, or Ctrl+C). |
| `run(MyTool)` | `run<MyTool>(argc, argv)` | The end of `main()`: brings the node up and spins it until it closes. |

A node that does not define `on_estop()` does not start: in Python the
constructor raises `TypeError`, in C++ the class does not compile (the method
is pure virtual).

The named values of a result can be:

- **In Python:** a number or a bool (`1` / `0`), a pair `(number, "unit")`, or
  a text.
- **In C++:** `{"name", 1.2, "N·m"}`, `{"name", true}` or `{"name", "text"}`.

Python and C++ keep the same contract, and the same tests hold both to it
(`barc_tool_examples/test/test_contract.py`).

## What the SDK does for you

| | Name | What it does |
|---|------|--------------|
| Receiving actions | Action `~/execute` (`barc_interfaces/action/ToolAction`) | Every goal is accepted, and a refusal is an aborted goal whose result carries the reason (a rejected goal would reach the client with no message). The method runs while others keep going: in Python as the action server's callback in a reentrant group on a multi-threaded executor, in C++ in a thread started for the goal; so your methods may block. |
| Reporting the state | `~/state` (`barc_interfaces/msg/ExternalToolState`, latched) | At every change and every 0.5 s: BARC takes more than 1 s of silence as a node that is gone. It carries the sheet name (`tool`), the actions served (sorted), `ready`, `busy`, `simulated`, `status`, the live values and the `fault`. `ready` is true only while you said ready and there is no fault. |
| The stop | Subscribes to `/system_state` | When `estop_latched` becomes true: `goal.stopped` becomes true and `on_estop()` is called once, without waiting for BARC to cancel (in case BARC is the part that failed). The SDK does not interrupt a running method: the method has to end by itself. |
| The simulation | Parameter `simulated` (default false) | `self.simulated` / `simulated()`. |
| The sheet | Parameter `tool` (default empty) | `self.tool_name` / `tool_name()`. |

`~` is the node's name: with `super().__init__("my_tool")`, BARC talks to
`/my_tool/execute` and reads `/my_tool/state`. That is the `node` of the
sheet's `driver` block.

**When an action is refused**, in this order, with the message in the result:

| Reason | Message |
|--------|---------|
| The action is not one the node registered | `'<action>' is not an action of this tool: <the actions, comma separated>` |
| The stop is latched | `the stop is latched` |
| There is a fault | `the tool has a fault: <fault>` |
| `set_ready(true)` was not called, or was withdrawn | `the tool is not ready` |
| Another action is running | `another action is running` |

**How an action ends.** When your method returns, the goal succeeds with its
values. `ToolError` (or `Result::fail`) ends it aborted, with the text as
message. Any other exception in your method is logged, ends the goal aborted
with the message `'<action>' failed: <the error>`, and the node stays up; an
exception in `on_estop()` is logged and the node stays up too. When a cancel
was requested, the goal ends cancelled with `success` false, and the message
`cancelled` unless your method gave one.

## What is free

Everything else:

- your imports and libraries;
- how you talk to the hardware;
- your own topics, services, parameters, timers and threads;
- other nodes of yours;
- a launch file that brings up several pieces.

The SDK does not get into any of that.

**The only rules:**

1. The node **never moves the arm**. The routine moves it, through BARC.
2. `on_estop()` makes the tool safe **at once**: it cuts motors, releases
   pressure, switches the tool off. It does not wait and does not ask.
3. A long action looks at `goal.stopped` (or uses `goal.wait()`) in every
   turn of its loop, and ends with an error when it was stopped.
4. An action is a gesture: it does one thing and ends. Decisions (retry, or
   choose another way) belong in the routine, which reads the result.

## Simulation

BARC launches your node with `simulated:=true` in the simulator. Your node
decides what that means:

- simulate the hardware, like the example screwdriver;
- or talk to its model in Gazebo, if it has one;
- or say with `set_fault(...)` that it cannot simulate itself.

Without the hardware and without a simulation, the right thing is to say so
with `set_fault` (the example screwdriver does) and not to pretend to be
ready.

## Your package

**Python** (`ament_python`). In `package.xml`:

```xml
<exec_depend>rclpy</exec_depend>
<exec_depend>barc_tool_sdk</exec_depend>
```

and the node as a `console_scripts` entry in `setup.py`, like any ROS 2 node.

**C++** (`ament_cmake`). In `package.xml`:

```xml
<depend>barc_tool_sdk</depend>
```

and in `CMakeLists.txt`:

```cmake
find_package(barc_tool_sdk REQUIRED)
add_executable(my_tool src/my_tool.cpp)
target_link_libraries(my_tool barc_tool_sdk::barc_tool_sdk)
install(TARGETS my_tool DESTINATION lib/${PROJECT_NAME})
```

The package goes in BARC's workspace (`ros2_ws/src/`) or in another workspace
loaded on top of BARC's.

## How BARC starts it

In the sheet, `driver.start` is the list of what your tool needs running. Each
entry is one of:

| Entry | For |
|-------|-----|
| `run: {package, executable}` | Your node, or any ROS 2 node. |
| `launch: {package, file}` | A launch file, which can bring up several pieces (the maker's driver with its controllers). |
| `command: [...]` | Any program that is not ROS 2: a script, a serial bridge, a server. |

Each entry may carry:

- `name`, a label (default: the executable, the launch file, or `commandN`);
  names must be different within a sheet;
- `args`, `params` or `env`: for `run`, `args` is a list of command-line
  arguments and `params` sets node parameters; for `launch`, `args` is a map of
  launch arguments and there are no `params`; a `command` carries its arguments
  in `command` itself;
- `ready`: how BARC knows that piece is up. One of `node`, `action`, `topic` or
  `service` (a full name that appears in the ROS graph), or `alive: <s>` (the
  process is still running after those seconds). Without `ready`, it is
  `alive: 1.0`.

The block also has `ready_timeout` [s], default 15: the time for all of it to
come up and for the node to say ready.

**What BARC passes to each entry**, so that it knows whether it runs in the
simulator and for which sheet:

| Entry | How |
|-------|-----|
| `run` | The parameters `simulated` (`true` / `false`) and `tool` (the sheet's name), after the entry's `args` and before its `params`. The SDK reads them for you. |
| `launch` | The arguments `simulated:=` and `tool:=`. A launch file that does not declare them ignores them; one that does can choose, for example, simulated hardware. |
| All of them, `command` too | The environment variables `BARC_SIMULATED` (`1` / `0`) and `BARC_TOOL`. |

Each entry runs in a process group of its own: when it is stopped, the signal
reaches everything it launched (the node behind `ros2 run`, every node of a
launch file).

**BARC's order:**

- **On fitting**, it launches the entries in order, each one when the one
  before is ready, then waits for your node's state to say `ready` and checks
  that the node serves every action of the sheet. It does so in a thread, so
  fitting answers at once and the state says "starting" until the tool is up.
  What does not come up leaves the tool fitted and not ready, and its actions
  are refused with the reason.
- **On removing it**, it cancels what is running and stops the entries in
  reverse order: SIGINT to the group, like a Ctrl+C (so `run()` closes cleanly
  and calls `on_shutdown()`); when it is still there after 10 s, SIGTERM; and
  3 s later, SIGKILL. A tool is changed only with the arm IDLE or DISABLED,
  with the stop released and no action of the tool running; otherwise the
  change is refused.
- **If something was already running** (an entry whose `ready` already holds
  before it is started, other than `alive`), BARC uses it and does not stop
  it.
- **Without `start`**, BARC launches nothing: you bring the node up and BARC
  waits for it.

`barc_tool_manager` launches the entries with the same code `check` uses. It
waits to know the arm's port before launching them, because `simulated`
depends on it; when the port changes between the simulator and the real arm,
it stops them and launches them again with the other value. While they run, it
writes their process groups down in `barc_tool_groups_<uid>` in the temporary
folder; if `barc_tool_manager` dies abruptly, `stop.sh`, or the next
`barc_tool_manager` when it starts, brings them down (SIGINT, and SIGKILL
after 3 s).

## Testing it

### With `check`: as BARC will

```bash
ros2 run barc_tool_sdk check my_tool          # the sheet in the library
ros2 run barc_tool_sdk check path/to/the_sheet.yaml
```

`check` does with your tool what BARC does, in a ROS domain of its own (so its
test stop never reaches a BARC that is running), and writes a report: `✓` as
it must be, `!` it works but look at it, `✗` BARC could not work with it. It
exits with 1 when there is any `✗`, and with 2 when the sheet is not found.
In order:

1. **The sheet:** the `driver` block and the actions, with each error said
   where it is. It warns when the sheet has no `info` or no `mount`.
2. **The start:** the `start` entries in order, each when the one before is
   ready. The output of each goes to a file (`<entry name>.log`), to read when
   something does not come up.
3. **The state:** that it arrives, that it arrives again within 1 s, that it
   says the sheet's name, and that it is ready, with no fault, within
   `ready_timeout`.
4. **The actions:** that the node serves every action of the sheet (serving one
   the sheet lacks is a `!`).
5. **An action that does not exist:** that it is refused with a reason.
6. **Running the actions:** in the simulator, every action of the sheet in
   its order, with its default value (or the middle of its range). Each must
   end within its `timeout` and return the sheet's `results`, with their units.
7. **The stop and cancelling:** when an action lasted at least 0.4 s, the stop
   is latched in the middle of the longest one, which must end in less than 1 s
   (that same action is later cancelled, and must end cancelled). When any
   action ran, it also checks that with the stop latched an action is refused,
   and that actions work again once it is released.
8. **The shutdown:** stops the entries in reverse order with SIGINT; each must
   end by itself in less than 10 s, leaving no loose processes.

| Option | What it does |
|--------|--------------|
| `--real` | `simulated:=false`, with the real hardware: no action is run except those you ask for with `--action`. |
| `--action NAME[=VALUE]` | Runs that action (may be repeated). With none, in the simulator it runs all of them. |
| `--no-start` | The tool is already running (you brought it up): launches nothing and uses the current domain. **Its test stop is published in that domain: do not use it with BARC running.** |
| `--domain N` | The ROS domain to launch it in (default: the first free one from 120 to 199; each check holds its domain with a lock file in the temp folder, so checks running at once never share one). |
| `--logs DIR` | Where to leave the output of each entry (default: a temporary folder). |

With the examples' sheets:

```bash
ros2 run barc_tool_sdk check $(ros2 pkg prefix barc_tool_examples)/share/barc_tool_examples/sheets/example_gripper.yaml
```

### By hand, without BARC, like any node

```bash
ros2 run barc_tool_examples screwdriver_py --ros-args -p simulated:=true
ros2 topic echo /screwdriver/state
ros2 action send_goal --feedback /screwdriver/execute barc_interfaces/action/ToolAction \
  "{action: screw, has_value: true, value: 1.2}"
```

The tests of `barc_tool_examples/test/test_contract.py` play BARC with the two
examples, in both languages. For the screwdriver:

- they read the state and that it arrives again while nothing changes;
- they ask for actions, and check that an unknown one is refused with its
  reason;
- they check that one action runs at a time;
- they cancel;
- they test the stop without BARC cancelling, the refusal while it is latched
  and the recovery once released;
- they test the node without its hardware.

For the adapter they check that it waits for its driver, that it moves the
gripper through it, and that it notices when the driver goes away.

Copy that file to test your tool. The test launches the driver the way BARC
will with a `launch` entry of `start`: in its own process group, and stops it
with SIGINT to the whole group, so no node is left loose.

`barc_tool_examples/test/test_check.py` runs `check` on the examples' sheets,
in both languages, and on broken tools (an action the node does not serve, a
node that never appears): it serves as a model for a test of your tool.

## Tests of the package

```
colcon test --packages-select barc_tool_sdk
```

The tests are `test_python_sdk.py`, `test_new_tool.py`, `test_sheet.py` and
`test_flake8.py`. That what `new_tool` writes builds and runs is tested in
`barc_tool_examples` (`test_generated.py`), where the SDK is installed.
