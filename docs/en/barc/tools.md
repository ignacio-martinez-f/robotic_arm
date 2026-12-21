> Spanish version: [../../es/barc/tools.md](../../es/barc/tools.md)
> Both files have the same structure; change them together.

# Tools

How to describe a tool to BARC: a gripper, a suction cup, a sensor, or any
combination, as long as it works with the signals the wrist offers. The tool
node that reads these sheets is described in
[`barc_tool_manager`](../packages/barc_tool_manager.md); how to write a node for
a tool with logic of its own is in [`barc_tool_sdk`](../packages/barc_tool_sdk.md).
The index of the whole manual is [`../index.md`](../index.md).

A tool is **one YAML file**, its *sheet*. The file name is the tool's name:
`ar4_gripper.yaml` is the tool `ar4_gripper`. The library is the folder of
sheets, `~/.local/share/barc/tools/`. The sheets in
[`projects/barc/config/tools/`](../../../projects/barc/config/tools/) are the
examples a new installation starts with.

Nothing in BARC has to change to add a tool: no code, no firmware. Write the
sheet (or copy one and change it), and it is in the library: BARC reads the
folder again by itself, checks every sheet, and the Tool tab lists a wrong one
in red with what is wrong and where. The tab's **Folder...** button opens the
library folder.

## The two files

| File | Whose | What it says |
|---|---|---|
| `projects/barc/config/tool_ports.yaml` | the **arm's** | which ports the wrist connector has, the supplies a tool can take, and how much the arm can carry |
| `~/.local/share/barc/tools/<name>.yaml` | the **tool's** | what the tool is, where it sits, what it moves, what it measures, and what it can be asked to do |

A sheet only ever names ports from the first file. Another arm, or another
board, describes its own ports there, and the sheets stay the same.

## The ports

The arm's tool connector is the RP2040 node at the waist, pins GP6 to GP15,
reached from the ESP32-P4 over CAN. Half of them are outputs, half inputs.
`tool_ports.yaml` lists them:

| Port | Pin | PWM pair | Can do |
|---|---|---|---|
| `output1` | GP6 | A | servo, PWM, on/off |
| `output2` | GP7 | A | servo, PWM, on/off |
| `output3` | GP8 | B | servo, PWM, on/off |
| `output4` | GP9 | B | servo, PWM, on/off |
| `output5` | GP10 | C | servo, PWM, on/off |
| `input1` | GP11 | - | on/off only (its slice drives output5) |
| `input2` | GP12 | - | on/off |
| `input3` | GP13 | - | on/off, **or measure** a PWM or a frequency |
| `input4` | GP14 | - | on/off |
| `input5` | GP15 | - | on/off, **or measure** a PWM or a frequency |

The file also gives `supply_v` (a tool may be powered at 3.3 V or 5.0 V) and
`payload_kg` (0.30 kg: the safe working load at the flange, tool included).

- **Outputs of the same pair share their frequency.** A servo (always 50 Hz)
  on `output1` leaves `output2` at 50 Hz: another servo, or on/off. Two
  servos on one pair is the natural use of a pair. A sheet that asks two
  outputs of one pair for different frequencies is an error. A digital output
  has no frequency of its own, so it goes with anything.
- **The pins' signals are 3.3 V.** A servo powered at 5 V takes a 3.3 V
  signal fine. A pump, a valve or a magnet needs a driver (a MOSFET) between
  the pin and the load.
- **The RP2040 does not tolerate 5 V on an input.** A 5 V sensor's output
  needs the level shifting that the node's inputs carry.
- **A servo draws current.** The supply and the cable through the arm have to
  give what the servo takes when it stalls.
- **There are no analog inputs** among these ports. An analog sensor goes
  through a measuring input (a sensor with a PWM or frequency output).

## A sheet

A sheet has up to nine blocks. BARC writes them in this order, and each
always means the same thing. Only `info` and `mount` are required.

```yaml
info:        # what it is, and what it is powered with
mount:       # where it sits on the flange: working point, mass, centre of mass
model:       # optional: its 3D model, a URDF beside the sheets
driver:      # a tool with a node of its own (type: external), see "External tools"
outputs:     # what it MOVES or SWITCHES: one entry per port used
inputs:      # what it MEASURES or DETECTS: one entry per port used
safe_mode:   # optional: what the outputs do when the node runs the tool's safe mode
streams:     # sensors with a ROS driver of their own (cameras...)
actions:     # what the menu's buttons and a routine can ask of it
```

Every field carries its unit in its name (`tcp_mm`, `mass_kg`) or next to
it. A field or a block that is not one of those the format knows is an
**error**, not something ignored: a sheet is written by copying blocks, and a
misspelt field copied in silence would make the tool do something else than
what its author reads. The format is defined, and checked, in
`barc_tool_manager/barc_tool_manager/tool_schema.py`.

A tool's name is letters, digits, `-` and `_`.

### `info`

```yaml
info:
  description: AR4 gripper, DS3218MG servo
  supply_v: 5.0               # [V] one of tool_ports.yaml's supply_v: 3.3 or 5.0
```

### `mount`

```yaml
mount:
  tcp_mm: [100.0, 0.0, 0.0]   # [mm] the working point, from the flange
  rpy_deg: [0.0, 0.0, 0.0]    # [deg] the working point's orientation
  mass_kg: 0.150              # [kg] the whole tool
  com_mm: [40.0, 0.0, 0.0]    # [mm] its centre of mass, from the flange
```

All four fields are required, each vector of three numbers. The TCP is where
every routine is taught against and where jog in the tool frame turns about:
**changing tools changes the meaning of every taught point**, which is why
mounting asks first. The mass may not be more than the arm's `payload_kg`;
what is left is what the tool can carry.

### `model`

Optional: the tool's 3D model, a URDF beside the sheets.

```yaml
model:
  urdf: ar4_gripper/ar4_gripper.urdf    # from the library folder
  xyz_mm: [0.0, 0.0, 0.0]           # optional: where its root sits on the flange
  rpy_deg: [0.0, 0.0, 0.0]          # optional
```

`urdf` is required and names a `.urdf` file, relative to the library folder.
The URDF has the tool's links and joints and nothing of the arm: its root is
the face of the flange, +x out of it, and it has **no `tcp` link** (the TCP is
`mount`'s). Its meshes are files beside it, named relative to it (no
`package://`). Its link names may not be the arm's, nor `tcp` or `world`: put
the tool's name in front of them. Joints are `fixed`, `prismatic`, `revolute`
or `continuous`; `mimic` is followed. BARC checks all this when it reads the
sheet: a model it cannot use is an error of the sheet, and the tool cannot be
fitted.

What BARC does with it:

- **MoveIt** gets the tool in its collision model, joined to `end_efector`,
  with every moving joint **frozen at its upper limit**: write the URDF so that
  upper is the widest (a gripper's open). A path clear of the open gripper is
  clear of the closed one. The tool's links never collide with each other or
  with the flange.
- **The 3D view** draws it as it is: each joint driven by an output's `joint`
  (below) is where that output is.
- **Gazebo** gets it in its physics, its moving joints free and each driven
  by a simulated servo: a PID on the joint's effort whose gains are worked out
  from the `<inertial>` of what the joint moves, so give the moving links
  their masses. A jaw held back by a part squeezes it harder and harder, up
  to 2 N (0.1 N m for a revolute joint) or the joint's `effort` limit if that
  is less. Details: [`barc_gazebo`](../packages/barc_gazebo.md), "The fitted
  tool is in the simulator".
- **Collisions: primitives where the tool touches the work.** MoveIt and
  Gazebo both use the URDF's `<collision>`. A mesh is allowed, but a contact
  with a mesh costs the simulator more than one with a box, a cylinder or a
  sphere (see [`barc_gazebo`](../packages/barc_gazebo.md), "Performance").
  Give the parts that grip, push or touch a part a primitive -- a box that
  holds the whole of it, so MoveIt plans no closer than with the mesh -- and
  keep meshes, if anywhere, for the body, which touches nothing.

A sheet without `model` is a tool with a TCP only, invisible. The planner
compares its model and its TCP with the fitted tool's, and `move_group` is
relaunched when they differ, so fitting a tool with a different model does it
as a different TCP does. A URDF edited by hand is read again when its sheet is
saved or the tool is fitted again.

### `outputs` and `inputs`

One entry per channel, named as the menu will show it. Each entry starts with
`port` and `signal`; the rest depends on the signal. **One port per entry**:
a gripper with two servos has two entries. A port is used by one entry only.

**Raw and physical.** The firmware only ever sends and reads *raw* values --
a pulse in us, a duty in %, a frequency in Hz, a bit -- and never knows which
tool is on. What a raw value *means* is the sheet's: `calibration` is a list
of points `[raw, physical]`, joined by straight lines, and the menu, the
actions and the routines only ever speak the physical value. A calibration
needs at least two points, and the physical value must rise all along it, or
fall all along it. Two points make a straight line; more points follow a
curve. Beyond the first and last point the value is held. A mirrored servo
just has its calibration the other way round: `[[1900, 0], [1050, 40]]`.
The raw side must lie inside the signal's raw range: 500 to 2500 us for a
servo (and inside its `pulse_us`), 0 to 100 % for `pwm` and `pwm_in`, 0 to
100000 Hz for `frequency`. `range` is `[min, max]` with min < max, and stays
inside what the calibration covers.

#### Outputs

| `signal` | Raw | Fields |
|---|---|---|
| `servo` | pulse [us], at 50 Hz | `pulse_us`, `unit`, `calibration`, `range`, `speed`, `on_estop`, `on_can_loss`, `joint` |
| `pwm` | duty [%] | `freq_hz`, `unit`, `calibration`, `range`, `on_estop`, `on_can_loss`, `joint` |
| `digital` | 0 / 1 | `when_active`, `when_inactive`, `on_estop`, `on_can_loss` |

Every output also takes `port`, `signal` and `description`; `servo` and `pwm`
also take `if`.

```yaml
outputs:
  jaw:
    port: output1
    signal: servo
    pulse_us: [500, 2500]       # [us] the firmware never sends beyond this
    unit: mm
    calibration: [[1050, 0.0], [1900, 40.0]]   # [pulse us, mm]
    range: [0, 40]              # what can be asked, inside the calibration
    speed: 70                   # [unit/s] how fast it goes: how long a move takes
    on_estop: hold

  pump:
    port: output3
    signal: pwm
    freq_hz: 20000              # [Hz] shared with output4 (pair B)
    unit: "%"
    calibration: [[0, 0], [100, 100]]          # [duty %, %]
    range: [0, 100]
    on_estop: hold

  light:
    port: output5
    signal: digital
    when_active: lit            # what the menu says for 1
    when_inactive: dark         # and for 0
    on_estop: off
```

- `pulse_us` (servo) is `[min, max]` inside 500 to 2500 us, and 500 to 2500 if
  it is left out. It is a hard limit: whatever the calibration or a mistake
  asks, the servo is never driven past it. Find the real ends of a servo
  before writing its calibration, and keep `pulse_us` inside them.
- `freq_hz` (pwm) is a number from 1 to 40000 Hz.
- `speed` (servo, optional, 0 or more) is in the channel's unit per second. A
  move takes as long as its distance takes at `speed`.
- `if` (optional, any channel but a digital one) gives the menu a text at
  some values: where the channel is, or where it was sent, reads
  `40.00 mm - max limit`. It only SAYS; it moves nothing and decides
  nothing. Each value is inside the channel's `range`.

  ```yaml
      if:
        0: closed
        40: max limit
  ```

  A value counts as reached within half a percent of the range either side.
- `on_estop` is what the channel does when the emergency stop latches:
  `hold` (stay as it is: a gripper keeps its part), `off` (no pulse, 0 %,
  inactive) or a value in its unit. A stop that drops what the tool holds can
  be worse than the movement it stopped: choose per tool. (YAML reads `off`
  and `on` as false and true; both forms work here.) Unsaid, it is `hold`.
- `on_can_loss` (optional, default `hold`) is what the channel does when
  the arm's node loses the central board (the CAN bus silent): the same
  values as `on_estop`. The node does it on its own, with nobody to ask.
  `hold` keeps a gripper's part where a drop could hurt (see
  [`can_protocol.md`](../firmware/can_protocol.md), "The tool").
- `joint` (optional, needs `model`) is the joint of the model the output
  moves, and how far per unit of the channel: `q = value x per_unit +
  offset` (`offset` optional), in metres for a prismatic joint and radians for
  a revolute one. `per_unit` may not be 0. A gripper whose two jaws each move
  half the opening, in mm:

  ```yaml
      joint: {name: ar4_gripper_jaw_1_joint, per_unit: 0.0005}
  ```

  The joint must move on its own (not `fixed`, not a `mimic`), and no joint
  is moved by two outputs; the jaw that mirrors it follows by its `mimic`. It
  only draws: the planner sees the tool frozen open whatever the output says.

#### Inputs

| `signal` | Raw | Fields | Ports |
|---|---|---|---|
| `digital` | 0 / 1 | `pull`, `active`, `when_active`, `when_inactive` | any input |
| `pwm_in` | duty [%] | `unit`, `calibration`, `range`, `if` | input3, input5 |
| `frequency` | [Hz] | `unit`, `calibration`, `range`, `if` | input3, input5 |

Every input also takes `port`, `signal` and `description`. The ports that
measure are the ones with `measure: true` in `tool_ports.yaml`.

```yaml
inputs:
  part_present:
    port: input2
    signal: digital
    pull: up                    # up | down | none: the pin's resistor
    active: low                 # high | low: which level means "active"
    when_active: part held
    when_inactive: empty

  distance:
    port: input3
    signal: pwm_in
    unit: mm
    calibration: [[10, 20], [90, 400]]          # [duty %, mm]
    range: [20, 400]
```

`pull` is `none` and `active` is `high` when left out. `pull` is checked in the
sheet and is not sent to the board (see
[`barc_tool_manager`](../packages/barc_tool_manager.md), "The firmware
driver").

### `safe_mode`

Optional. What the outputs do when the arm's node runs the tool's **safe
mode**: its E1+E6 buttons held 1 s while the CAN bus is down, so that
the tool can be made safe by hand with BARC unable to reach it -- a
gripper opens to release its part before the arm is rearmed (see
[`can_protocol.md`](../firmware/can_protocol.md), "The tool"). Each output it
names goes to `hold`, `off` or a value in its unit; an output it does not
name holds. A sheet without it has no safe mode: E1+E6 then changes nothing.
Not for external tools (their outputs are not on the node's ports). An empty
block is an error, and so is a name that is not one of the tool's outputs.

```yaml
safe_mode:
  jaw: 27.7      # open (ar4_gripper)
```

BARC sends it to the node with the rest of the ports' configuration when
the tool is fitted, when the arm is armed and when a session opens (see
[`barc_tool_manager`](../packages/barc_tool_manager.md), "The firmware
driver").

### `streams`

A sensor too rich for a pin -- a camera, a lidar, a force sensor -- comes with
a ROS driver of its own that publishes a topic. The sheet says which, and the
tool's menu shows it. BARC does not process it. Each stream needs `topic` and
`type`.

```yaml
streams:
  camera:
    topic: /wrist_cam/image_raw
    type: sensor_msgs/Image
```

### `actions`

What the menu's buttons, the pad's tool key and a routine's tool steps ask for.
Each action is one line, made of up to five parts that run in this order. An
action needs at least `set`, `wait` or `until`.

| Part | What it does |
|---|---|
| `set: {channel: value, ...}` | puts outputs at physical values, **all at once** (one command: two servos start together) |
| `then: {channel: value, ...}` | when the `set` has arrived, a second one: down and back up, to come to a place always from the same side. Needs a `set` |
| `squeeze_us: {servo: us, ...}` | last, each servo named pushed on from where `set`/`then` left it by that many us of pulse, never past `pulse_us`: a gripper sent to the part's width and squeezed past it |
| `until: {input: condition, ...}` | waits until the inputs say so: `true`/`false` for a digital input, `"< 40"`, `"> 12.5"` for a measure (`<`, `<=`, `>`, `>=`, `==`). If `timeout` [s] (2 s if not given) passes first, the action **fails** |
| `wait: s` | then waits that long |

`wait` and `timeout` are numbers from 0 to 60 s.

```yaml
actions:
  open:  {set: {jaw: 40}}
  close: {set: {jaw: 0}}
  grab:  {set: {jaw: 0}, until: {part_present: true}, timeout: 1.5}
  release_and_wait: {set: {jaw: 40}, wait: 0.5}
  toggle: [close, open]
  initial: open          # optional: done on connecting and on fitting
```

- `saved: true` (optional) marks an action added afterwards with **Save as
  action...**, which writes it: more specific than the sheet's own, so the
  Tool tab shows it below them and with less weight. Without it (or with
  `false`) the action is one of the sheet's own. It changes nothing in how
  the action runs; take it off by hand to promote a saved action, put it on
  to demote one.
- A `set` takes as long as its slowest servo needs at its `speed`, and never
  less than 0.1 s.
- `then` and `squeeze_us` are for servos that cannot be trusted to land on a
  pulse from either side, and for gripping. A gear train with backlash ends
  wider closing down to a pulse than opening up to it: `close: {set: {jaw:
  0}, then: {jaw: 2}}` goes down to the end and comes back up, so the jaws
  always stop the same way. A servo sent exactly to where the part's faces
  are does not hold it; `squeeze_us` sends it on past them by a number of us
  (raw, as the servo counts it, not 0, within +-2000), and a part thinner than
  the squeeze leaves the pulse at the end of `pulse_us`. The servo must be one
  the action sets. `then` may take `arg` as `set` does; the squeeze is in us
  and takes none. The toggle reads where the action ENDS.

  ```yaml
  close: {set: {jaw: 0}, then: {jaw: 2.0}}
  grip:
    arg: {unit: mm, range: [2, 27.7], default: 20}   # the part's width
    set: {jaw: arg}
    squeeze_us: {jaw: -166}
  ```
- `until` is how an action knows it worked: a gripper that closes on nothing
  fails instead of reporting success, and a routine stops there. Every input
  it names must be one of the tool's, and an input that is still unknown
  counts as false.
- `toggle` names the two actions the tool key alternates between. Which one
  a press does is read from where the outputs are: the second when the first
  would change nothing (every output it sets is already there, an `arg` at
  its default), the first otherwise. An output never set stands at the low
  end of its `range`, so write the pair so that the low end is what the first
  undoes: `[close, open]` with `0` closed. A gripper then starts closed --
  as Gazebo spawns it and the view draws it -- and the first press opens it;
  a jaw set by hand or by another action counts too. An external tool's
  outputs are its node's: there the key goes by the last action it did, the
  first from rest. With no `toggle`, a tool with a single action does that
  one. An action in the pair that takes a value needs a default, since the
  tool key gives none.
- `initial` (optional) names the action BARC does by itself so that it and
  the tool start in the same, known state: `initial: open` for a gripper.
  BARC cannot read where a servo is -- it only sends it pulses, and until it
  sends one it counts an output at the low end of its range, which need not
  be where the tool is. So the action is done whenever the two could have
  parted: when the arm is **enabled** (the power-on protocol described in
  [`architecture.md`](architecture.md): drives on, HOME, then this), when the
  tool is fitted, and when the simulator gives the arm back after a tool
  change (its joints spawn at 0 again) -- always with the arm enabled: a tool
  fitted to a DISABLED arm waits for the enable. It waits for the port to be
  up and not reloading, the stop released and the tool free (an external one,
  ready), runs as any action does and is logged. **A part in the tool is let
  go**: that is the price of starting from a known state, and the arm is at
  rest then. An action that takes a value needs a default. `toggle` and
  `initial` go last in `actions`; saving an action from the Tool tab keeps
  them there. An external tool's sheet takes `initial` too, sent to its node
  once it is ready.
- An action may have a `description` for the menu.

#### An action that takes a value: `arg`

An action may take **one value** from whoever runs it: how far to close, what
percentage. It declares it in `arg`, and writes `arg` where a number would go
in `set`:

```yaml
actions:
  close_to:                                   # close to an opening
    arg: {unit: mm, range: [0, 29], default: 20}
    set: {jaw: arg}
  close_pct:                                  # the same, as a percentage
    arg: {unit: "%", default: 70}
    set: {jaw: arg}
  grab:                                       # close and check there is a part
    arg: {unit: mm, default: 20}
    set: {jaw: arg}
    until: {part_present: true}
    timeout: 1.5
```

- `unit` is the unit of the outputs that take it (`mm` here), or `"%"`. With
  `%`, 0 to 100 spreads over the range of each output that takes it: for a
  jaw of 0-29 mm, 70 % is 20.3 mm.
- `range` is what may be asked; without it, the outputs' range (0-100 for
  `%`). It may not go beyond what the outputs take.
- `default` is the value when none is given, inside the range. Without it a
  value must always be given, and the action cannot be in `toggle` or be the
  `initial` action (neither the tool key nor BARC gives one).
- Several outputs of one `set` may take `arg`: a two-servo gripper closes
  both fingers to the same value.
- A digital output cannot take it.

Who gives the value:

- a routine step, `value` in the action's unit (without it, the default);
- the Tool tab, in the box beside the action's button;
- the door and the pad: `tool close_to:22`, `teach_tool close_to:22`.

A step giving a value to an action that takes none, or one outside its range,
makes the routine unusable before it runs, with the reason. A value of `0.0`
on an action that takes none is not a value and is ignored. The routines
themselves are written as [`routines_guide.md`](routines_guide.md) says.

A two-servo gripper, each finger on its own:

```yaml
outputs:
  left_finger:
    port: output1
    signal: servo
    pulse_us: [500, 2500]
    unit: mm
    calibration: [[1050, 0.0], [1900, 20.0]]
    range: [0, 20]
    speed: 40
    on_estop: hold
  right_finger:
    port: output2               # same pair as output1: both at 50 Hz
    signal: servo
    pulse_us: [500, 2500]
    unit: mm
    calibration: [[1900, 0.0], [1050, 20.0]]   # mounted mirrored
    range: [0, 20]
    speed: 40
    on_estop: hold

actions:
  open:  {set: {left_finger: 20, right_finger: 20}}
  close: {set: {left_finger: 0, right_finger: 0}}
  close_to:
    arg: {unit: mm, default: 10}
    set: {left_finger: arg, right_finger: arg}
```

## Good use: what goes in a tool, what goes in a routine

A sheet can describe a lot; that it can does not mean it should. The arm and
the tool work together, and the place where they are coordinated is the
**routine**, not the tool.

**A tool action is a gesture**: open, close, take, release, light up. It is
short, it ends by itself, and it does one thing: it sends outputs (`set`),
waits for a sensor (`until`, always with a `timeout`) and gives time
(`wait`). It does not loop and it does not branch. If an action needs to
decide between two courses, the decision belongs to the routine that called
it: "close; if no part was felt, open and try again" is a routine reading the
result of `grab`, not a smarter `grab`.

**A routine decides.** It moves the arm, calls the tool's actions as steps
and reads whether they worked; that is where retries, alarms and the order of
things live, in sight of the whole process.

**A tool that needs its own logic is not a simple tool.** A camera that finds
parts, a screwdriver that controls its torque, a tool changer: their logic
runs in their OWN node, and BARC talks to them through a protocol (see
"External tools" below) -- it asks their actions and reads their results, as
it does with a simple tool's. Do not rebuild that logic out of
`set` and `until` in a sheet.

**Every tool action is open to the rest of ROS 2**: `/tool_manager/command`
runs it, `/tool_state` says how it went. A program of your own can use the
tool without the menu.

In short:

| | Simple tool (a sheet) | Routine | Complex tool (own node) |
|---|---|---|---|
| What it holds | gestures: set, until, wait | the process: arm moves, tool steps, decisions | its own logic |
| Branches, loops | no | yes | its own business |
| Who runs it | tool_manager | motion_controller | its node |

## External tools: a node of their own

A tool whose logic is its own runs in its own ROS 2 node, and the sheet says
`driver: external` instead of listing pins. Everything else stays as with a
simple tool: the sheet in the library, mounting with confirmation, the TCP and
the model, the Tool tab, `tool:` and tool steps in the routines,
`/tool_manager/command`.

### Two ways to get the node

- **An adapter to a driver that already exists.** Look for this first: many
  tools already have a ROS 2 driver from their maker or the community
  (Robotiq, OnRobot, Schunk grippers, any gripper on ros2_control's
  `parallel_gripper_controller` / `gripper_controllers`, RealSense or Orbbec
  cameras). The driver stays as it is; a short node translates BARC's
  actions into the driver's actions, topics or services and its answers back
  into results. The driver does not know BARC, and can be used elsewhere.
- **A driver from scratch.** When nothing exists, the node talks to the
  hardware itself: a serial port, USB, a library of the maker.

Both are written from the same template (`barc_tool_sdk`, Python or C++; its
guide is [`barc_tool_sdk`](../packages/barc_tool_sdk.md)), and there are
working examples in [`barc_tool_examples`](../packages/barc_tool_examples.md):
a screwdriver from scratch, and an adapter to a gripper on ros2_control's
`parallel_gripper_controller`. The SDK's base class does BARC's side -- the
action server, the state, the stop, cancelling, the `simulated` parameter --
and the programmer writes only the tool. Inside the node everything is free:
how it reaches the hardware, its own topics, services, parameters and
threads. The one rule: it never moves the arm; the routine does, through BARC.

### The sheet

```yaml
driver:
  type: external
  node: /gripper_adapter            # BARC talks to <node>/execute and <node>/state
  start:                            # what this tool needs running, in order
    - name: driver
      launch: {package: robotiq_driver, file: robotiq_gripper.launch.py}
      args: {com_port: /dev/ttyUSB0}
      ready: {action: /robotiq_gripper_controller/gripper_cmd}
    - name: adapter
      run: {package: my_gripper_tool, executable: gripper_adapter}
      params: {gripper_action: /robotiq_gripper_controller/gripper_cmd}
  ready_timeout: 15                 # [s] all of it up and the node ready

actions:
  close_to:
    arg: {unit: mm, range: [0, 85], default: 20}
    timeout: 5                      # [s] mandatory: BARC cancels it after this
    results: {opening: mm, gripped: ""}
    description: close to an opening
```

- An external sheet has no `outputs`, `inputs`, `streams` or `safe_mode`, and
  its actions no `set`, `then`, `squeeze_us`, `until` or `wait`: the node does
  that. It needs at least one action. The `driver` block takes `type`
  (`external`), `node` (the node's full name, like `/gripper_adapter`),
  `start` and `ready_timeout` (seconds above 0, 15 if left out). An action
  takes `arg`, `timeout` (required, seconds above 0), `results` and
  `description`. `arg` works as for a simple tool (unit, range, default, `%`)
  and is checked before it is sent; here `range` is required unless the unit
  is `%`. `results` names what the action returns, as `name: unit` (`""` for
  none), to show and log it. `toggle` (a list of two other actions) and
  `initial` work as for a simple tool.
- **`start` is the list of what the tool needs**, and each entry may be any of:

  | Entry | For | Example |
  |---|---|---|
  | `run: {package, executable}` | a ROS 2 node: a driver of your own, an adapter | `run: {package: my_tool, executable: screwdriver_node}` |
  | `launch: {package, file}` | a launch file, which may bring up several nodes | `launch: {package: robotiq_driver, file: gripper.launch.py}` |
  | `command: [...]` | any program that is not ROS 2: a serial bridge, a camera server, a script | `command: [python3, ~/tools/cam_server.py, --port, "5000"]` |

  Each entry carries exactly one of these, and may also have a `name` (a
  label; by default its executable or file, or `command<N>`), `env` (a map of
  environment variables) and `ready`. For `run`, `args` is a list of
  command-line arguments and `params` a map of node parameters; for `launch`,
  `args` is a map of launch arguments and there are no `params`; a `command`
  carries its arguments in the command itself. `ready` is what tells BARC the
  entry is up: one of a `node`, an `action`, a `topic` or a `service` (a full
  name) appearing, or `alive: <s>` (still running after that long). An entry
  without `ready` counts as up when it is still running after 1 s. A tool
  from scratch has one entry; an adapter, two or more. It is the same for
  BARC.
- **What BARC passes to every entry**, so that each piece knows whether it
  runs in the simulator and for which sheet:

  | Entry | How |
  |---|---|
  | `run` | the parameters `simulated` (true/false) and `tool` (the sheet's name) |
  | `launch` | the launch arguments `simulated:=` and `tool:=` (a launch file that does not declare them ignores them) |
  | all, `command` too | the environment variables `BARC_SIMULATED` (1/0) and `BARC_TOOL` |

  Each entry runs in a process group of its own, so that stopping it reaches
  every process it started (the node behind `ros2 run`, every node of a
  launch file).
- **When the tool is fitted**, BARC starts the entries in order, each after
  the one before is ready, then waits for the node's state to say `ready`
  and checks that it serves the sheet's actions. Not before BARC knows the
  port (simulator or real arm), since `simulated` goes to every entry; when
  the port changes between the two, it brings them down and up again with
  the new value. If anything does not come up, what started is brought down
  again and the tool stays fitted but marked *node not answering*: its
  actions are refused and routines that use it do not start.
- **When it is removed** (in IDLE or DISABLED), BARC cancels what is running and stops
  the entries in reverse order, the adapter before its driver: SIGINT to the
  entry's group (a Ctrl+C, the nodes close cleanly), SIGTERM after 10 s,
  SIGKILL after 3 s more.
- **What was already running** when the tool was fitted (a driver you started
  by hand) BARC uses, and leaves running: it stops only what it started.
- **`start` is optional**: without it, BARC starts nothing and only waits for
  the node.
- Since `command` runs any program, the mount confirmation lists everything
  the sheet will start, in order, and the library's line for the sheet says
  it too. Fit sheets you trust.
- **Before fitting it, check it**: `ros2 run barc_tool_sdk check SHEET` starts
  the tool exactly so, in a ROS domain of its own, and holds it to the
  contract and to its sheet (see [`barc_tool_sdk`](../packages/barc_tool_sdk.md),
  "Testing it"). The example sheets are in `barc_tool_examples/sheets/`.

### The contract

Written by the SDK; a node written without it must keep the same
(`barc_tool_examples/test/test_contract.py` checks it):

| | Name | Type |
|---|---|---|
| The actions | `<node>/execute` | action `barc_interfaces/action/ToolAction`: the action and its value; progress while it works; success, a message and named values |
| Its state | `<node>/state` | `barc_interfaces/msg/ExternalToolState`, latched, again at least every 0.5 s: ready, busy, its actions, live values, fault |
| The stop | `/system_state` | the node stops by itself when `estop_latched`, without waiting for BARC's cancel |
| Simulation | parameter `simulated` | true in the simulator: the node fakes its hardware |

BARC (tool_manager) cancels an action on an E-stop, past its `timeout` (with
a grace of 2 s), or when the tool is removed. A state silent for more than 1 s
while fitted marks the tool not ready, and says so once in the log (and again
when it answers).

## In the Tool tab

- Each output is a control in its physical unit. A servo or a PWM is a
  number sent with **Go**, and a **min/max** button that takes it to one end
  of its `range` or the other; a digital output is a switch. Moving one by
  hand is allowed in any mode but AUTO (at rest, jogging, teaching) and while
  the tool is not busy.
- An output's reading is its target: where it was sent. Where a servo IS is
  shown with the inputs, as an *estimated position*: a plain servo does not
  report it, so it is worked out from its `speed`, trusting it to go where it
  is sent. It moves step by step, and says where it is going while it
  travels. A wrong `speed` makes the screen and the arm disagree: measure it.
- Each input shows its value with its meaning. In the simulator there is no
  real sensor: the tab lets you force an input by hand, to try an action's
  `until`. On the real arm inputs are read, never forced.
- Each action is a button, in two blocks, each of three columns of the same
  width:

  | Block | Which actions | How they look |
  |---|---|---|
  | the sheet's own, on top | every action without `saved: true` | taller, bold buttons |
  | **Saved**, below | the ones with `saved: true` (written by **Save as action...**) | plain buttons |

  Inside each block:

  | Place | Which actions |
  |---|---|
  | first (sheet's block only) | the `toggle` pair, in its order: the tool key's daily two |
  | then | every other action without a value, in the sheet's order |
  | last, one row each | an action that takes a value (`arg`): its button across two columns, the value box in the third |

  A sheet without `toggle` keeps its own order. To move a button, move its
  action in the sheet; to move it between blocks, its `saved`.
- **Save as action...** takes the outputs as they are now and adds them to the
  sheet as a new action: positions are made by moving the sliders, not by
  typing.
- **An external tool** shows its node instead of channels: how it is
  (green when ready, red with why when not: starting, not answering, a
  fault...), what it reads now (its `values`), a bar with the running
  action's progress and what it is doing, and the last action's results.
  Its action buttons work only while its node is ready, and there is no
  **Save as action...**: its actions are its node's.
- The library is a drop-down of the sheets, with **Folder...** to open the
  library folder: tools are written, copied and deleted there, on their
  files. **Mount** and **Remove** ask first, saying how the TCP and the
  payload change, and only with the arm IDLE or DISABLED, the stop released
  and the tool not busy.

## What BARC can and cannot drive

A tool may declare no inputs at all: a gripper with a bare servo, like the
AR4 one, cannot tell whether it holds a part, so it declares one output and
actions that send the jaws and `wait`. `until` is for tools with a sensor.

Inside: anything made of up to five outputs (servo, PWM, on/off) and five
inputs (on/off, PWM or frequency on two of them), plus any number of ROS
topics; actions that set, wait and check.

Outside, for now (see also [`not_done.md`](not_done.md)):

- **Closing a loop between a sensor and the arm's motion** (force control,
  following what a camera sees). Actions are discrete steps.
- **Processing a stream.** The tab shows that it is there; nothing reads it.
- **Sensors on a bus** (I2C, SPI, UART): each needs its own driver in the
  firmware. They enter one by one, or through a ROS driver as a stream.
- **Changing tools automatically.** One tool is mounted at a time.

## Where the rest is

- The format, checked: `barc_tool_manager/barc_tool_manager/tool_schema.py`
  (external sheets: `barc_tool_sdk/barc_tool_sdk/sheet.py`).
- The node that owns the library and runs the actions:
  [`barc_tool_manager`](../packages/barc_tool_manager.md).
- Installing and first run: [`getting_started.md`](getting_started.md).
- The licences of a tool derived from someone else's design go in the repo's
  `NOTICE` (the AR4 gripper is CC BY, and its adaptation stays CC BY).
