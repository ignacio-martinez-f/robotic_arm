> Spanish version: [../../es/barc/base_correction.md](../../es/barc/base_correction.md)
> Both files have the same structure; change them together.

# Base correction

How to tell BARC where this arm's first joint really is, when the arm was built a
little off its CAD. The package that holds the model is
[`barc_description`](../packages/barc_description.md); the code that reads the
file is [`barc_utils`](../packages/barc_utils.md). The index of the whole manual
is [`../index.md`](../index.md).

## What it corrects

Each built arm differs a little from its CAD. The correction moves the origin of
`joint_1`, the arm's base, along `base_link`'s X, Y and Z axes, in millimetres.
Every model BARC builds carries it: the planner's, the simulator's body, and the
`robot_state_publisher` of both ports. It is zero in the repository, so the model
there stays the CAD.

## How to measure it

With the [probe tower](../probe_tower.md), touch a known reference with the tool
and compare where the arm believes the tip is with where it is. The difference
along each axis is the correction: for example, the tip 3.10 mm higher than the
model gives `z_mm: 3.1`.

## The file

`~/.local/share/barc/base_correction.yaml`, or `$BARC_DATA_DIR/base_correction.yaml`
when that variable is set. It lives outside the repository, so a `git pull` never
touches it and each installation starts from zero.

```yaml
# Where this arm's first joint really is, against the CAD model [mm].
x_mm: 0.0
y_mm: 0.0
z_mm: 3.1
```

- The keys are `x_mm`, `y_mm` and `z_mm`, in millimetres, along `base_link`'s axes:
  how far the real `joint_1` origin is from the CAD's.
- A missing key is 0. A missing file, an empty file, or three zeros is no
  correction, and nothing is said.
- The file is ignored whole, and the model stays the CAD's, when it cannot be
  read (other than missing), is not valid YAML, is not a mapping, has a key other
  than the three (a typo such as `z: 3.1` would otherwise silently give zero), has
  a value that is not a finite number (a boolean is not one), or has a value
  beyond 20 mm in either direction.
- It is ignored and not clipped because a clipped or partly applied value is a
  model that matches neither the CAD nor the arm. The CAD is what the arm ran on
  before the file existed, and the warning in the event log sends the operator to
  the file. The 20 mm limit is far beyond any assembly error and catches the
  mistakes that would shift every goal: centimetres typed as millimetres, a
  missing decimal point.
- The file is read when a stack starts, because its launch files build the models
  then. After editing it, disconnect and connect again.

## How to check it took effect

On connecting, the event log says one of two things (the Spanish texts are
`barc_translator`'s):

- `base correction from <path>: x <x> mm, y <y> mm, z <z> mm`, when it applies.
- `base correction in <path> ignored, the arm model stays the CAD's: <reason>`, as
  a warning, when the file was ignored.

On a running system, the translation of `joint_1`'s origin is `base_link` to
`shoulder`: z is 0.158 m plus the correction (`tf2_echo` rounds to 3 decimals).

```
ros2 run tf2_ros tf2_echo base_link shoulder
ros2 param get /move_group robot_description | grep -A1 'name="joint_1"'
ros2 param get /robot_state_publisher robot_description | grep -A1 'name="joint_1"'
```

In the simulator, the spawned body's model is checked the same way with
`ros2 param get /sim_description robot_description`. The planner and
the simulator agree because all of them expand the same xacro arithmetic, with
arguments from the same file.

## What it does not do

- A stack is built with the file as it was when it started: an edit applies at
  the next start.
- MATLAB's copy of the URDF stays the CAD.
- `barc_moveit_config`'s assistant launches (`demo.launch.py` and the like) stay
  the CAD.
