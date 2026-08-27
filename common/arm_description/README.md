# arm_description

Shared, hardware-agnostic description of the 6-DOF arm (Usach prototype): the
URDF/xacro model, meshes, inertials and real joint limits. This is the **single
shared model** used by both the simulator (Gazebo) and the real arm
(`projects/arm_control`, encoder-driven RViz2 visualization). It carries **no
Gazebo or ros2_control** content — the Gazebo layer lives in
`projects/simulator/.../sim_gazebo`.

## Contents
- `urdf/arm.urdf.xacro` — the model: links (visual + collision meshes, inertials)
  and the 6 revolute joints with the real drivetrain limits.
- `urdf/arm_no_tool.urdf` — flat URDF generated from the xacro (e.g. for MATLAB
  `importrobot`). Regenerate with:
  `xacro urdf/arm.urdf.xacro > urdf/arm_no_tool.urdf`.
- `meshes/visual/` — STL meshes (mm, scaled 0.001 in the URDF), exported from the
  final CAD (`Ensamble_Simplificado_2`).
- `rviz/arm.rviz`, `launch/display.launch.py` — RViz visualization of the model.

## Frame convention
The model is built from the CAD export by **translation only**, so every mesh keeps
its exact place in the assembly:

- The `base_link` origin sits **on the J1 axis**, so `joint_1` is at XY = (0, 0).
  The CAD assembly origin is ~2.9 mm off that axis; that offset is absorbed into
  the `base_link` visual origin.
- **Every joint origin has Y = 0.** The exporter emits Y offsets on J2/J3/J5, but
  those run along each joint's own rotation axis and therefore carry no kinematic
  meaning.
- Joint axes follow the **project convention**. The exporter emits J3, J4 and J5
  inverted; using those would flip the meaning of the position limits.

## Joint limits (from arm_config.m)
`effort = motor_op_torque * reduction * efficiency`, `velocity = op_rpm / reduction`.

| Joint | reduction | effort [N·m] | velocity [rad/s] | position [rad] | position [°] |
|-------|-----------|--------------|------------------|----------------|--------------|
| joint_1 | 3     | 5.13  | 2.094 | ±3.141593 | ±180 |
| joint_2 | 20    | 28.58 | 2.094 | [-0.610865, 1.570796] | [-35, +90] |
| joint_3 | 20    | 13.40 | 2.094 | [-0.506145, 1.169371] | [-29, +67] |
| joint_4 | 26.85 | 6.44  | 2.106 | ±3.141593 | ±180 |
| joint_5 | 2     | 1.90  | 2.094 | ±2.007129 | ±115 |
| joint_6 | 1     | 0.49  | 2.094 | ±3.141593 | ±180 |

J3's upper limit is the mechanical travel allowed by the final CAD geometry
(previously 1.221730 rad / 70°).

## Inertials
Masses are the prototype ones (structure + drivetrain hardware, **16.947 kg**
total). Center of mass and inertia tensors come from the CAD (structure only),
each tensor scaled by the mass ratio. The CAD does not model the motors, so the
center of mass does not account for them.

| Link | mass [kg] |
|------|-----------|
| base_link | 5.1790 |
| shoulder | 3.8090 |
| upper_arm | 3.3260 |
| elbow | 1.5420 |
| forearm | 1.5790 |
| wrist | 1.4914 |
| end_efector | 0.0206 |

## Usage
RViz (model check, no physics):
```
ros2 launch arm_description display.launch.py
```
For the Gazebo digital twin see `sim_gazebo` in `projects/simulator`.
