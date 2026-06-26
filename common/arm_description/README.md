# arm_description

Shared, hardware-agnostic description of the 6-DOF arm (Usach prototype): the
URDF/xacro model, meshes, inertials and real joint limits. This is the **single
shared model** used by both the simulator (Gazebo) and the real arm
(`projects/arm_control`, encoder-driven RViz2 visualization). It carries **no
Gazebo or ros2_control** content — the Gazebo layer lives in
`projects/simulator/.../sim_gazebo`.

## Contents
- `urdf/arm.urdf.xacro` — the model: links (visual + collision meshes, inertials),
  6 revolute joints with the real drivetrain limits, optional tricolor tool marker
  (`include_tool`, default true).
- `urdf/arm.urdf`, `urdf/arm_no_tool.urdf` — flat URDFs generated from the xacro
  (e.g. for MATLAB `importrobot`). Regenerate with:
  `xacro urdf/arm.urdf.xacro [include_tool:=false] > urdf/arm[_no_tool].urdf`.
- `meshes/visual/` — STL meshes (mm, scaled 0.001 in the URDF).
- `rviz/arm.rviz`, `launch/display.launch.py` — RViz visualization of the model.

## Joint limits (from arm_config.m)
`effort = motor_op_torque * reduction * efficiency`, `velocity = op_rpm / reduction`.

| Joint | reduction | effort [N·m] | velocity [rad/s] | position [rad] |
|-------|-----------|--------------|------------------|----------------|
| joint_1 | 3     | 5.13  | 2.094 | ±π |
| joint_2 | 20    | 28.58 | 2.094 | [-0.611, 1.571] |
| joint_3 | 20    | 13.40 | 2.094 | [-0.506, 1.222] |
| joint_4 | 26.85 | 6.44  | 2.106 | ±π |
| joint_5 | 2     | 1.90  | 2.094 | ±2.007 |
| joint_6 | 1     | 0.49  | 2.094 | ±π |

## Usage
RViz (model check, no physics):
```
ros2 launch arm_description display.launch.py
```
For the Gazebo digital twin see `sim_gazebo` in `projects/simulator`.
