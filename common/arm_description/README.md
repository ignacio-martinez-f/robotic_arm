# arm_description

URDF/xacro description of the 6-DOF arm (Usach prototype), shared by the
`simulator` and `arm_control` subprojects.

## Contents
- `urdf/arm.urdf.xacro` — single source of truth: links (visual + collision
  meshes, inertials), joints with the **real drivetrain limits**, optional
  tricolor 3-axis tool, and an optional simulation control layer.
- `urdf/arm.ros2_control.xacro` — `ros2_control` system + `gz_ros2_control`
  plugin. This is the only piece swapped for the real arm (Gazebo hardware →
  ESP32-P4 micro-ROS hardware_interface).
- `config/controllers.yaml` — `joint_state_broadcaster` + `arm_controller`
  (`JointTrajectoryController`).
- `meshes/visual/` — STL meshes (mm, scaled 0.001 in the URDF).
- `launch/display.launch.py` — RViz only (kinematic/visual check, no physics).
- `launch/gazebo.launch.py` — spawn in Gazebo Harmonic with `gz_ros2_control`.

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
RViz (no physics):
```
ros2 launch arm_description display.launch.py
```
Gazebo Harmonic + ros2_control:
```
ros2 launch arm_description gazebo.launch.py
```
Flatten to plain URDF (e.g. for MATLAB `importrobot`):
```
xacro urdf/arm.urdf.xacro sim_gz:=false > arm.urdf
xacro urdf/arm.urdf.xacro sim_gz:=false include_tool:=false > arm_no_tool.urdf
```
