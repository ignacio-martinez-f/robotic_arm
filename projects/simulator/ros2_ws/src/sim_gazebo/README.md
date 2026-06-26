# sim_gazebo

Gazebo Harmonic simulation layer for the 6-DOF arm. Gazebo provides the physics
used by the dynamic studies; this package is **exclusive to the simulator** — the
real arm (`projects/arm_control`) reuses the shared `arm_description` model with
its own encoder/ESP32 hardware layer and no physics engine.

## Contents
- `urdf/arm.gazebo.xacro` — simulation assembly: includes the shared model from
  `arm_description` and adds the Gazebo layer.
- `urdf/arm.ros2_control.xacro` — `ros2_control` system (gz_ros2_control), the
  fixed `world` anchor, and the gz_ros2_control plugin.
- `config/controllers.yaml` — `joint_state_broadcaster` + `arm_controller`
  (`JointTrajectoryController`).
- `launch/gazebo.launch.py` — spawn the arm in Gazebo + bring up the controllers.

## Run
```
ros2 launch sim_gazebo gazebo.launch.py            # GUI
ros2 launch sim_gazebo gazebo.launch.py rviz:=true # + RViz
ros2 launch sim_gazebo gazebo.launch.py gz_args:="-s -r -v1 empty.sdf"  # headless
```
Command a pose:
```
ros2 topic pub --once /arm_controller/joint_trajectory trajectory_msgs/msg/JointTrajectory \
'{joint_names: [joint_1,joint_2,joint_3,joint_4,joint_5,joint_6],
  points: [{positions: [0.8,0.5,0.6,0.0,0.7,0.0], time_from_start: {sec: 3}}]}'
```
