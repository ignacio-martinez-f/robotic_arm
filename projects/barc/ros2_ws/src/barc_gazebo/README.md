# barc_gazebo

The simulator layer of the arm: Gazebo Harmonic with `gz_ros2_control`. It takes
the place of the real arm, serving `/arm_controller/follow_joint_trajectory` and
`/joint_states` from the physics, with the fitted tool in the simulation. It is
exclusive to the simulator; the real arm has no physics engine.

## Files

| File | Responsibility |
|------|----------------|
| `urdf/arm.gazebo.xacro` | Simulation assembly: shared model, fitted tool, `ros2_control` layer, sim colour. |
| `urdf/arm.ros2_control.xacro` | `ros2_control` system, `world` anchor and `gz_ros2_control` plugin. |
| `urdf/no_tool.urdf` | Empty tool stand-in when the fitted tool has no model. |
| `config/controllers.yaml` | `controller_manager` at 200 Hz, `joint_state_broadcaster`, `arm_controller`. |
| `config/gui.config` | Gazebo window layout (stock, with a lower ambient light). |
| `worlds/arm_world.sdf`, `worlds/cube_stacking.sdf` | The default world (4 ms step) and the pick-and-place example (2 ms step). |
| `models/red_cube/` | An object worlds include as `model://red_cube`. |
| `launch/gazebo.launch.py` | Gazebo, the arm and its controllers. |
| `launch/sim_moveit.launch.py` | The above plus MoveIt `move_group` and RViz. |
| `launch/sim_respawn.launch.py`, `launch/sim_arm.py` | Spawn the arm again on a tool change; the spawn shared with `gazebo.launch.py`. |
| `test/test_respawn_posture.py` | The respawned arm starts where the old one was. |
| `test/test_base_correction.py` | The base correction reaches joint_1 through arm.gazebo.xacro. |

## Documentation

- English: [docs/en/packages/barc_gazebo.md](../../../../../docs/en/packages/barc_gazebo.md)
- Spanish: [docs/es/packages/barc_gazebo.md](../../../../../docs/es/packages/barc_gazebo.md)
