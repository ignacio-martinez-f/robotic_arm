# barc_description

The model of the 6-DOF arm shared by the simulator and the real arm: links,
meshes, inertials, joint axes and the real drivetrain limits. It is a data
package with no node. It carries no Gazebo or ros2_control content; that layer
is in `barc_gazebo`.

## Files

| File | Responsibility |
|------|----------------|
| `urdf/arm.urdf.xacro` | The model: seven links with visual and collision meshes and inertials, six revolute joints with position, effort and velocity limits. |
| `urdf/arm_no_tool.urdf` | The flat URDF generated from the xacro (MoveIt's planning model, MATLAB `importrobot`). Never edited by hand. |
| `meshes/visual/` | The STL meshes (millimetres, scaled by 0.001 in the model). |
| `rviz/arm.rviz`, `launch/display.launch.py` | RViz view of the model with joint sliders, no physics. |
| `test/test_urdf_sync.py` | Checks that the flat URDF is the flattening of the xacro. |
| `test/test_base_correction.py` | Checks that the xacro's base arguments move joint_1's origin and nothing else. |
| `CMakeLists.txt`, `package.xml` | Package build (ament_cmake). |

## Documentation

- English: [docs/en/packages/barc_description.md](../../../../../docs/en/packages/barc_description.md)
- Spanish: [docs/es/packages/barc_description.md](../../../../../docs/es/packages/barc_description.md)
