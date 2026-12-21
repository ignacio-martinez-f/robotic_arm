# arm_interfaces

The contract between the host and the arm's firmware: executing a trajectory
on the real arm, stopping it, arming it, and everything else the firmware and
BARC say to each other through the USB and WiFi ports. Fourteen messages and
nothing else: no nodes, no logic. It depends on no other message package,
because the arm's firmware compiles it inside its micro-ROS build.
`FirmwareInfo.CONTRACT_VERSION` is the version of the contract.

## Files

| File | Responsibility |
|------|----------------|
| `msg/TrajectoryChunk.msg`, `msg/ExecStatus.msg`, `msg/ExecCommand.msg` | A trajectory going down in chunks, the playback status coming up, the STOP and CLEAR orders. |
| `msg/Estop.msg`, `msg/Drives.msg` | The host's emergency stop, and the drivers' on/off mask. |
| `msg/FirmwareInfo.msg`, `msg/ArmFault.msg` | Who the firmware is and which contract it speaks; what the arm says is wrong with itself. |
| `msg/EncoderState.msg`, `msg/ZeroJoint.msg`, `msg/ControlMode.msg` | The encoders, setting a zero, each joint's control mode. |
| `msg/ToolConfig.msg`, `msg/ToolOutputs.msg`, `msg/ToolStatus.msg` | The tool's ten ports: configuration, outputs, readings. |
| `msg/ConsoleLine.msg` | One line of the firmware's console. |
| `test/test_contract.py` | Pins the fields, their order, their types and the constants of every message. |
| `test/test_package_xml.py`, `test/test_flake8.py` | The manifest and its no-message-dependency rule; flake8 defects. |
| `CMakeLists.txt`, `package.xml` | Package build (rosidl generation, no dependencies). |

## Documentation

- English: [docs/en/packages/arm_interfaces.md](../../../../../docs/en/packages/arm_interfaces.md)
- Spanish: [docs/es/packages/arm_interfaces.md](../../../../../docs/es/packages/arm_interfaces.md)
