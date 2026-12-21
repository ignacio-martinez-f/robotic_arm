# barc_arm_control

The trajectory server of the real arm. It serves
`/arm_controller/follow_joint_trajectory` on the USB and WiFi ports and turns
each goal into samples at a fixed period, sent in chunks into the arm
firmware's ring. It also carries the host's emergency stop and drives order to
the firmware, publishes `/arm_readiness`, and relays the tool, console and
encoder topics.

## Files

| File | Responsibility |
|------|----------------|
| `barc_arm_control/arm_control_node.py` | The node's map: header, wiring (every parameter, topic, service, timer) and `main`. |
| `barc_arm_control/trajectory.py` | Executing a goal on the firmware's ring. |
| `barc_arm_control/estop_drives.py` | The host's emergency stop and the drives order. |
| `barc_arm_control/firmware_session.py` | Who the firmware is, readiness, tool and console relays. |
| `barc_arm_control/zero_and_mode.py` | An encoder's zero and the control mode. |
| `barc_arm_control/contract.py` | Firmware contract constants shared by the blocks. |
| `barc_arm_control/readiness.py` | Pure functions: may the arm be armed, in words. |
| `barc_arm_control/resample.py` | Pure arithmetic: a goal resampled to the firmware's period. |
| `test/` | Tests of the above, plus the flake8 check. |
| `setup.py`, `setup.cfg`, `package.xml`, `resource/` | Package build; entry point `arm_control`. |

## Documentation

- English: [docs/en/packages/barc_arm_control.md](../../../../../docs/en/packages/barc_arm_control.md)
- Spanish: [docs/es/packages/barc_arm_control.md](../../../../../docs/es/packages/barc_arm_control.md)
