# How the tool's ten ports are used, and what each does when things go
# wrong. Host -> firmware, topic ~/tool_config, RELIABLE. Contract version 2.
#
# The ports are T1..T10 = GP6..GP15 of the node (RP2040): T1..T5 are BARC's
# output1..output5 (pairs T1/T2 and T3/T4 share a PWM frequency), T6..T10 its
# input1..input5 (projects/barc/config/tool_ports.yaml). The firmware only
# handles RAW values: microseconds of pulse, per-mille of duty, 0/1; the
# physical units and the calibration are the tool sheet's, on the host.
#
# BARC sends it when a tool is fitted, when the arm is armed and when a
# session opens (a firmware that rebooted knows nothing), with the values
# of the fitted tool's sheet; with no tool, every port MODE_OFF. The node
# clamps every output to [raw_min, raw_max] and applies, on its own:
#   on_estop      when the arm's emergency stop engages (the sheet's on_estop)
#   on_can_loss   when the CAN bus goes silent: the node no longer hears the
#                 central (decision 9: a gripper's servo HOLDS, it does not
#                 drop the part)
#   safe_mode     when the node's E1+E6 buttons are held 1 s with the bus
#                 down: the tool's safe mode (a gripper opens, to release the
#                 part before rearming); ACTION_HOLD on every port = the tool
#                 has none

uint8 PORTS=10

uint8 MODE_OFF=0          # not used: no pulse, high impedance
uint8 MODE_DIGITAL_OUT=1  # 0 or 1
uint8 MODE_SERVO=2        # pulse width in us, at frequency_hz (50)
uint8 MODE_PWM=3          # duty in per-mille, at frequency_hz
uint8 MODE_DIGITAL_IN=4   # reads 0 or 1
uint8 MODE_PWM_IN=5       # reads the duty in per-mille
uint8 MODE_FREQUENCY_IN=6 # reads Hz
uint8[10] mode

uint16[10] frequency_hz   # SERVO and PWM; 0 otherwise
uint16[10] raw_min        # outputs: the least value the node will drive
uint16[10] raw_max        # outputs: the most

uint8 ACTION_HOLD=0       # stay where it is
uint8 ACTION_VALUE=1      # go to the paired value
uint8 ACTION_OFF=2        # no pulse, 0 %, inactive
uint8[10] on_estop
uint16[10] estop_value
uint8[10] on_can_loss
uint16[10] can_loss_value
uint8[10] safe_mode
uint16[10] safe_value

uint32 seq                # grows with every configuration sent;
                          # ToolStatus.config_seq says which one applies
