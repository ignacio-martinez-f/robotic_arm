# The tool's ports as the node has them. Firmware -> host, topic
# ~/tool_status, RELIABLE, at 10 Hz (TOOL_STATUS_HZ in the firmware's
# uros_v2.c) and at no other time.
#
# Outputs report the raw value the node drives (a servo is sent a position;
# where it really is cannot be read), inputs the raw value they read.

uint16[10] value          # raw, T1..T10, as ToolConfig's modes read them
uint32 config_seq         # the ToolConfig applied (0: none since boot)
uint32 outputs_seq        # the last ToolOutputs applied

uint8 SITUATION_NORMAL=0      # following ToolOutputs
uint8 SITUATION_ESTOP=1       # the arm's stop holds: on_estop applied
uint8 SITUATION_CAN_LOSS=2    # the node lost the central: on_can_loss applied
uint8 SITUATION_SAFE_MODE=3   # E1+E6 ran the safe mode
uint8 situation
