# Drive some of the tool's outputs, all at once. Host -> firmware, topic
# ~/tool_outputs, RELIABLE. Contract version 2.
#
# One message per `set` of a tool action: every output it names changes in
# the same instant (BARC's tool sheet, "set"). RAW values (ToolConfig);
# the node clamps them to the configured limits, and ignores a port whose
# mode is not an output. Obeyed with or without the arm armed: a tool may be
# opened with the drives off. Obeyed during the arm's emergency stop too:
# the stop STOPS the tool -- each port did its on_estop when it came (a
# screwdriver turns off) -- but does not LOCK it: BARC may then open the
# gripper (the owner, 2026-12-01). Only with the CAN bus to the node down is it refused: then
# the node's E1+E6 (the safe mode) is the one way left.

uint16[10] value          # raw value for T1..T10
uint16 mask               # bit p (0..9): port T(p+1) takes its value; the
                          # others keep theirs
uint32 seq                # grows with every command; ToolStatus.outputs_seq
                          # says which one the node applied
