# Drive some of the tool's outputs, all at once. Host -> firmware, topic
# ~/tool_outputs, RELIABLE. Contract version 2.
#
# One message per `set` of a tool action: every output it names changes in
# the same instant (BARC's tool sheet, "set"). RAW values (ToolConfig);
# the node clamps them to the configured limits, and ignores a port whose
# mode is not an output. Obeyed with or without the arm armed: a tool may be
# opened with the drives off. Not obeyed while the arm's emergency stop
# holds (the ports keep what on_estop gave them).

uint16[10] value          # raw value for T1..T10
uint16 mask               # bit p (0..9): port T(p+1) takes its value; the
                          # others keep theirs
uint32 seq                # grows with every command; ToolStatus.outputs_seq
                          # says which one the node applied
