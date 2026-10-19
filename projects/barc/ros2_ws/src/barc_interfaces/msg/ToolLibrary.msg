# The tool library: every sheet, the arm's ports, and the blocks to start a
# sheet from. Published by tool_manager, latched, on every change.
#
# Reading it moves nothing, so the interface reads it straight, like the route
# catalogue; changing it goes through the door (tool_save, tool_delete...).

std_msgs/Header header

string folder              # where the sheets are
ToolEntry[] tools          # by name

# The wrist, from tool_ports.yaml: what a sheet may name.
string ports_file
string[] outputs           # output1..output5
string[] inputs            # input1..input5
float64[] supply_v         # [V]
float64 payload_kg         # [kg] what the arm can carry, tool included

# Blocks to paste: the sheet of a new tool, and one entry of each kind.
string[] template_names    # tool, output_servo, input_digital, action...
string[] template_texts
