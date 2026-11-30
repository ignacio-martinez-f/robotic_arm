# One line of the firmware's console. Contract version 2.
#   host -> firmware: topic ~/console_in, a command (get, set, save,
#                     defaults, show, help, version, ...)
#   firmware -> host: topic ~/console_out, its answer, one line per message
# Both RELIABLE.
#
# The board has one USB, and in USB mode micro-ROS owns it, so the console
# that writes the configuration in flash travels inside the session (in WiFi
# mode the same console also answers on the USB as plain serial). One set of
# commands, two ways in; writing the flash is refused while the arm is
# armed. The commands are the firmware's (projects/barc/firmware).
#
# Fixed size: micro-ROS allocates statically. ASCII, no terminator needed:
# `length` bytes of `text` are the line.

uint8 MAX_LENGTH=96

uint32 seq                # host -> firmware: grows with every command.
                          # firmware -> host: the seq of the command this
                          # line answers (0: a line nobody asked for)
uint8 length              # bytes of `text` in use, 0..MAX_LENGTH
uint8[96] text
