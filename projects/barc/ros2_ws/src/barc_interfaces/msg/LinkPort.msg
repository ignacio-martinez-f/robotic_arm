# What one port can offer on this machine: whether it can be opened at all,
# and the list of things it can be opened TO.
#
# The application is three modes of operation in one program, one per port:
# simulator, USB and WiFi. Each port is its own world -- a world file, a
# serial device, the arm's network -- and this message is the one shape
# all three share, so the screen can draw the second row of any of them
# without knowing which one it is drawing. LinkState carries one per port.
#
# The default is resolved by link_manager, not by the screen: leaving the
# second row on "-- choose --" is always valid, and `help` already says
# what will be used. That keeps "what does an empty choice mean" in the one
# node that knows what is on this machine.

bool available            # can this port be opened on this machine at all
string unavailable_reason # why not, in English; empty while available
LinkOption[] options      # the second row, in the order to show it. Empty
                          # when the port is not available. WiFi has one:
                          # the network this PC is on, in grey with its
                          # reason when it is not the arm's.
string default_label      # what an empty SetPort.option resolves to, for the
                          # screen, e.g. "arm_world.sdf"
string help               # the line under the second row, in English, e.g.
                          # "With nothing chosen: arm_world.sdf. Own worlds:
                          # <folder>"
string folder             # robotic_arm_external/barc/worlds/, which the
                          # screen opens in the file browser ("Folder...").
                          # Empty except for the simulator: opening a folder is
                          # a desktop matter, the only thing on the panel that
                          # does not go through the door.
