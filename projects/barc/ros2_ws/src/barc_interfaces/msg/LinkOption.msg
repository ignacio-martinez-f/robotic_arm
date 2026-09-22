# One entry of a port's second row: WHAT to connect to through that port.
#
# The port selector has two levels, like the connection panel of a CNC sender:
# BY WHERE (simulator, USB, WiFi) and TO WHAT, which changes with the first and
# is filled with what link_manager found on THIS machine -- the worlds in the
# worlds folder, the serial devices plugged in, the arms that answered on the
# network. The operator picks from what is there; a path, an IP or a baud rate
# is never typed.
#
# Each entry travels as data, already worded, because only link_manager can
# look: the GUI paints the list it is given and sends back `value`, never
# `text`, so a relabelled entry cannot change what gets opened.
#
# What is not available is still listed, in grey with its reason. Hiding it
# would hide what is missing: "no existe /dev/ttyACM1" tells the operator which
# cable to check.

string value              # identifier that travels back in SetPort.option
                          # ("arm_world_cubo.sdf", "/dev/ttyACM1", an address)
string text               # label for the screen, already localised
                          # ("/dev/ttyACM1 (CH343P)", "brazo-p4  192.168.4.1")
bool available            # false: listed in grey, and not openable
string unavailable_reason # why not, for the tooltip. Empty while available.
int16 signal_dbm          # the signal the DEVICE reports, for WiFi arms; drawn
                          # as four bars plus the number. 0 = not known, which
                          # is every simulator world and every serial port.
                          # A real reading is always negative, so 0 cannot be
                          # mistaken for one.
