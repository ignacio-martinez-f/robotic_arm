# What the pendant does right now, published by gamepad_driver for the GUI.
#
# Latched, so a GUI tab that opens later is correct immediately instead of blank
# until something changes.

std_msgs/Header header

string profile            # which profile is active: idle, teach, auto, estop...
uint8 for_mode            # the state it was chosen for. SystemState.MODE_*

# The pendant is ARMED or it does nothing. Arming is a deliberate act and it
# expires on its own, so a pendant left on a bench cannot move the arm if it is
# knocked or picked up by somebody who does not know what it is.
#
# Arming does NOT change what the arm is doing: it only lets the pendant ask.
bool armed
float32 disarm_in         # [s] left before it disarms itself. 0 when disarmed.

ControllerBinding[] bindings
