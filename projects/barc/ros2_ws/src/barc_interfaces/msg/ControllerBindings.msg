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

# What the sticks do, which is the pendant's own and not the system's: a GUI
# jogging at the same time has its own. Fields, not words in a label, so the
# GUI can say them in its language and draw the sticks for the space.
float32 speed             # the multiplier on the stick steps, x0.25..x10
uint8 space               # the jog space: JogStep.SPACE_CARTESIAN or SPACE_JOINT

# Which pad is plugged in, and the table its controls are read with
# (barc_gamepad_driver/layouts.py). Every control named in `bindings` is in
# the same place on every pad: the driver reads each through its layout.
string pad                # the device's name, as the kernel gives it; empty: none found
string layout             # glap, xbox_bt...

ControllerBinding[] bindings
