# One channel of the fitted tool, as it is now: an output it drives, an input
# it reads, or a stream with a ROS driver of its own. Part of ToolState.
#
# The value travels PHYSICAL (mm, %, kPa), already through the channel's
# calibration: whoever paints it shows the number and the unit and knows
# nothing of pulses. The raw value goes along for the editor and for whoever
# is calibrating.

uint8 OUTPUT=0
uint8 INPUT=1
uint8 STREAM=2

string name               # as the sheet names it
uint8 direction           # OUTPUT, INPUT or STREAM
string port               # output1..output5, input1..input5; empty for a stream
string signal             # servo, pwm, digital, pwm_in, frequency; empty for a stream
string description

# Proportional channels (servo, pwm, pwm_in, frequency)
string unit
float64 value             # physical, in `unit`; a digital one is 0 or 1
float64 raw               # µs, % or Hz; a digital one is 0 or 1
float64 target            # an output: where it was sent; it gets there at its speed
bool moving               # an output still on its way to `target`
string value_says         # the sheet's `if` text at `value`, empty if none
string target_says        # the same at `target`
float64 range_min         # what can be asked of an output, what an input reads
float64 range_max
bool known                # false until a value exists: an output never set, an
                          # input never read

# Digital channels
string when_active        # what 1 means, e.g. "pieza tomada"
string when_inactive

# Streams
string topic
string type

# An input whose value is FORCED by hand: only with the simulated driver, so
# an action's `until` can be tried without the real sensor.
bool forced
