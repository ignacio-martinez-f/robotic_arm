# One signal or variable of the running routine, as it is now (RoutineValues).

uint8 KIND_IN=0           # a signal the routine reads (`sub:`)
uint8 KIND_OUT=1          # a signal it writes (`pub:`): the last value it sent
uint8 KIND_VARIABLE=2     # one of its `variables:`
uint8 kind

string name
# The value as the routine's expressions see it, in their units: true/false,
# a number, "text", a pose as x y z [m] roll pitch yaw [deg]. Empty when
# unknown.
string text
# False: unknown -- a signal never heard or gone stale, an output not sent
# yet, a variable with no value -- which reads false in a condition.
bool known
