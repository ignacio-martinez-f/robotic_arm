# One condition the watchdog has detected, on its own.
#
# The system's alarm state -- the one that decides whether the arm may move --
# still travels in SystemState, and still carries exactly one. This is the
# separate question of WHAT ELSE is true at the same time.
#
# THE CODES ARE NOT REDEFINED HERE, and that is deliberate. `cause` takes the
# ALARM_* values and `severity` the SEVERITY_* values, both from SystemState,
# which is where the state machine reads them. Copying the constants into this
# file would make two lists that have to agree for ever, and one day they would
# not: a renumbered code would keep compiling and start meaning something else.
#
#     from barc_interfaces.msg import SystemState
#     if alarma.cause == SystemState.ALARM_TILT: ...

uint8 cause               # SystemState.ALARM_*
uint8 severity            # SystemState.SEVERITY_*   -- NOTICE restricts nothing
string detail             # what happened this time: the joint, the node, the angle
string action             # what the operator has to do about it
