# The host's order for the arm's drives: which of the six drivers are on.
# Host -> firmware, topic ~/drives of the firmware's node, RELIABLE.
#
# Contract version 2 (FirmwareInfo.CONTRACT_VERSION): a mask, one bit per
# driver, where version 1 had one bool for all. Two uses:
#
#   ARMING, the power-on protocol: DRIVES_ALL to arm (and to rearm after a
#   stop), DRIVES_NONE to disarm. The host sends HOME after arming.
#   ONE DRIVER BY HAND, from BARC's Status tab -> Advanced: the mask of an
#   armed arm with one bit changed, after a warning, with the arm still.
#   The arm is then not armed for work: the host refuses every motion until
#   the next rearm (DRIVES_ALL).
#
# The firmware boots with every driver OFF (the 74HC595 loaded "all
# disabled" before anything else). It obeys a mask only:
#   - with the arm at rest (no trajectory playing or stopping), and
#   - to turn drivers ON, with the arming checklist passing
#     (ExecStatus.checks_failed == 0) and no stop latched.
# Turning drivers OFF at rest is obeyed, with one exception: while a stop
# holds, J2 and J3 are never cut (they hold the arm wherever it stopped,
# and the host disarms on every stop). An order it does not obey is not an
# error of the topic: ExecStatus.drives keeps saying what the drivers are,
# and checks_failed says why. The same seq again only confirms the order:
# it never turns on what a stop cut since (that takes a new seq).
#
# They also go off without an order: the host's Estop, the button, the
# host silent for 3 s, the CAN bus silent for 3 s (the emergency stop:
# every joint braked at its maximum deceleration, then every driver cut but
# J2 and J3, which hold the arm). After a stop is released they stay as the
# stop left them -- J2 and J3 holding -- until the host sends a new order:
# DRIVES_ALL (the rearm) or, at rest, DRIVES_NONE.
#
# REPEATED like the Estop: the host sends the current mask again twice a
# second while any driver is on, so a firmware that rebooted or reconnected
# does not stay powered by an order it no longer has, nor unpowered by one
# it lost.

uint8 DRIVES_NONE=0       # every driver off: disarmed
uint8 DRIVES_ALL=63       # J1..J6 on: armed (bits 0..5)

uint8 mask                # bit j (0..5) = driver of joint_(j+1) on

uint32 seq                # grows with every new order, also across restarts
                          # of the host's node; an order with a lower seq
                          # than the last one obeyed is ignored, as for the
                          # Estop. The same seq again is the same order.
