# The host's order for the arm's drives: which of the six drivers are on.
# Host -> firmware, topic ~/drives of the firmware's node, RELIABLE.
#
# Contract version 2 (FirmwareInfo.CONTRACT_VERSION): a mask, one bit per
# driver, where version 1 had one bool for all. Two uses:
#
#   ARMING, the power-on protocol: DRIVES_ALL to arm (and to rearm after a
#   stop), DRIVES_NONE to disarm. The host sends HOME after arming.
#   DRIVERS BY HAND, from BARC's Status tab -> Advanced: one driver or all
#   six on or off, after a warning, with the arm still. ENERGISED IS NOT
#   ARMED (the owner, 2026-12-01): armed is BARC's state (HOME done, motion
#   accepted); the drivers by hand, all six included, leave BARC DISABLED
#   and it refuses every motion until the next arming. The board does not
#   tell them apart: it obeys the mask (master-slave).
#
# The firmware boots with every driver OFF (the 74HC595 loaded "all
# disabled" before anything else). It obeys a mask only:
#   - with the arm at rest (no trajectory playing or stopping), and
#   - to turn drivers ON, with the arming checklist passing
#     (ExecStatus.checks_failed == 0) and no stop latched.
# Turning drivers OFF at rest is obeyed. While ANY stop holds no order
# changes anything (the host disarms on every stop): the drivers stay as
# the stop left them. An order it does not obey is not an error of the
# topic: ExecStatus.drives keeps saying what the drivers are, and
# checks_failed says why. The same seq again only confirms the order: it
# never turns on what a stop cut since (that takes a new seq).
#
# Some go off without an order (the owner, 2026-11-30): the button and the
# host's Estop brake every joint at its maximum deceleration and then cut
# every driver but J2 and J3, which hold the arm. A SILENT stop -- the host
# silent for 3 s, the CAN bus silent for 3 s -- brakes the same way and
# cuts NOTHING: it is a loss of information, not a physical risk. After a
# stop is released the drivers stay as it left them until the host sends a
# new order: DRIVES_ALL (the arming, which only energises) or, at rest,
# DRIVES_NONE (the disarm, the one order that cuts them all).
#
# REPEATED like the Estop: the host sends the current mask again twice a
# second while any driver is on, so a firmware that rebooted or reconnected
# does not stay powered by an order it no longer has, nor unpowered by one
# it lost.

uint8 DRIVES_NONE=0       # every driver off
uint8 DRIVES_ALL=63       # J1..J6 on (bits 0..5): the arming's mask, and also
                          # every driver on by hand (not armed: BARC's state)

uint8 mask                # bit j (0..5) = driver of joint_(j+1) on

uint32 seq                # grows with every new order, also across restarts
                          # of the host's node; an order with a lower seq
                          # than the last one obeyed is ignored, as for the
                          # Estop. The same seq again is the same order.
