# Everything the watchdog can see wrong right now, not just the worst of it.
#
# WHY THIS EXISTS
# All checks run and are listed: a short circuit would hide every fault behind
# the first. An arm past its travel would keep a silent node from ever being
# evaluated, and an interface asking "how many alarms are there" could only
# invent the answer.
#
# What the watchdog RAISES through `mode_manager/raise_alarm` is one alarm, the
# first of this list in priority order, and whether the arm may move is decided
# on that one alone. This list is for reporting, never for deciding.
#
# LATCHED, so a screen that opens later still learns what is wrong. An empty
# list is a real answer -- nothing is wrong -- and is published as such rather
# than by saying nothing.

std_msgs/Header header

Alarm[] alarms            # in priority order; the first is the one raised
