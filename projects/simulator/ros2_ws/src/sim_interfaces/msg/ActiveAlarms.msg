# Everything the watchdog can see wrong right now, not just the worst of it.
#
# WHY THIS EXISTS
# The watchdog used to stop looking at the first thing it found -- the checks
# were chained with `or`, so an arm past its travel meant a silent node was
# never even evaluated. Only one condition ever reached anybody, and an
# interface asking "how many alarms are there" could only invent the answer.
#
# So it looks at all of them and says all of them, here. What it RAISES through
# `mode_manager/raise_alarm` is unchanged: still one, still the first in
# priority order, so the decision about whether the arm may move is made exactly
# as it was. This is for reporting, never for deciding.
#
# LATCHED, so a screen that opens later still learns what is wrong. An empty
# list is a real answer -- nothing is wrong -- and is published as such rather
# than by saying nothing.

std_msgs/Header header

Alarm[] alarms            # in priority order; the first is the one raised
