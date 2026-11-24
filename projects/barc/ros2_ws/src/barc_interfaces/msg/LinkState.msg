# Published by link_manager, LATCHED (TRANSIENT_LOCAL, RELIABLE, KEEP_LAST 1),
# and republished on every change. It says which port the program is working
# through and how far the connection has got.
#
# link_manager is the only node that starts and stops an executor -- Gazebo, or
# the micro-ROS agent -- so "who brought the simulator up" is answered with one
# name, the same way "who moved the arm" is. Everybody else only reads this:
# mode_manager derives NO_PORT and DISCONNECTED from it, the GUI paints it, and
# neither decides anything. A late joiner gets the last one, which is the point
# of latching a state; subscribers must match the publisher's QoS or they
# silently receive nothing.
#
# There are two situations with no arm, and they are two different things:
#
#   port NONE, phase NO_PORT    nobody chose a port. Nothing is missing; what
#                               is left to do is choose. Not a fault.
#   port set,  phase != CONNECTED
#                               a port was asked for and does not answer: it
#                               is still coming (CONNECTING), it was lost
#                               (LINK_LOST) or the attempt gave up (FAILED).
#                               The port stays chosen, and link_manager keeps
#                               working to get back through it.
#
# CONNECTED needs both the port's stack up AND /link_ok true. If /link_ok falls
# while CONNECTED the phase goes to LINK_LOST without touching the stack: the
# intention is still to be connected, it is the link that is missing.

uint8 PORT_NONE=0
uint8 SIM=1
uint8 USB=2
uint8 WIFI=3
uint8 port                # the chosen one. NONE while nothing is chosen, AND
                          # during DISCONNECTING: the decision to leave the port
                          # is already taken when Close is pressed, so closing
                          # reads as "no port, closing X" and not as
                          # disconnected. The name of X travels in `detail`.

uint8 PHASE_NO_PORT=0       # nobody chose; not a failure
uint8 PHASE_CONNECTING=1    # the stack is coming up, or waiting for the arm
uint8 PHASE_CONNECTED=2     # stack up and /link_ok true
uint8 PHASE_LINK_LOST=3     # was connected, lost it, retrying through the same
                            # port; see `attempt`
uint8 PHASE_DISCONNECTING=4 # closing the port; `port` is already NONE
uint8 PHASE_FAILED=5        # the active attempt gave up. The stack is LEFT UP,
                            # so a session that arrives late still counts: what
                            # gives up is the attempt, not the listening.
uint8 phase

uint8 attempt             # attempt of the reconnection ladder in progress:
                          # in LINK_LOST, and in CONNECTING once a start did
                          # not come up and the stack is being raised again;
                          # 0 otherwise
uint8 max_attempts        # link_manager's max_attempts parameter: LINK_LOST,
                          # or a start that does not come up, gives up into
                          # FAILED after this many. Published so
                          # the screen can say "attempt N of M" without a
                          # hard-coded M that lies the day the parameter
                          # changes.
string detail             # the step in progress, in English, e.g. "waiting
                          # for move_action", "closing the SIM port".
                          # During DISCONNECTING it is the only place the
                          # closing port is named.

LinkPort[3] ports         # what each port offers on this machine. Index is
                          # port - 1: 0 SIM, 1 USB, 2 WIFI. Always all three,
                          # available or not, so the unavailable ones can be
                          # shown in grey with their reason.
string active_option      # the option the port was opened with (a
                          # LinkOption.value), ALREADY RESOLVED: opened with
                          # the default (option empty), it is the default's
                          # name, "arm_world.sdf", so the screen shows what is
                          # open and not "-- choose --". Empty while no port is
                          # set, and for a stack adopted at birth, whose option
                          # nobody told this link_manager.

# One connection is one session. The nodes that are not restarted with
# the port -- the GUI, mode_manager -- keep things derived from time across
# connections (a tf buffer, RViz's clock, the last joints seen), and those rot
# when the port changes under them: a new Gazebo is a new clock. `session` is
# the formal "this is a new one", the same for every port.
uint32 session            # 0 = no session yet. link_manager adds 1 every time
                          # the phase reaches CONNECTED, after the clock nodes
                          # were restarted, so the first connection is 1. A
                          # node that sees it CHANGE empties what depends on
                          # time; what is a decision (the stop latch, the base
                          # mode, the work zeros, the tool, the library)
                          # survives it. Compare for change, not for growth: a
                          # link_manager that restarts counts from 0 again.

bool reloading            # the stack is being given another tool: move_group
                          # relaunched and, in the simulator, the arm spawned
                          # again. CONNECTED all along (it is not a loss), and
                          # mode_manager holds TOOL_CHANGE until it is false:
                          # a planner that already answers with the new tool
                          # beside an arm whose controllers are not back yet
                          # is not ready to move.
