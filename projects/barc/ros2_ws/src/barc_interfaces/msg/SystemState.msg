# Published by mode_manager. It is the single source of truth for what the
# system is doing and what it will accept right now.
#
# mode_manager AUTHORISES, it never commands motion: this message says what is
# allowed, and motion_controller is the only node that turns an allowed command
# into movement. Every other node reads this to know whether to offer a control
# or grey it out (the GUI), or whether to forward an input at all (input_router).

std_msgs/Header header

# ---------------- Execution state ----------------
# This is a STATE, not a mode an operator selects. It says what the arm is
# DOING, the way a CNC controller reports Idle / Run / Jog, and IDLE is the base
# state everything returns to.
#
# JOG, MOVE and AUTO are entered BY ASKING FOR THE WORK, never by asking for the
# state: send a jog step and the arm is in JOG until the step finishes, then it
# is IDLE again. Nobody authorises MOVE and then moves; that would make the
# state a permission granted in advance and leave it lying around after the work
# was done. They end on their own, and STOP ends them early.
#
# TEACH is the exception, and the only session state: it is entered and left
# deliberately, because "I am teaching a routine" cannot be inferred from a
# movement. See base_mode below.
#
# JOG and MOVE stay separate because their RISK differs, not their name: in JOG
# the travel is bounded by the operator's gesture, in MOVE the arm is given a
# destination and crosses the workspace on its own.
uint8 MODE_IDLE=0        # base state: holding position, ready to accept work
uint8 MODE_JOG=1         # an increment is running, bounded by the gesture
uint8 MODE_MOVE=2        # one destination is running: joints, pose or waypoint
uint8 MODE_AUTO=3        # a stored routine is running
uint8 MODE_ESTOP=4       # stop that somebody ASKED for; rearm and carry on
uint8 MODE_ALARM=5       # fault the system DETECTED; see alarm_cause
uint8 MODE_TEACH=6       # teaching session: jog and save points, no routine runs
uint8 MODE_ARRIVED=7     # just finished a goal: a short hold before IDLE
uint8 MODE_UNREACHABLE=8 # the last goal could not be reached: a short hold,
                         # same as ARRIVED and for the same reason -- a result
                         # that only lives in the log is a result nobody reads.
                         #
                         # It is a WARNING, not an alarm: this says the
                         # request could not be met, not that something broke.
                         # The arm is fine and alarm_cause stays ALARM_NONE.
                         # It holds like ARRIVED does -- nothing new is accepted
                         # while it is being read -- so three clicks in a row do
                         # not stack three goals before the first is seen.
                         #
                         # NOT DECORATION. Nothing is authorised during this
                         # hold -- no jog, no goal, no routine -- and that is
                         # why it is a state and not a sign painted on the
                         # screen: a window saying "arrived" while the system
                         # still takes orders would be lying about the one
                         # thing that matters before touching a button.
                         #
                         # It exists because the end of a move and rest look
                         # alike: the arm would go from MOVING to IDLE in one
                         # frame, with no way to see that the goal was reached
                         # rather than cancelled.
uint8 MODE_NO_PORT=9     # nobody has chosen a port. Nothing is missing and
                         # nothing has gone wrong: what is left to do is to
                         # choose one and press Open. Grey on the screen.
uint8 MODE_DISCONNECTED=10
                         # a port was asked for and the arm does not answer
                         # through it: the connection is still coming
                         # (CONNECTING), it was lost (LINK_LOST) or the attempt
                         # gave up (FAILED). The way out is to wait for the
                         # reconnection, fix the cable, or close the port and
                         # try another.
                         #
                         # TWO MODES AND NOT ONE, for the same reason ESTOP and
                         # ALARM are two with the same permissions: what sets
                         # them apart is who caused it and what the way out is.
                         # One mode with two texts would paint "you have not
                         # chosen" and "what you chose does not answer" in the
                         # same colour, and the colour of the banner is the
                         # first thing anybody reads.
                         #
                         # Both are derived by mode_manager from /link_state
                         # (link_manager), never selected: no /link_state yet,
                         # or port NONE, is NO_PORT; a port set with a phase
                         # other than CONNECTED is DISCONNECTED. They OUTRANK
                         # everything, ALARM and ESTOP included: with no link
                         # nothing is known about the arm, and showing a stop
                         # or an alarm would claim something nobody can see.
                         # The latch and the alarm survive underneath and come
                         # back on reconnection; status_message says so in the
                         # meantime. All three allow_* are false in both.
uint8 MODE_TOOL_CHANGE=11
                         # the tool changed and the planner does not have it
                         # yet: move_group is being relaunched with the new
                         # TCP. Nothing is authorised until it has it, the way
                         # nothing is while the arm moves: a plan made now
                         # would be for the tool that came off. Only the stop
                         # gets through. Derived by mode_manager from
                         # /execution_state (motion_controller compares the
                         # planner's TCP with the one the tool declares), never
                         # selected. Ends on its own when the two agree; one
                         # that lasts tool_change_timeout becomes an alarm.
uint8 MODE_DISABLED=12
                         # connected, and the arm's drives are off (DISARMED in
                         # the interface): the first state of every connection,
                         # and the one the operator leaves the arm in. Nothing
                         # is authorised. ENABLE (the strip at the bottom of the
                         # link panel, the door's `enable`) arms it: drives on,
                         # the arm HOME, the tool to its `initial`; DISABLE
                         # takes it to its rest posture first and then turns
                         # them off. A released stop leaves the arm here, J2
                         # and J3 still holding it; ENABLE again is the rearm
                         # (see rearm_due). A driver set by hand leaves it here
                         # too (see drivers_by_hand).
                         # Outranked by ALARM, ESTOP and TOOL_CHANGE, which say
                         # more about what to do; a tool may be changed in it.
uint8 mode

# The state the system RETURNS TO when the current activity ends: IDLE or TEACH.
#
# Read this, not `mode`, to decide which panel to show or which pendant profile
# to load. Jogging inside a teaching session honestly reports mode JOG for as
# long as the arm moves, and a GUI keyed on `mode` would tear its teach panel
# down and rebuild it on every nudge of the stick. `mode` is for the header;
# base_mode is for the interface.
uint8 base_mode

# ESTOP vs ALARM is about who called it. An estop was requested, so rearming is
# an operator decision. An alarm means something is wrong: clearing it without
# fixing the cause would paper over the fault, and whatever detected it will
# simply raise it again on the next check.

# ---------------- Alarm code ----------------
# Meaningful while it is not ALARM_NONE. A blocking severity puts mode in
# MODE_ALARM; a NOTICE carries its cause with the mode unchanged.
#
# Numbered like a GRBL alarm, and for the same reason: an operator staring at a
# stopped machine needs to know WHICH fault it is and WHAT TO DO about it, not
# just that something went wrong. Every alarm therefore travels as three things:
# a stable number to look up and report, the specific detail of this occurrence,
# and the action that clears it.
#
#   ALARM:1  base tilt
#   ALARM:2  joint outside its travel
#   ALARM:3  encoder mismatch (steps lost)
#   ALARM:4  homing/SYNC failed
#   ALARM:5  routine holds unreachable points
#   ALARM:6  other, see the detail
#   ALARM:7  a joint's encoder reads nothing
#   ALARM:8  the encoder bus is down
#   ALARM:9  a driver is off when it should not be
#   ALARM:10 a routine failed (its logic said so, or could not go on)
uint8 ALARM_NONE=0
uint8 ALARM_TILT=1              # the base tipped past its threshold (MPU6050)
uint8 ALARM_JOINT_LIMIT=2       # a joint is outside its designated travel.
                                # Detectable even with the driver unpowered:
                                # the encoder sits on the joint axis, not on
                                # the motor, so a joint pushed by hand still
                                # reports its true position.
uint8 ALARM_ENCODER_MISMATCH=3  # commanded and measured have diverged: steps lost
uint8 ALARM_HOMING_FAILED=4     # homing or SYNC did not converge
uint8 ALARM_ROUTINE_INVALID=5     # a routine point falls outside the current limits,
                                # typically a routine taught before the model changed
uint8 ALARM_OTHER=6             # see alarm_detail
uint8 ALARM_ENCODER_LOST=7      # a joint reports no reading at all. Different
                                # from a MISMATCH, which means the reading and
                                # the command disagree: here there is nothing to
                                # compare. Remedy is that joint's connector.
uint8 ALARM_ENCODER_BUS=8       # the node that reads the encoders went quiet,
                                # so every joint is blind at once. Remedy is the
                                # bus, not any one joint -- and telling those
                                # two apart is most of what an alarm is for.
uint8 ALARM_DRIVER_FAULT=9      # a driver that SHOULD be enabled is not.
                                # Deliberately not "disabled": disabled is the
                                # normal state under an estop, and alarming on
                                # it would put an alarm on top of every stop.
uint8 ALARM_ROUTINE_FAILED=10   # a routine failed: a `fail:` step, a wait_until
                                # out of time with no on_timeout, an expression
                                # that could not give a value. The detail names
                                # the routine, the step and why. A stop in the
                                # form of an alarm (the owner, 2026-12-03): the
                                # arm halts, power kept, until it is cleared.
uint8 alarm_cause

# ---------------- What the alarm DOES ----------------
# Not every fault deserves the same response, and getting this wrong is not a
# matter of taste. The categories are IEC 60204-1's.
#
# The one that is missing matters most: nothing here de-energises EXCEPT the
# arm actually going over. De-energising a gravity-loaded joint to protect
# somebody can create the hazard it meant to prevent -- the arm falls. A lost
# encoder is serious for the machine and dangerous to nobody, so it stops the
# arm and leaves it holding.
#
# DEENERGISE exists for exactly one situation: the base past its tipping point.
# There, holding position is a fiction -- the assembly is going over on gravity,
# the motors are being back-driven, and staying energised damages them without
# helping anyone. It is also the one hazard the system can see and a person
# cannot, which is what the estop button is for.
#
# If you are adding an alarm and reaching for DEENERGISE, the answer is almost
# certainly HALT.
# The numbering is not in order of severity, and that is deliberate: HALT is
# ZERO so that it is what an unset field means. A uint8 defaults to 0, and a
# caller who forgets this must end up stopping the arm, never silencing a fault.
# Compare with SEVERITY_RANK in mode_manager, never with < and >.
uint8 SEVERITY_HALT=0        # controlled stop NOW, power kept   (cat. 2)
uint8 SEVERITY_NOTICE=1      # shown and logged; nothing is blocked
uint8 SEVERITY_BLOCK=2       # start nothing new; what is running may finish
uint8 SEVERITY_DEENERGISE=3  # power removed, rearm required     (cat. 0)
uint8 alarm_severity

string alarm_detail             # what happened THIS time: the joint and angle,
                                # the routine and point. In English.
string alarm_action             # what the operator has to do before it clears.
                                # In English. Carried rather than looked up in
                                # the GUI, so the two can never fall out of step.

# ---------------- Authorised input source ----------------
# WHAT IT CARRIES TODAY: the kind of source the current state implies, looked up
# in a table indexed by `mode` (SOURCE_FOR_MODE, mode_manager). JOG, MOVE and
# TEACH all map to SOURCE_GUI, so a jog done with the pendant travels as
# SOURCE_GUI, and SOURCE_JOY is emitted by nobody in the workspace.
#
# It is NOT the arbitration between the pendant and the GUI. That one exists and
# works, but it lives in input_router._holder -- last active source wins, and
# holds the arm for owner_hold after the last step -- and it never leaves that
# node, which is also the only node that can see which peripheral is being
# touched. Nor could this field carry it as things stand: TriggerAction has no
# origin field, so every action that arrives through ~/ui_action is one and the
# same claimant, pendant buttons included.
#
# Making it true means giving the requests an origin and letting input_router
# publish who holds the arm. That is pending work, not an oversight, and the
# constants stay as they are so the numbers are still free when it is done.
uint8 SOURCE_NONE=0
uint8 SOURCE_GUI=1
uint8 SOURCE_JOY=2
uint8 SOURCE_ROUTINE=3     # motion_controller playing back a loaded routine
uint8 authorised_source

# ---------------- What is allowed right now ----------------
# Derived from system HEALTH and from whether the arm is already busy, not from
# a mode granted in advance. Kept explicit so a node never has to re-derive the
# policy: it asks, it does not guess.
#
# These say which KINDS of motion are authorised, not whether one may start this
# instant. While something runs, ITS flag stays true and the other two go false:
# motion_controller rereads its own flag between the segments of a routine, so
# clearing it would make a running routine revoke itself halfway through.
#
# Whether a SECOND request of the same kind may start is settled inside
# motion_controller, which claims the arm under a lock. Mutual exclusion needs
# an instant, and a topic is always at least one message behind. For greying out
# a control, read motion_active.
bool allow_jog
bool allow_goal
bool allow_routine

# ---------------- Live status ----------------
bool motion_active        # a goal or routine is executing
# ---------------- The estop, and who can clear it ----------------
# One latched state with TWO SOURCES. The task at the arm is identical either
# way -- de-energise the drivers and stop -- and only the propagation differs:
# the physical button reaches the firmware directly, without ROS, while a
# virtual one travels mode_manager -> system_watchdog -> firmware. That is why
# the fast path is never the ROS path and the ROS path never has to be fast: the
# button is resolved in hardware, and a virtual stop is pressed by a human whose
# reaction time dwarfs a topic hop.
#
# THE LATCH IS ITS OWN STATE, not a function of the two flags below (the
# owner, 2026-11-30): either source raises it; the button's release lowers a
# stop the button holds, and `rearm` (the strip's "Liberar paro") lowers a
# virtual one. The virtual stop follows the button: pressed while a virtual
# stop holds, the button takes command (estop_sw falls), and a virtual stop
# asked for while the button is down is ignored. Released, nothing restarts:
# the arm is DISABLED, and arming it again (the rearm) is a deliberate act --
# the reset ISO 13850 asks for, against a mushroom released by whoever is
# closest.
#
# The flags below are the SOURCES: they say where the stop came from, and each
# one governs what it takes to get out of it.
bool estop_latched        # the stop itself. Read this to decide
bool estop_hw             # the physical button. Mirrored from what the arm
                          # reports; ROS never writes it. Clears only when the
                          # button is released, which releases the stop. While
                          # it is DOWN `rearm` refuses: it clears estop_sw,
                          # says the button is still down and leaves the latch
                          # up, because releasing a physical latch from a
                          # screen would tell an operator the machine is ready
                          # with the mushroom still down.
bool estop_sw             # asked for from the GUI or the pendant. Those two are
                          # deliberately NOT distinguished: nothing downstream
                          # cares which screen or which thumb it came from. The
                          # only distinction that matters is whether clearing it
                          # needs somebody to walk to the machine.

# For system_watchdog: a virtual estop is commanded by watching estop_sw
# here, not by a service. And what the arm REPORTS is the
# truth about the drivers -- do not assume the order arrived. Which joints
# de-energise is firmware policy and must never travel as a ROS message: J2 and
# J3 hold the arm against gravity, and a stale config that dropped them would
# turn a safety stop into a fall.
# ---------------- The drives, and the first HOME ----------------
# The power-on protocol (ARCHITECTURE.md, "Enabling the arm"): connect, ENABLE
# -- drives on, and HOME at once -- work, DISABLE -- to the rest posture, drives
# off. The real arm with its drives off falls under its own weight, and comes
# to rest wherever its links stop it, as often as not past the soft limits; so
# until the first HOME after enabling, the soft limits are not applied: the
# first HOME goes straight in joint space, unplanned (MoveIt refuses a start
# outside the limits), and a joint out of its travel is not an alarm yet. From
# that HOME on they hold. A stop, a lost or closed port and DISABLE all leave
# both false.
bool drives_enabled       # the arm is armed: the arming (or the rearm) done,
                          # every driver on (MODE_DISABLED when false).
                          # Energised is not armed (the owner, 2026-12-01):
                          # drivers by hand, all six on included, leave it
                          # false, and `drives` may then be 63
uint8 drives              # the drivers ordered on, one bit per joint (bit j =
                          # joint_(j+1)): 63 when armed, 0 when disarmed (a
                          # stop included), the mask set by hand when
                          # drivers_by_hand (mode_manager ~/set_driver). What
                          # the firmware does about it is in /arm_readiness
                          # (J2 and J3 still holding after a stop).
bool rearm_due            # the stop was released on an arm that was armed:
                          # it stays DISABLED, and its next arming is the
                          # REARM (the same protocol as the first arming,
                          # only its name differs on the screen)
bool drivers_by_hand      # a driver was changed by hand (armed or disarmed):
                          # the arm is DISABLED with SystemState.drives as set
                          # by hand, and every motion is refused; arming
                          # (the rearm) turns every driver on
bool homed                # the first HOME since enabling is done: the soft
                          # limits hold. While false only HOME is authorised.
bool link_ok              # the bridge to the arm is alive (system_watchdog)
string active_frame       # reference frame for jog and cartesian goals
string status_message     # short reason for the GUI header, in English

# THE WORK ORIGIN, the machine's equivalent of a CNC work offset.
#
# Where the operator pressed "set zero". Everything that shows coordinates can
# then offer the same two readings a CNC offers: absolute, measured from the
# base, and relative, measured from here.
#
# IT LIVES HERE AND NOT IN AN INTERFACE, and that is the whole point. A zero
# that only one screen knew about would have the pendant and the screen
# disagreeing about where the arm is, and a `goto 0,0,0` would not go to the
# zero anybody marked. Published, every interface reads the same one.
#
# A FRAME, NOT ONLY A POINT. Each zero has an origin and, when it was marked
# with the TCP's orientation, axes of its own: then WPos, goals and the jog in
# the work space follow the part's axes. Marked without it, the axes are those
# of base_link, the usual case for a level table.
#
# mode_manager publishes each space as a TF frame (machine_zero, work_1 ..
# work_N; see work_frame below), so motion is resolved through TF and not by
# sums repeated in every node: input_router sends a goal written in the active
# space with that frame in its header. With the active origin unset the goal is
# refused rather than silently sent as absolute.
#
# THERE ARE SEVERAL, like a milling machine's G54..G59, plus the absolute
# one. A single one would mean marking again every time the part or the face
# changes, and whoever has to mark again ends up not marking.
uint8 WORK_SPACE_ABSOLUTE=0   # WPos0: the TCP at HOME, which is never marked
uint8 WORK_SPACES=3           # how many relative ones there are
                              # TIED TO work_space_set, at the end of the
                              # message: that bool[N] carries the 3 written by
                              # hand because a .msg cannot do arithmetic. They
                              # go up together or not at all: raising only
                              # this one leaves a space that can be selected
                              # and whose "marked" flag does not fit in the
                              # array, and the screen would read past its end.
uint8 WORK_SPACE_MACHINE=4    # MPos: the FLANGE from the machine zero. Goals
                              # written in it place the flange, not the TCP
uint8 WORK_SPACE_BASE=5       # BPos: the TCP from base_link
uint8 active_work_space       # 0 = WPos0, 1..WORK_SPACES = WPos N, then MPos
                              # and BPos. Ordered as an interface lists them.

# WPOS0, THE TCP ORIGIN, THE DEFAULT SPACE: its zero is where the fitted
# tool's TCP is with every joint at zero, with base_link's axes. (HOME bends
# the wrist with the tool level, so at HOME it reads a few mm, not 0.)
# It follows the tool: fitting another moves it by the change of TCP. With no
# tool it is the machine zero. Never marked by hand.

# THE MACHINE ZERO: where the FLANGE (the FCP, end_efector) is with every
# joint at its zero. The flange and not the TCP, so it is the same place with
# any tool fitted, or none: MPos reads 0 0 0 at home whatever is on the arm.
# It is the origin of the absolute space, and it is not the origin of
# base_link: base_link sits on the waist axis, inside the machine, and is not a
# place the arm can go. Its axes are base_link's.
float64[3] machine_origin      # x, y, z in base_link                       [m]

# The origin of the ACTIVE space, already chosen, so whoever does the sums
# does not have to index anything or know how many there are. With the
# absolute space active it is the machine zero; with a relative one, the zero
# marked in it.
float64[3] work_origin        # x, y, z of the active zero, in base_link   [m]
                              # (for WPos0, the TCP at HOME)
float64[4] work_orientation   # its axes, quaternion x, y, z, w in base_link;
                              # 0 0 0 1 when marked without orientation
bool work_origin_set          # whether the ACTIVE space can be worked in:
                              # always, since WPos1..3 follow the TCP origin
                              # until a zero is marked in them
string work_frame             # the active space's TF frame: work_0 for WPos0,
                              # work_N for WPos N

# Which of the relative spaces are marked, so a screen can show that number 2
# is empty without selecting it to find out. Indexed from 0 = relative 1: the
# absolute space has no slot because it is never marked.
#
# THE 3 IS WORK_SPACES, copied by hand: the size of a .msg array cannot be a
# constant. If it changes up there it has to change here in the same edit,
# because nothing checks it, neither at build time nor at run time.
bool[3] work_space_set
