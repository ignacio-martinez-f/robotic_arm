# What the arm's firmware is doing with the trajectory it holds. Firmware ->
# host, topic ~/exec_status of the firmware's node, RELIABLE, at 20 Hz AND on
# every change of state or error.
#
# It is the only flow control there is. The host sends a TrajectoryChunk only
# when free_slots has room for a whole one and samples are left; it keeps no
# copy of the ring and retransmits nothing of its own. The reliable topics
# already resend while the micro-ROS session lives, and if the session drops
# the ring runs dry, the firmware stops the arm and says so here: recovery is
# the same as for any failed goal, which is to plan again.
#
# The fixed rate is also a heartbeat. Status that stops arriving means the
# link, not the arm, has gone quiet, and the host fails the goal on that
# silence rather than wait for a sample count that will never move.
#
# Both indices are COUNTS within trajectory_id, so they need no "nothing yet"
# value: 0 before the first sample, and the goal is done when executed_index
# reaches the trajectory's length with the state back at HOLDING.

uint32 trajectory_id      # the trajectory these numbers are about; the last
                          # one accepted. 0 = none since boot or since CLEAR.
uint32 executed_index     # samples already played = index of the next one to
                          # play. The host's progress feedback.
uint32 loaded_index       # samples received = the first_index the next chunk
                          # must carry. Anything else is dropped.
uint16 free_slots         # samples the ring can take now:
                          # ring_capacity - (loaded_index - executed_index)
                          # while a trajectory is loaded; the whole ring once
                          # it has been emptied.
uint16 ring_capacity      # size of the ring, in samples, fixed at boot.
                          # Reported so the host does not hard-code it.

# One trajectory goes IDLE -> FILLING -> PLAYING -> HOLDING, through STOPPING
# when it is cut short. There is one way to cut a trajectory short: the
# playback clock slows down over the samples already in the ring, so the arm
# brakes ALONG its path, as fast as each joint's braking acceleration allows
# and no faster -- 90 % of the limits in BARC's joint_limits.yaml, a table
# the firmware keeps. No fixed time: a slow motion stops sooner, a fast one
# takes longer. Then the ring is emptied and the position held. The braking
# lives here and not on the host because only the firmware can apply it
# without the link's latency. The emergency stop is the one exception, not
# along the path: see `stop` below.
uint8 STATE_IDLE=0        # nothing loaded: after boot, after CLEAR, or once
                          # a stop is released
uint8 STATE_FILLING=1     # samples arriving, below the start fill and no
                          # `last` mark yet; the arm has not moved
uint8 STATE_PLAYING=2     # moving, following the ring with its own clock
uint8 STATE_STOPPING=3    # running the stop ramp; `error` says why
uint8 STATE_HOLDING=4     # still, holding the last position reached, the
                          # ring empty. Where a trajectory ends, finished or
                          # not; `error` tells the two apart.
uint8 state

# Why the trajectory ended, when it did not end well. It stays set while
# HOLDING, so a host that missed the transition still reads the reason, and
# is cleared when the next trajectory starts or by CLEAR.
uint8 ERROR_NONE=0        # nothing wrong: playing, or played to the end
uint8 ERROR_UNDERRUN=1    # the ring ran dry before the `last` mark: the host
                          # fell behind or the session was lost
uint8 ERROR_STOPPED=2     # the host asked for it (ExecCommand STOP)
uint8 ERROR_ESTOP=3       # an emergency stop cut it: the physical button
                          # or the host's Estop, `stop` says which. The one
                          # case NOT along the path: within one period every
                          # joint brakes on its own at its maximum
                          # deceleration, then the drives are cut (all but
                          # J2 and J3), whether ROS listens or not.
uint8 ERROR_REJECTED=4    # a chunk broke the contract (period changed or
                          # 0, count 0 or above SAMPLES_PER_CHUNK, more
                          # samples than free_slots, a new trajectory whose
                          # first chunk does not start at 0); the firmware
                          # stops rather than play a trajectory with a hole.
uint8 error

uint16 period_ms          # the period of the trajectory held, echoed from
                          # its chunks; 0 while IDLE

# The arm's emergency stop, whoever or whatever caused it. `error` is about
# the trajectory; this is about the arm. While it is not STOP_NONE the arm
# is HOLDING with the ring empty, every chunk that arrives is dropped (not
# REJECTED: this field already says why) and the drives are cut (every one
# but J2 and J3, after braking each joint at its maximum deceleration). The
# sources are bits, latched apart, because each one goes only by itself:
# the host's Estop with engage false clears STOP_HOST; only the button,
# once released, clears STOP_BUTTON; the two silences clear when their
# link speaks again. With every source gone the arm is back to IDLE with
# its drives as the stop left them: only the host's Drives with DRIVES_ALL
# (the rearm) energises them again, and the host sends HOME. Nothing
# resumes on its own.
uint8 STOP_NONE=0         # no stop: the arm may move
uint8 STOP_BUTTON=1       # the physical button is pressed
uint8 STOP_HOST=2         # the host's Estop holds
uint8 STOP_BOTH=3         # button and host; the values are bits
uint8 STOP_HOST_SILENT=4  # contract 2: the host was silent for 3 s (no
                          # Drives repeat, no session); the firmware stopped
                          # on its own, a SILENT stop: braked, no driver cut.
                          # Cleared when the host is heard again.
uint8 STOP_CAN_SILENT=8   # contract 2: the CAN bus to the encoders' node was
                          # silent for 3 s: a silent stop too. Cleared when
                          # the two boards agree the link is back.
uint8 STOP_FOLLOWING=16   # contract 2: a joint does not follow its order --
                          # commanded to move, its encoder does not see it
                          # (the closed loop's following error). A silent
                          # stop; ArmFault FAULT_FOLLOWING names the joint.
                          # Cleared by the host's release of the stop.
uint8 stop

uint8 drives              # contract 2 (version 1: bool energised): bit j
                          # (0..5) = the driver of joint_(j+1) is energised,
                          # as the firmware drives it now. Drives.DRIVES_ALL
                          # when armed; after an emergency stop, J2 and J3
                          # only (bits 1 and 2); 0 at boot.

# Contract 2: the arming checklist, the checks that FAIL now (0 = every
# check passes, the arm may be armed). The firmware refuses Drives that
# turn drivers on while any bit is set. A bitmask of named checks, so that
# a new check is a new constant, never a change of layout; a host that
# does not know a bit still sees that the list is not empty.
uint32 CHECK_CAN=1           # the CAN bus to the node is healthy
uint32 CHECK_NODE=2          # the node answers with this firmware's
                             # CAN_PROTOCOL_VERSION
uint32 CHECK_ENCODERS=4      # every encoder is reading
uint32 CHECK_DRIVERS=8       # the drivers are in the state ordered
uint32 CHECK_TILT=16         # the tilt is within its limits
uint32 CHECK_CONFIG=32       # the configuration in flash is valid
uint32 CHECK_STOP=64         # no stop latched (`stop` is STOP_NONE)
uint32 checks_failed
