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
# when it is cut short. There is one way to stop, whatever the reason: a
# velocity ramp from 1 to 0 applied to the playback clock over the samples
# already in the ring, so the arm brakes ALONG its path; then the ring is
# emptied and the position held. The ramp lives here and not on the host
# because only the firmware can apply it without the link's latency.
uint8 STATE_IDLE=0        # nothing loaded: after boot or CLEAR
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
uint8 ERROR_ESTOP=3       # the physical stop was pressed. Firmware policy,
                          # and the one case WITHOUT the ramp: the stop acts
                          # on the drives directly, whether ROS listens or not.
uint8 ERROR_REJECTED=4    # a chunk broke the contract (period changed or
                          # 0, count 0 or above SAMPLES_PER_CHUNK, more
                          # samples than free_slots, a new trajectory whose
                          # first chunk does not start at 0); the firmware
                          # stops rather than play a trajectory with a hole.
uint8 error

uint16 period_ms          # the period of the trajectory held, echoed from
                          # its chunks; 0 while IDLE
