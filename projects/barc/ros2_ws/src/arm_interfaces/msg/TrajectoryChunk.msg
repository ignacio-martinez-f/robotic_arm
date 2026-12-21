# A piece of a trajectory on its way to the arm's firmware. Host -> firmware,
# topic ~/trajectory_chunk of the firmware's node, RELIABLE.
#
# Neither the USB cable nor WiFi can carry a control loop at motor rate, so the
# arm does not follow set-points: it keeps a ring of samples and plays them
# back with its own clock. The host resamples the planned trajectory to a
# fixed period and ships it here, one chunk at a time, only when the ring has
# room for one (ExecStatus.free_slots). The firmware computes nothing about
# the trajectory: it advances an index and interpolates linearly between two
# neighbouring samples at its motor tick.
#
# Samples are numbered from 0 within a trajectory. The firmware appends a chunk
# only when first_index is the next sample it expects (ExecStatus.loaded_index)
# and drops repeated or out-of-order ones without complaint: the host simply
# sends again from loaded_index, so a lost chunk costs one status period, not
# the trajectory.
#
# LAYOUT. Sample-major, joints joint_1..joint_6 in that order, always all six:
#
#     position[s * JOINT_COUNT + j]   sample s (0..count-1), joint j (0..5)
#
# The arrays are FIXED at SAMPLES_PER_CHUNK * JOINT_COUNT = 192 because
# micro-ROS allocates statically: a fixed array is a buffer the firmware
# reserves once at boot, with no length to check and no allocation on the
# path. The price is that a short chunk still travels whole; the unused tail
# (index >= count * JOINT_COUNT) is ignored. One chunk is about 1.5 KB on the
# wire, more than one transport frame, so the firmware's micro-ROS stream
# must be able to hold a fragmented message.

uint8 SAMPLES_PER_CHUNK=32  # 0.32 s at 10 ms: large enough that the chunk
                            # rate stays low over WiFi, small enough that a
                            # ring of 400 samples (4 s at 10 ms) holds several chunks at once
uint8 JOINT_COUNT=6         # joint_1..joint_6; a joint cannot be left out

uint32 trajectory_id      # set by the host, different for every goal, never
                          # 0 (0 is "none" in ExecStatus). A chunk of a new id
                          # starts a new trajectory only while the ring is
                          # IDLE or HOLDING, and must have first_index 0;
                          # while another one is loaded it is dropped: the
                          # host preempts with ExecCommand STOP first.
uint32 first_index        # index of this chunk's first sample in the whole
                          # trajectory
uint16 period_ms          # time between samples, the same in every chunk of
                          # a trajectory. The firmware plays at this period;
                          # a chunk that changes it is refused (REJECTED).
bool last                 # this chunk ends the trajectory. Playback starts
                          # when the ring reaches its start fill OR this mark
                          # arrives, so a trajectory shorter than the fill
                          # still runs; once played, the firmware holds.
uint8 count               # valid samples in this chunk, 1..SAMPLES_PER_CHUNK.
                          # Only the last chunk is normally short.

float32[192] position     # rad, per joint, layout above
float32[192] velocity     # rad/s, per joint, same layout. Carried so the
                          # stop ramp and the motor loop know the speed at
                          # each sample without differentiating positions.
