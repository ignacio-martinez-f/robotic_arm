# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""Constants of the firmware contract that several blocks share.

Pure: no node, no state. trajectory.py and zero_and_mode.py import what they
need from here, so that the numbers the firmware fixes are written once.
"""

from arm_interfaces.msg import ExecStatus, TrajectoryChunk

# Samples in one full chunk [samples]. The firmware's ring takes whole chunks
# and TrajectoryChunk has a fixed size, so every chunk but the last one
# carries exactly this many.
SPC = TrajectoryChunk.SAMPLES_PER_CHUNK

# The ExecStatus states in which the firmware holds a trajectory that is not
# finished: it is being filled, played, or braked. A new trajectory cannot
# start, and the arm counts as moving, while the status is one of these.
BUSY = (ExecStatus.STATE_FILLING, ExecStatus.STATE_PLAYING, ExecStatus.STATE_STOPPING)

# The largest trajectory id or order seq [uint32 range]. Ids and seqs travel
# as uint32 in the messages, so the counters that make them wrap here (with
# `& ID_MAX`, or by restarting at 1 for the trajectory id).
ID_MAX = 0xFFFFFFFF
