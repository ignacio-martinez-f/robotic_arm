# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""Names of the motor modes and of the three system states, shared by the mixins."""

# Motor modes: what kind of command the motor is executing.
MODE_IDLE = 'idle'
MODE_VELOCITY = 'velocity'
MODE_POSITION = 'position'

# System states of the ESTOP / PAUSE state machine. There are three. Releasing
# the ESTOP always goes to PAUSED: the operator decides whether to resume with
# PLAY (the saved target) or to override with a new command.
# Ready, no restriction.
ST_OPERATIONAL = 'operational'
# Braked, with the saved target ready. PLAY resumes; a new command overrides.
ST_PAUSED = 'paused'
# Full lockout: velocity, position and increments are refused. The ESTOP toggle
# releases it to PAUSED.
ST_ESTOP = 'estop'
