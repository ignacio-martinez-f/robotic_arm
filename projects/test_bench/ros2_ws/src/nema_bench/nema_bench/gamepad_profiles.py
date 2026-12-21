# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""
The gamepad description type and the table of known gamepads.

No ROS in this module. input_router_node.py picks one profile from
GAMEPAD_PROFILES by name (parameter gamepad_profile) and reads every index and
tuning value from it, so supporting another gamepad means adding a profile here
and nothing else.
"""

from dataclasses import dataclass
from typing import Dict, Tuple


# ═════════════════════════════════════════════════════════════════════════════
# Profile type
# ═════════════════════════════════════════════════════════════════════════════

@dataclass(frozen=True)
class GamepadProfile:
    """
    Mapping and tuning for one gamepad.

    To add a gamepad:
      1. Launch joy_node and read the indices with `ros2 topic echo /joy`.
      2. Copy the xbox_arthos block in GAMEPAD_PROFILES, rename it and adjust it.
      3. Launch the router with `-p gamepad_profile:=your_profile`.
    """

    name: str
    description: str

    # ── Axis mapping ─────────────────────────────────────────────────────────
    axis_vel_x: int            # main axis: the stick that drives velocity
    axis_vel_x_invert: bool    # True if "physical right" is a negative axes[i]
    axis_fine_x: int           # secondary axis: D-pad or trigger for increments
    axis_fine_x_invert: bool   # True if "physical right" is a negative axes[i]

    # ── Button mapping ───────────────────────────────────────────────────────
    btn_estop: int             # toggle ESTOP (highest priority, never blocked)
    btn_home: int              # action MoveToPosition(target=0)
    btn_play: int              # toggle PLAY/PAUSE
    btn_zero: int              # service ZERO (re-zero the encoder)
    btn_status: int            # service refresh_status (STATUS line)

    # ── Velocity tuning ──────────────────────────────────────────────────────
    deadzone: float            # |joy_x| <= this: no velocity is published
    # ((threshold_abs, rpm), ...) in ascending threshold order; the first zone
    # whose threshold is above |joy_x| sets the speed [RPM]
    velocity_zones: Tuple[Tuple[float, float], ...]

    # ── Fine-control tuning (D-pad) ──────────────────────────────────────────
    fine_step_deg: float       # degrees per D-pad press [deg]
    fine_hold_s: float         # hold time before auto-repeat starts [s]
    fine_repeat_s: float       # interval between auto-repeats [s]

    # ── Connection ───────────────────────────────────────────────────────────
    joy_timeout_s: float       # no /joy for longer than this: gamepad disconnected [s]
    joy_stale_s: float         # frame older than this: stick treated as centered [s]


# ═════════════════════════════════════════════════════════════════════════════
# Known gamepads
# ═════════════════════════════════════════════════════════════════════════════

GAMEPAD_PROFILES: Dict[str, GamepadProfile] = {
    # ─────────────────────────────────────────────────────────────────────────
    # Xbox/8BitDo Bluetooth gamepad, validated against the project's physical
    # gamepad. It is the default profile of the router.
    # ─────────────────────────────────────────────────────────────────────────
    'xbox_arthos': GamepadProfile(
        name='xbox_arthos',
        description='Project Xbox/8BitDo BT gamepad (validated mapping)',
        axis_vel_x=0,
        axis_vel_x_invert=True,    # stick right → axes[0] negative
        axis_fine_x=6,
        axis_fine_x_invert=True,
        btn_estop=1,    # B
        btn_home=15,    # HOME (Guide)
        btn_play=11,    # Start
        btn_zero=4,     # Y
        btn_status=0,   # A
        deadzone=0.30,
        velocity_zones=(
            (0.42, 10),   # Z1 — min
            (0.53, 20),   # Z2
            (0.65, 35),   # Z3
            (0.77, 45),   # Z4
            (0.88, 53),   # Z5
            (1.01, 60),   # Z6 — max
        ),
        fine_step_deg=15.0,
        fine_hold_s=0.40,
        fine_repeat_s=0.30,
        joy_timeout_s=1.0,
        joy_stale_s=0.15,
    ),

    # ─────────────────────────────────────────────────────────────────────────
    # Template for a new gamepad, kept commented out on purpose: it is a
    # documented starting point, not a profile. Uncomment it and adjust it when
    # connecting another gamepad. The indices are typical examples for a
    # Logitech F710 in XInput mode and are not validated on the bench; capture
    # them with `ros2 topic echo /joy` before trusting them.
    # ─────────────────────────────────────────────────────────────────────────
    # 'logitech_f710_xinput': GamepadProfile(
    #     name='logitech_f710_xinput',
    #     description='Logitech F710 (XInput, switch on X) — INDICES TO VALIDATE',
    #     axis_vel_x=0, axis_vel_x_invert=False,
    #     axis_fine_x=4, axis_fine_x_invert=False,
    #     btn_estop=1, btn_home=8, btn_play=9, btn_zero=3, btn_status=0,
    #     deadzone=0.20,
    #     velocity_zones=(
    #         (0.30, 10), (0.45, 20), (0.60, 35),
    #         (0.75, 45), (0.88, 53), (1.01, 60),
    #     ),
    #     fine_step_deg=15.0, fine_hold_s=0.40, fine_repeat_s=0.30,
    #     joy_timeout_s=1.0, joy_stale_s=0.15,
    # ),
}
