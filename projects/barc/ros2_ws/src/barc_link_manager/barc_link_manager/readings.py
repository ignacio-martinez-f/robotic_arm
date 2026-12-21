# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""What the node hears from the watchdog and mode_manager.

READS
  _beat_at, _link_at, _link_ok, _link_seen.

WRITES
  _link_at, _link_ok, _link_seen, _motion_active.

CALLS (methods in other mixins or in the node file)
  (none)
"""

import time


# /link_ok is republished by the watchdog on every check (2 Hz). An older
# sample is a watchdog that went away, and silence is not consent.
LINK_OK_MAX_AGE = 2.0


class ReadingsMixin:
    """What the node hears from the watchdog and mode_manager."""

    # ---- Inputs: /link_ok, /system_state, /node_heartbeat ----
    def _on_link_ok(self, msg):
        """Callback of /link_ok: keep the value and when it arrived."""
        self._link_ok = bool(msg.data)
        self._link_at = time.monotonic()
        self._link_seen = True

    def _link(self):
        """True while the last /link_ok said true and is younger than
        LINK_OK_MAX_AGE.
        """
        return (self._link_ok
                and time.monotonic() - self._link_at < LINK_OK_MAX_AGE)

    def _link_heard(self):
        """A fresh /link_ok, true or false: the watchdog is there."""
        return (self._link_seen
                and time.monotonic() - self._link_at < LINK_OK_MAX_AGE)

    def _on_system_state(self, msg):
        """Callback of /system_state: keep whether the arm is moving
        (motion_active).
        """
        self._motion_active = bool(msg.motion_active)

    def _on_heartbeat(self, msg):
        """Callback of /node_heartbeat: keep when each node last beat (the
        clock nodes beating again after a restart).
        """
        self._beat_at[msg.node] = time.monotonic()
