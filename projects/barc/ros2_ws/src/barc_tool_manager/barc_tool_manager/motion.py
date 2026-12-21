# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""An output on its way: where it is, worked out from start, target and time.

Pure: no ROS, no files.
"""

import time


class _Motion:
    """An output on its way: from where it was to where it was sent.

    A servo is sent a position and gets there by itself, at its own speed: the
    pulse IS the target. Nothing reads where it is on the way, so where it is
    is worked out: from where it started, at the sheet's `speed`. That is what
    the menu shows, the real driver included -- the servo is trusted to go
    where it is sent, as fast as its sheet says.
    """

    def __init__(self, start, target, duration):
        self.start, self.target, self.duration = start, target, duration
        self.t0 = time.monotonic()

    def value(self):
        if self.duration <= 0.0:
            return self.target
        f = (time.monotonic() - self.t0) / self.duration
        if f >= 1.0:
            return self.target
        return self.start + (self.target - self.start) * max(0.0, f)

    def moving(self):
        return self.duration > 0.0 and time.monotonic() - self.t0 < self.duration
