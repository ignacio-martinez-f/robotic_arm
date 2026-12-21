# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""The probe tower's geometry, for the simulated probe.

Each switch has a disc the arm's tip presses. A face is the released disc's
contact face: a point (its centre), the direction it is pressed in, and the
disc's radius. Points are relative to the tower's centre on the table, in
the arm's axes (x away from the arm, y to its left, z up), in mm; they come
from the tower's generator (generar_palpador.py, contact_faces(), in the
CAD folder) and live in config/probe.yaml, so a new tower is a new yaml.

The tower stands at one of the template's positions (C, I, D: its centre in
the arm's frame, J1's axis at 0, 0), or at an explicit x, y.
"""
from dataclasses import dataclass
import math

# The template positions of the tower's centre (C, I, D), [x, y] in mm in the
# arm's frame. They come from the tower's generator (generar_palpador.py);
# config/probe.yaml repeats them (a test keeps both equal).
POSITIONS = {"C": [260.0, 0.0], "I": [220.0, 120.0], "D": [220.0, -120.0]}
# Each disc's contact face [x, y, z, dx, dy, dz]: point in mm relative to the
# tower's centre (z from the table), then the press direction. Protrusion and
# height measured 2026-12-11 (REAL_MEASUREMENTS.md, "Measured"); the discs'
# centres are the CAD's.
FACES = {
    "x": [-39.66, -21.0, 100.0, 1.0, 0.0, 0.0],
    "y": [-5.0, 39.46, 100.0, 0.0, -1.0, 0.0],
    "z": [-21.0, -5.0, 125.2, 0.0, 0.0, -1.0],
}


@dataclass
class Face:
    """The contact face of one released disc, in the base frame."""

    name: str
    point: tuple       # m, base frame
    direction: tuple   # unit, the way the disc is pressed
    radius: float      # m


def faces(defs, centre_mm, table_z_mm=0.0, radius_mm=9.0):
    """defs: {name: [x, y, z, dx, dy, dz]} in mm relative to the tower's
    centre (z from the table). -> {name: Face} in the base frame, in m."""
    out = {}
    cx, cy = centre_mm
    for name, v in defs.items():
        if len(v) != 6:
            raise ValueError(f"face {name}: needs x, y, z, dx, dy, dz")
        d = v[3:]
        n = math.sqrt(sum(c * c for c in d))
        if n < 1e-9:
            raise ValueError(f"face {name}: zero direction")
        p = ((cx + v[0]) / 1000.0, (cy + v[1]) / 1000.0, (table_z_mm + v[2]) / 1000.0)
        out[name] = Face(name, p, tuple(c / n for c in d), radius_mm / 1000.0)
    return out


def press(face, tip):
    """-> (depth, off): how far the tip point is past the released face along
    the press direction (m, positive = pushed in), and its distance from the
    disc's axis (m)."""
    r = [tip[i] - face.point[i] for i in range(3)]
    depth = sum(r[i] * face.direction[i] for i in range(3))
    lat = [r[i] - depth * face.direction[i] for i in range(3)]
    return depth, math.sqrt(sum(c * c for c in lat))


class SimProbe:
    """The switches from the tip's position: one trips when the tip has
    pushed its disc trip_mm in, within the disc; it releases below
    release_mm (hysteresis, like the real lever). Past overtravel_mm the disc
    would hit the head's flange: reported, the arm must not go there.
    `per`: {name: (trip_mm, release_mm, overtravel_mm)} for the switches
    that differ from the common numbers (each one measured on its own)."""

    def __init__(self, faces_, trip_mm=0.5, release_mm=0.3, overtravel_mm=1.8, per=None):
        per = per or {}
        self.trip, self.release, self.over = {}, {}, {}
        for k in faces_:
            t, r, o = per.get(k, (trip_mm, release_mm, overtravel_mm))
            if not 0 <= r < t < o:
                raise ValueError(f"{k}: needs 0 <= release_mm < trip_mm < overtravel_mm")
            self.trip[k], self.release[k], self.over[k] = t / 1000.0, r / 1000.0, o / 1000.0
        self.faces = faces_
        self.state = {k: False for k in faces_}

    def update(self, tip):
        """-> (state {name: bool}, overtravel: list of names)."""
        over = []
        for k, f in self.faces.items():
            depth, off = press(f, tip)
            inside = off <= f.radius
            if self.state[k]:
                self.state[k] = inside and depth > self.release[k]
            else:
                self.state[k] = inside and depth >= self.trip[k]
            if inside and depth > self.over[k]:
                over.append(k)
        return dict(self.state), over
