# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""Touches: where the arm says its tip was when a disc tripped, against where
the tower's geometry says that disc trips.

A routine's guarded move (`stop_when` on a probe topic, with `capture`)
publishes the TCP pose at the instant the switch fired on /routine_capture
(barc_interfaces/RoutineCapture). The probe node takes each one, works out
which disc was pressed, and compares the pose with that disc's trip plane:
the released face moved `trip_mm` along the press direction. Along the
press direction the two should agree; what is left is the arm's error there
(its model against the real arm, plus the tower's own placement), the data
the calibration's corrections are made from. Across the disc only says
where on it the tip landed.

Each touch is a row in a CSV file (one per run of the node), so a session's
touches can be read again, compared and summed up (`probe_touch_report`).
"""
import csv
import datetime
import math
import os
import re

COLUMNS = [
    "time", "routine", "capture", "label", "hit", "face", "position",
    "x_mm", "y_mm", "z_mm", "qx", "qy", "qz", "qw",
    "expected_mm", "measured_mm", "error_mm", "across_mm",
    "joint_names", "joints_deg",
]


def trip_point(face, trip_m):
    """The released face's centre moved trip_m along the press direction:
    where the switch fires (m, base frame)."""
    return tuple(face.point[i] + trip_m * face.direction[i] for i in range(3))


def compare(face, trip_m, tcp):
    """-> (expected, measured, error, across), m. expected and measured are
    the trip point's and the TCP's coordinate along the press direction;
    error = measured - expected (positive: the arm says it went deeper than
    where the disc fires); across: the TCP's distance from the disc's axis."""
    n = face.direction
    p = trip_point(face, trip_m)
    expected = sum(p[i] * n[i] for i in range(3))
    measured = sum(tcp[i] * n[i] for i in range(3))
    r = [tcp[i] - p[i] for i in range(3)]
    along = sum(r[i] * n[i] for i in range(3))
    across = math.sqrt(max(0.0, sum(c * c for c in r) - along * along))
    return expected, measured, measured - expected, across


def pressed_face(state, recent):
    """The disc this touch was on: the one pressed now, or (the switch has
    already released) the one that rose last within the window. -> name, or
    None when it is not one disc (none, or several at once)."""
    now = [k for k, v in (state or {}).items() if v]
    if len(now) == 1:
        return now[0]
    if len(now) > 1:
        return None
    return recent[-1] if len(set(recent)) == 1 else None


class TouchLog:
    """A CSV file of touches. Header comments say the tower it was taken
    against, so the file stands on its own."""

    def __init__(self, folder, header_lines=()):
        folder = os.path.expanduser(folder)
        os.makedirs(folder, exist_ok=True)
        stamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
        self.path = os.path.join(folder, f"touches_{stamp}.csv")
        n = 1
        while os.path.exists(self.path):
            n += 1
            self.path = os.path.join(folder, f"touches_{stamp}_{n}.csv")
        with open(self.path, "w", encoding="utf-8", newline="") as f:
            for line in header_lines:
                f.write(f"# {line}\n")
            csv.writer(f).writerow(COLUMNS)

    def add(self, row):
        """Append one row {column: value} to the file; missing columns stay empty."""
        with open(self.path, "a", encoding="utf-8", newline="") as f:
            csv.writer(f).writerow([_fmt(row.get(c, "")) for c in COLUMNS])


def _fmt(v):
    """A cell as text: booleans as true/false, floats with 4 decimals."""
    if isinstance(v, bool):
        return "true" if v else "false"
    if isinstance(v, float):
        return f"{v:.4f}"
    return v


def read(path):
    """The rows of a touches file, numbers as floats."""
    with open(path, encoding="utf-8", newline="") as f:
        lines = [ln for ln in f if not ln.startswith("#")]
    rows = []
    for r in csv.DictReader(lines):
        for k in ("x_mm", "y_mm", "z_mm", "expected_mm", "measured_mm", "error_mm",
                  "across_mm"):
            r[k] = float(r[k]) if r.get(k) not in (None, "") else None
        r["hit"] = r.get("hit") == "true"
        rows.append(r)
    return rows


def place(label):
    """The label without its pass: `C z +x4 pass 2` -> `C z +x4`, so the
    passes over one place are summed up together."""
    return re.sub(r"\s*pass\s*\d+\s*$", "", label or "")


def summary(rows):
    """{(position, face, place, capture): {n, mean, spread, std}} of error_mm
    over the hits on one disc: per place on it (the label without its pass)
    and per capture (a double touch's fast and slow ones apart)."""
    groups = {}
    for r in rows:
        if r["hit"] and r["error_mm"] is not None:
            key = (r["position"], r["face"], place(r["label"]), r["capture"])
            groups.setdefault(key, []).append(r["error_mm"])
    out = {}
    for key, errs in sorted(groups.items()):
        n = len(errs)
        mean = sum(errs) / n
        std = math.sqrt(sum((e - mean) ** 2 for e in errs) / (n - 1)) if n > 1 else 0.0
        out[key] = {"n": n, "mean": mean, "spread": max(errs) - min(errs), "std": std}
    return out


def report_main(argv=None):
    """probe_touch_report [files...]: the error per tower position, disc,
    place and capture (default: the newest file in the folder the node
    writes to)."""
    import argparse
    import glob
    p = argparse.ArgumentParser(description=report_main.__doc__.split("\n")[0])
    p.add_argument("files", nargs="*")
    p.add_argument("--dir", default="~/.local/share/barc/probe")
    a = p.parse_args(argv)
    files = a.files or sorted(glob.glob(os.path.join(os.path.expanduser(a.dir),
                                                     "touches_*.csv")))[-1:]
    if not files:
        print("no touches file")
        return 1
    rows = []
    for path in files:
        rows += read(path)
        print(path)
    misses = sum(1 for r in rows if not r["hit"])
    print(f"{len(rows)} captures, {misses} without contact")
    print("error_mm along each disc's press direction (+ = the arm says deeper)")
    print(f"{'pos':4} {'disc':5} {'place':20} {'capture':10} {'n':>3} {'mean':>8} "
          f"{'spread':>8} {'std':>7}")
    for (pos, face, where, cap), s in summary(rows).items():
        print(f"{pos:4} {face:5} {where[:20]:20} {cap[:10]:10} {s['n']:3d} {s['mean']:8.3f} "
              f"{s['spread']:8.3f} {s['std']:7.3f}")
    return 0
