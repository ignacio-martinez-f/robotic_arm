#!/usr/bin/python3
# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""Unit tests of cal_analyze.py: recordings synthesised from simulated
joints with known properties, analysed, checked within tolerances.

  python3 tools/test_cal_analyze.py        (exit 0 on success)
"""
import math
import os
import random
import sys
import tempfile
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import cal_analyze as ca  # noqa: E402

DT = 0.001          # simulation step, s
SAMPLE_MS = 20      # the firmware streams ~50 Hz
T0_MS = 4_321_007   # an arbitrary board time, not a multiple of 20


# ---------------------------------------------------------------- profiles

class Profile:
    """A setpoint sampled every DT, built from the firmware's motions."""

    def __init__(self, s0):
        self.v = [s0]

    def dwell(self, sec):
        self.v += [self.v[-1]] * int(round(sec / DT))
        return self

    def move(self, to, vmax=30.0, acc=60.0):
        """Trapezoid (or triangle) from the last value to `to`."""
        start, dist = self.v[-1], to - self.v[-1]
        d = abs(dist)
        if d == 0:
            return self
        sgn = 1 if dist > 0 else -1
        ta = vmax / acc
        if acc * ta * ta > d:
            ta = math.sqrt(d / acc)
            vmax = acc * ta
        tc = (d - acc * ta * ta) / vmax
        total = 2 * ta + tc
        n = int(math.ceil(total / DT))
        for k in range(1, n + 1):
            t = min(k * DT, total)
            if t < ta:
                x = 0.5 * acc * t * t
            elif t < ta + tc:
                x = 0.5 * acc * ta * ta + vmax * (t - ta)
            else:
                r = total - t
                x = d - 0.5 * acc * r * r
            self.v.append(start + sgn * x)
        self.v[-1] = to
        return self

    def jump(self, to):
        self.v.append(to)
        return self

    def chirp(self, amp, f0, f1, T):
        s0 = self.v[-1]
        for k in range(int(round(T / DT))):
            t = k * DT
            self.v.append(s0 + amp * math.sin(ca.chirp_phase(t, f0, f1, T)))
        self.v.append(s0)
        return self


def play(y, x, lo, hi):
    """Backlash: the output y stays inside [x + lo, x + hi]."""
    return min(max(y, x + lo), x + hi)


def record(kind, j, amp, sets, meas, motor, red=20.0, closed=0, kp=0, ki=0,
           kd=0, bu=0.0, bd=0.0, reps=0, f0=0, f1=0, s=0, noise=0.0,
           end="cal done", seed=1, cut=None):
    """Lines as the firmware streams them (with junk around them)."""
    rnd = random.Random(seed)
    lines = ["[arm] node 2 event: something unrelated",
             "cal start %s j=%d amp=%g reps=%d f0=%g f1=%g s=%g"
             % (kind, j, amp, reps, f0, f1, s),
             "cal config red=%g closed=%d kp=%g ki=%g kd=%g bu=%g bd=%g"
             % (red, closed, kp, ki, kd, bu, bd)]
    step = int(SAMPLE_MS / 1000 / DT)
    off = 7                                       # samples not on the grid
    n = len(sets) if cut is None else int(cut / DT)
    for k in range(off, n, step):
        t_ms = T0_MS + k
        lines.append("cal %d %g %g %g" % (
            t_ms, sets[k], meas[k] + rnd.gauss(0, noise), motor[k]))
        if k % 997 == 0:
            lines.append("some other console line")
    lines.append(end)
    return lines


# ---------------------------------------------------------------- simulations

def sim_reduction(red, real, amp, lash=(0.0, 0.0), s0=10.0):
    sets = Profile(s0).dwell(1).move(s0 + amp).dwell(1).move(s0).dwell(1).v
    motor = list(sets)                            # open loop, no compensation
    meas, y = [], s0
    for m in motor:
        x = s0 + (m - s0) * red / real            # the joint, without play
        y = play(y, x, *lash)
        meas.append(y)
    return sets, meas, motor


def sim_backlash(lash, bu, bd, amp, reps, s0=0.0):
    p = Profile(s0).dwell(1)
    for _ in range(reps):
        p.move(s0 - amp).move(s0).dwell(1.5)
        p.move(s0 + amp).move(s0).dwell(1.5)
    sets = p.v
    motor, meas = [], []
    direction, y = 0, s0
    for k, v in enumerate(sets):
        if k and v != sets[k - 1]:
            direction = 1 if v > sets[k - 1] else -1
        # The firmware's convention implied by "new = current + residual":
        # the steps stand for set - b(direction).
        m = v - (bu if direction > 0 else bd if direction < 0 else 0.0)
        y = play(y, m, *lash)
        motor.append(m)
        meas.append(y)
    return sets, meas, motor


def second_order(sets, zeta, wn, offset=0.0):
    y, v, out = sets[0], 0.0, []
    for u in sets:
        a = wn * wn * (u - y) - 2 * zeta * wn * v
        v += a * DT
        y += v * DT
        out.append(y + offset)
    return out


def sim_step(amp, zeta, wn, offset, s0=5.0):
    sets = Profile(s0).dwell(1).jump(s0 + amp).dwell(2).jump(s0).dwell(2).v
    meas = second_order(sets, zeta, wn, offset)
    return sets, meas, list(meas)


def sim_sweep(amp, f0, f1, T, tau, s0=0.0):
    sets = Profile(s0).dwell(1).chirp(amp, f0, f1, T).dwell(1).v
    y, meas = s0, []
    for u in sets:
        y += (u - y) * DT / tau
        meas.append(y)
    return sets, meas, list(meas)


def unit_step_reference(zeta, wn, offset, amp):
    """Rise 10-90 and settling to the analysis' band, on a 1 ms grid."""
    sets = [0.0] + [amp] * 2000
    y = second_order(sets, zeta, wn, offset)
    r = [(v - 0.0) / amp for v in y]
    t10 = next(k for k, v in enumerate(r) if v >= 0.1) * DT
    t90 = next(k for k, v in enumerate(r) if v >= 0.9) * DT
    band = max(0.02 * amp, 0.1)
    last_out = max(k for k, v in enumerate(y) if abs(v - amp) > band)
    return t90 - t10, (last_out + 1) * DT


# ---------------------------------------------------------------- tests

class TestParse(unittest.TestCase):
    def test_prefix_junk_and_csv(self):
        lines = ["hello", "[arm] cal start step j=2 amp=5 reps=0 f0=0 f1=0 s=0",
                 "cal config red=20 closed=1 kp=1 ki=0 kd=0 bu=0 bd=0",
                 "cal 1000 0 0.1 0.2", "cal: refused, armed?",
                 "[arm] cal 1020 5 0.3 0.4", "cal aborted: estop pressed"]
        rec = ca.parse_lines(lines)
        self.assertEqual(rec["kind"], "step")
        self.assertEqual(rec["header"]["j"], 2.0)
        self.assertEqual(rec["config"]["closed"], 1.0)
        self.assertEqual(len(rec["samples"]), 2)
        self.assertAlmostEqual(rec["samples"][1][0], 0.02)
        self.assertEqual(rec["aborted"], "estop pressed")
        self.assertFalse(rec["done"])
        fd, path = tempfile.mkstemp(suffix=".csv")
        os.close(fd)
        try:
            ca.write_csv(rec, path)
            with open(path) as fh:
                rows = fh.read().splitlines()
            self.assertEqual(rows[0], "t_ms,set_deg,meas_deg,motor_deg")
            self.assertEqual(rows[2], "1020,5,0.3,0.4")
        finally:
            os.remove(path)

    def test_main_runs(self):
        sets, meas, motor = sim_step(10.0, 0.5, 2 * math.pi * 1.5, 0.05)
        lines = record("step", 2, 10.0, sets, meas, motor, closed=1, kp=2)
        fd, path = tempfile.mkstemp(suffix=".txt")
        with os.fdopen(fd, "w") as fh:
            fh.write("\n".join(lines) + "\n")
        try:
            devnull = open(os.devnull, "w")
            old, sys.stdout = sys.stdout, devnull
            try:
                rc = ca.main([path])
            finally:
                sys.stdout = old
                devnull.close()
            self.assertEqual(rc, 0)
        finally:
            os.remove(path)


class TestReduction(unittest.TestCase):
    def test_clean(self):
        sets, meas, motor = sim_reduction(20.0, 20.4, 90.0)
        rec = ca.parse_lines(record("reduction", 2, 90, sets, meas, motor,
                                    noise=0.02))
        res = ca.analyze(rec)
        self.assertFalse(res["errors"])
        self.assertAlmostEqual(res["real_reduction"], 20.4, delta=0.005)
        self.assertAlmostEqual(res["real_reduction_slope"], 20.4, delta=0.01)
        self.assertAlmostEqual(res["diff_pct"], 2.0, delta=0.03)
        self.assertEqual(res["commands"][0].split()[:2], ["set", "reduction.2"])
        self.assertAlmostEqual(float(res["commands"][0].split()[2]), 20.4,
                               delta=0.005)

    def test_with_play(self):
        # Play biases the dwell method by up to play/amp; the slope does not.
        sets, meas, motor = sim_reduction(20.0, 19.7, 60.0, lash=(-0.2, 0.2))
        res = ca.analyze(ca.parse_lines(record("reduction", 3, 60, sets, meas,
                                               motor, noise=0.01)))
        self.assertAlmostEqual(res["real_reduction"], 19.7, delta=0.1)
        self.assertAlmostEqual(res["real_reduction_slope"], 19.7, delta=0.01)

    def test_wrong_joint_warns(self):
        # A recording without enc= in the header: J4 is taken to read the motor.
        sets, meas, motor = sim_reduction(20.0, 20.0, 30.0)
        res = ca.analyze(ca.parse_lines(record("reduction", 4, 30, sets, meas,
                                               motor)))
        self.assertTrue(any("J4" in w for w in res["warnings"]))
        self.assertEqual(res["commands"], [])

    def test_encoder_on_motor_checks_steps_not_reduction(self):
        # enc=motor in the header (any joint, any arm): no set reduction.
        sets, meas, motor = sim_reduction(1.0, 1.0, 30.0)
        lines = record("reduction", 6, 30, sets, meas, motor, red=1.0)
        lines = [x + " enc=motor" if x.startswith("cal start") else x
                 for x in lines]
        res = ca.analyze(ca.parse_lines(lines))
        self.assertTrue(res["on_motor"])
        self.assertEqual(res["commands"], [])
        self.assertTrue(any("not the reduction" in w for w in res["warnings"]))
        self.assertAlmostEqual(res["diff_pct"], 0.0, delta=0.5)

    def test_encoder_on_joint_proposes_the_reduction(self):
        sets, meas, motor = sim_reduction(20.0, 19.3, 30.0)
        res = ca.analyze(ca.parse_lines(record("reduction", 3, 30, sets, meas,
                                               motor)))
        self.assertFalse(res["on_motor"])
        self.assertTrue(res["commands"][0].startswith("set reduction.3 19.3"))


class TestBacklash(unittest.TestCase):
    LASH = (-0.3, 0.2)      # going up the joint lags 0.3, going down 0.2

    def check(self, bu, bd):
        sets, meas, motor = sim_backlash(self.LASH, bu, bd, 5.0, 3)
        res = ca.analyze(ca.parse_lines(record(
            "backlash", 1, 5, sets, meas, motor, bu=bu, bd=bd, reps=3,
            noise=0.01)))
        self.assertFalse(res["errors"])
        self.assertEqual(len(res["up"]), 3)
        self.assertEqual(len(res["down"]), 3)
        self.assertAlmostEqual(res["backlash_up"], self.LASH[0], delta=0.01)
        self.assertAlmostEqual(res["backlash_down"], self.LASH[1], delta=0.01)
        self.assertLess(res["up_spread"], 0.02)
        self.assertIn("set backlash_up.1", " ".join(res["commands"]))
        self.assertIn("set backlash_down.1", " ".join(res["commands"]))
        return res

    def test_uncompensated(self):
        res = self.check(0.0, 0.0)
        self.assertAlmostEqual(res["up_mean"], -0.3, delta=0.01)

    def test_compensated(self):
        res = self.check(-0.2, 0.1)
        self.assertAlmostEqual(res["up_mean"], -0.1, delta=0.01)
        self.assertAlmostEqual(res["down_mean"], 0.1, delta=0.01)


class TestStep(unittest.TestCase):
    ZETA, WN, OFFSET, AMP = 0.5, 2 * math.pi * 1.5, 0.05, 10.0

    def test_second_order(self):
        sets, meas, motor = sim_step(self.AMP, self.ZETA, self.WN, self.OFFSET)
        res = ca.analyze(ca.parse_lines(record(
            "step", 2, self.AMP, sets, meas, motor, closed=1, kp=1, noise=0.005)))
        self.assertFalse(res["errors"])
        overshoot = 100 * math.exp(-self.ZETA * math.pi
                                   / math.sqrt(1 - self.ZETA ** 2))
        rise, settle = unit_step_reference(self.ZETA, self.WN, self.OFFSET,
                                           self.AMP)
        names = [m["name"] for m in res["steps"]]
        self.assertEqual(names, ["up", "down"])
        for m in res["steps"]:
            self.assertAlmostEqual(m["overshoot_pct"], overshoot, delta=1.5)
            self.assertAlmostEqual(m["rise_time"], rise, delta=0.03)
            self.assertAlmostEqual(m["steady_error"], self.OFFSET, delta=0.02)
            self.assertFalse(m["partial"])
        # The offset helps the up step settle and hurts the down one: check
        # the up one against the reference.
        self.assertAlmostEqual(res["steps"][0]["settling_time"], settle,
                               delta=0.05)
        self.assertIsNotNone(res["steps"][1]["settling_time"])
        self.assertTrue(any("overshoot" in h for h in res["hints"]))
        self.assertFalse(any("ki" in h for h in res["hints"]))

    def test_steady_error_hint(self):
        sets, meas, motor = sim_step(self.AMP, 1.0, 2 * math.pi * 2, 0.5)
        res = ca.analyze(ca.parse_lines(record(
            "step", 2, self.AMP, sets, meas, motor, closed=1)))
        for m in res["steps"]:
            self.assertAlmostEqual(m["overshoot_pct"], 0.0, delta=0.5)
            self.assertAlmostEqual(m["steady_error"], 0.5, delta=0.02)
            self.assertIsNone(m["settling_time"])   # 0.5 > band 0.2
        self.assertTrue(any("ki" in h for h in res["hints"]))

    def test_aborted(self):
        sets, meas, motor = sim_step(self.AMP, self.ZETA, self.WN, 0.0)
        lines = record("step", 2, self.AMP, sets, meas, motor, closed=1,
                       end="cal aborted: estop", cut=3.8)
        rec = ca.parse_lines(lines)
        res = ca.analyze(rec)
        self.assertEqual(res["aborted"], "estop")
        self.assertEqual(len(res["steps"]), 2)
        self.assertFalse(res["steps"][0]["partial"])
        self.assertTrue(res["steps"][1]["partial"])


class TestSweep(unittest.TestCase):
    TAU = 0.1

    def test_first_order(self):
        f0, f1, T, amp = 0.2, 5.0, 20.0, 5.0
        sets, meas, motor = sim_sweep(amp, f0, f1, T, self.TAU)
        res = ca.analyze(ca.parse_lines(record(
            "sweep", 3, amp, sets, meas, motor, f0=f0, f1=f1, s=T,
            noise=0.01)))
        self.assertFalse(res["errors"])
        self.assertGreater(len(res["rows"]), 10)
        for r in res["rows"]:
            wt = 2 * math.pi * r["freq"] * self.TAU
            self.assertAlmostEqual(r["gain"], 1 / math.sqrt(1 + wt * wt),
                                   delta=0.05, msg="at %.2f Hz" % r["freq"])
            self.assertAlmostEqual(r["phase_lag"], math.degrees(math.atan(wt)),
                                   delta=6.0, msg="at %.2f Hz" % r["freq"])
        fc = 1 / (2 * math.pi * self.TAU)
        self.assertAlmostEqual(res["cutoff_hz"], fc, delta=0.1 * fc)

    def test_no_cutoff(self):
        f0, f1, T, amp = 0.1, 0.5, 10.0, 3.0
        sets, meas, motor = sim_sweep(amp, f0, f1, T, 0.01)
        res = ca.analyze(ca.parse_lines(record(
            "sweep", 1, amp, sets, meas, motor, f0=f0, f1=f1, s=T)))
        self.assertIsNone(res["cutoff_hz"])
        for r in res["rows"]:
            self.assertAlmostEqual(r["gain"], 1.0, delta=0.02)



class DroppedTest(unittest.TestCase):
    def test_dropped_samples_are_reported(self):
        lines = ["cal start step j=2 amp=5 reps=0 f0=0 f1=0 s=0",
                 "cal config red=20 closed=0 kp=2 ki=0 kd=0 bu=0 bd=0"]
        lines += ["cal %d 0 0 0" % (20 * k) for k in range(50)]
        lines += ["cal %d 5 5 5" % (1000 + 20 * k) for k in range(200)]
        lines += ["cal done dropped=7"]
        rec = ca.parse_lines(lines)
        self.assertTrue(rec["done"])
        self.assertEqual(rec["dropped"], 7)
        res = ca.analyze(rec)
        self.assertTrue(any("dropped 7" in w for w in res["warnings"]))
        rec = ca.parse_lines(lines[:-1] + ["cal aborted: a stop dropped=2"])
        self.assertEqual(rec["aborted"], "a stop")
        self.assertEqual(rec["dropped"], 2)


class OutsideBacklashTest(unittest.TestCase):
    """J4, J6: the link's level read by the operator at each wait."""

    def lines(self, ups, downs):
        out = ["cal start backlash j=4 amp=5 reps=%d f0=0 f1=0 s=0 outside=1" % len(ups),
               "cal config red=26.8512 closed=0 kp=2 ki=0 kd=0 bu=0 bd=0"]
        for k, (u, d) in enumerate(zip(ups, downs)):
            out += ["cal %d 0 0 0" % (1000 * k), "cal wait up %d" % (2 * k + 1),
                    "cal ext up %d deg %.4f" % (2 * k + 1, u),
                    "cal wait down %d" % (2 * k + 2),
                    "cal ext down %d deg %.4f mm 1.2 lever 150" % (2 * k + 2, d)]
        return out + ["cal done dropped=0"]

    def test_split_evenly(self):
        rec = ca.parse_lines(self.lines([10.0 - 0.31, 10.0 - 0.29, 10.0 - 0.30],
                                        [10.0 + 0.30, 10.0 + 0.31, 10.0 + 0.29]))
        res = ca.analyze(rec)
        self.assertAlmostEqual(res["gap"], 0.6, places=3)
        self.assertAlmostEqual(res["backlash_up"], -0.3, places=3)
        self.assertAlmostEqual(res["backlash_down"], 0.3, places=3)
        self.assertIn("set backlash_up.4 -0.3", res["commands"])
        self.assertTrue(any("split evenly" in w for w in res["warnings"]))

    def test_expected_level(self):
        rec = ca.parse_lines(self.lines([9.8, 9.8], [10.1, 10.1]))
        rec["expected"] = 10.0
        res = ca.analyze(rec)
        self.assertAlmostEqual(res["backlash_up"], -0.2, places=6)
        self.assertAlmostEqual(res["backlash_down"], 0.1, places=6)

    def test_scatter_and_missing(self):
        rec = ca.parse_lines(self.lines([9.0, 11.0], [10.1, 10.2]))
        res = ca.analyze(rec)
        self.assertTrue(any("scatter" in w for w in res["warnings"]))
        rec = ca.parse_lines(self.lines([9.8], [10.1])[:-3] + ["cal done dropped=0"])
        res = ca.analyze(rec)
        self.assertTrue(res["errors"])

if __name__ == "__main__":
    prog = unittest.main(exit=False, verbosity=2)
    sys.exit(0 if prog.result.wasSuccessful() else 1)
