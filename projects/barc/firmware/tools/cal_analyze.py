#!/usr/bin/python3
# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""Analyse a calibration recording of the central board; run by the operator.

It reads one recording file and prints the figures of the test and the `set`
commands to apply; with --csv it also writes the samples to a CSV file. It
writes nothing else and talks to no board.

It is one file of about 750 lines on purpose: it is one tool for one
recording format, and the four analysers (reduction, backlash, step, sweep)
share the parsing and the numeric helpers, so splitting it would only spread
that shared code over several files.

The recording is what `arm_console.py --record FILE "cal ..."` wrote: the
console lines of one test. Only the lines that start with "cal" count
(a prefix such as "[arm] " is tolerated, other lines are ignored):

  cal start <kind> j=<J> amp=<deg> reps=<n> f0=<Hz> f1=<Hz> s=<seconds>
            [outside=1] [enc=motor]
  cal config red=<reduction> closed=<0|1> kp=<> ki=<> kd=<> bu=<deg> bd=<deg>
  cal <t_ms> <set_deg> <meas_deg> <motor_deg>
  ...
  cal done                  (or: cal aborted: <why>)

The `enc=motor` field of the header says the joint's encoder is on the motor.
ENCODER_ON_JOINT is the fallback for a recording whose header has no `enc=`
field (analyze_reduction); analyze_backlash always uses it.

The kind comes from the header:

  reduction  real reduction = red * d(motor) / d(meas) between the first
             dwell and the dwell at s0+amp  -> set reduction.J
  backlash   mean(meas - set) at the dwells after each approach, per
             direction, added to the configured bu / bd
             -> set backlash_up.J, set backlash_down.J
  step       rise time 10-90 %, overshoot, settling time, steady error of
             the up and the down step, and a hint for the PID gains
  sweep      gain and phase lag of meas vs set, window by window along the
             chirp, and where the gain falls under 0.707

Usage:
  cal_analyze.py rec.txt
  cal_analyze.py rec.txt --csv rec.csv        also the samples as CSV
  cal_analyze.py rec.txt --window 2           sweep windows of 2 s

The values are written to the board by hand (arm_console.py "set ...",
then "save"). Importable: parse_lines(), analyze(), and one analyze_<kind>()
per kind, each returning a dict.
"""
import argparse
import math
import sys

KINDS = ("reduction", "backlash", "step", "sweep")
# Joints (the header's j=) whose encoder reads the joint; the others, J4 and
# J6, read the motor. Fallback for a recording whose header has no enc= field.
ENCODER_ON_JOINT = (1, 2, 3, 5)
SET_EPS = 1e-4                    # deg: two setpoints closer are the same
BACKLASH_DWELL_MIN_S = 0.9        # the firmware dwells 1.5 s; 50 Hz sampling
STEADY_WINDOW_S = 0.5             # the end of a step dwell used as steady
SETTLE_FRACTION = 0.02            # settling band: 2 % of the step ...
SETTLE_MIN_DEG = 0.1              # ... or 0.1 deg, whichever is larger
GAIN_CUTOFF = 1.0 / math.sqrt(2.0)
SWEEP_MIN_CYCLES = 1.5            # a sweep window holds at least this


# ---------------------------------------------------------------- parsing

def _parse_kv(tokens):
    out = {}
    for tok in tokens:
        if "=" not in tok:
            continue
        key, _, val = tok.partition("=")
        try:
            out[key] = float(val)
        except ValueError:
            out[key] = val
    return out


def parse_lines(lines):
    """The recording's lines -> a dict: kind, header, config, samples
    [(t_s, set, meas, motor)] with t from the first sample, t_ms (the raw
    times), done, aborted (the reason or None), other (cal lines not
    understood), restarts (how many earlier tests the file held)."""
    rec = {"kind": None, "header": {}, "config": {}, "samples": [],
           "t_ms": [], "done": False, "aborted": None, "other": [],
           "restarts": 0, "ext": [], "expected": None}
    for raw in lines:
        tokens = raw.strip().split()
        if "cal" not in tokens:
            continue
        tokens = tokens[tokens.index("cal"):]     # drop any prefix
        if len(tokens) < 2:
            continue
        word = tokens[1]
        if word == "start":
            if rec["kind"] is not None or rec["samples"]:
                rec["restarts"] += 1               # keep the last test only
                rec.update(samples=[], t_ms=[], done=False, aborted=None,
                           config={}, ext=[])
            rec["kind"] = tokens[2] if len(tokens) > 2 else None
            rec["header"] = _parse_kv(tokens[3:])
        elif word == "config":
            rec["config"] = _parse_kv(tokens[2:])
        elif word == "wait":
            continue                               # the board waited for the operator
        elif word == "ext" and len(tokens) >= 6:
            # cal ext <up|down> <n> deg <value> [mm <offset> lever <length>]
            try:
                rec["ext"].append((tokens[2], int(tokens[3]), float(tokens[5])))
            except ValueError:
                rec["other"].append(" ".join(tokens))
        elif word == "done":
            rec["done"] = True
            rec["dropped"] = int(_parse_kv(tokens[2:]).get("dropped", 0) or 0)
        elif word.startswith("aborted"):
            kv = [x for x in tokens[1:] if x.startswith("dropped=")]
            rec["dropped"] = int(_parse_kv(kv).get("dropped", 0) or 0)
            line = " ".join(x for x in tokens[1:] if not x.startswith("dropped="))
            why = line[len("aborted"):].lstrip(":").strip()
            rec["aborted"] = why or "(no reason given)"
        elif len(tokens) == 5:
            try:
                t_ms, s, m, mo = (float(x) for x in tokens[1:])
            except ValueError:
                rec["other"].append(" ".join(tokens))
                continue
            rec["t_ms"].append(t_ms)
            rec["samples"].append((t_ms, s, m, mo))
        else:
            rec["other"].append(" ".join(tokens))
    if rec["samples"]:
        t0 = rec["samples"][0][0]
        rec["samples"] = [((t - t0) / 1000.0, s, m, mo)
                          for t, s, m, mo in rec["samples"]]
    return rec


def read_recording(path):
    with open(path, "r", encoding="ascii", errors="replace") as fh:
        return parse_lines(fh)


def write_csv(rec, path):
    with open(path, "w", encoding="ascii") as fh:
        fh.write("t_ms,set_deg,meas_deg,motor_deg\n")
        for t_ms, (_, s, m, mo) in zip(rec["t_ms"], rec["samples"]):
            fh.write("%.15g,%.15g,%.15g,%.15g\n" % (t_ms, s, m, mo))


# ---------------------------------------------------------------- helpers

def _mean(xs):
    xs = list(xs)
    return sum(xs) / len(xs) if xs else float("nan")


def _std(xs):
    xs = list(xs)
    if len(xs) < 2:
        return 0.0
    mu = _mean(xs)
    return math.sqrt(sum((x - mu) ** 2 for x in xs) / (len(xs) - 1))


def _same(a, b):
    return abs(a - b) <= SET_EPS * max(1.0, abs(a), abs(b))


def dwell_runs(samples):
    """Runs of samples with a constant setpoint: [(i0, i1)] inclusive."""
    runs = []
    i0 = 0
    for i in range(1, len(samples) + 1):
        if i == len(samples) or not _same(samples[i][1], samples[i0][1]):
            runs.append((i0, i - 1))
            i0 = i
    return runs


def _duration(samples, run):
    return samples[run[1]][0] - samples[run[0]][0]


def _tail(samples, i0, i1, seconds=None):
    """Samples of [i0, i1]: the last half by time, or the last `seconds`."""
    t0, t1 = samples[i0][0], samples[i1][0]
    start = t1 - seconds if seconds is not None else (t0 + t1) / 2.0
    return [s for s in samples[i0:i1 + 1] if s[0] >= start - 1e-9]


def _linfit(xs, ys):
    """Least squares y = a + b x -> b (or None)."""
    n = len(xs)
    if n < 3:
        return None
    mx, my = _mean(xs), _mean(ys)
    sxx = sum((x - mx) ** 2 for x in xs)
    if sxx <= 0:
        return None
    return sum((x - mx) * (y - my) for x, y in zip(xs, ys)) / sxx


def _solve(a, b):
    """Gaussian elimination with partial pivoting, a: n x n."""
    n = len(b)
    m = [row[:] + [b[i]] for i, row in enumerate(a)]
    for c in range(n):
        p = max(range(c, n), key=lambda r: abs(m[r][c]))
        if abs(m[p][c]) < 1e-12:
            return None
        m[c], m[p] = m[p], m[c]
        for r in range(c + 1, n):
            f = m[r][c] / m[c][c]
            for k in range(c, n + 1):
                m[r][k] -= f * m[c][k]
    x = [0.0] * n
    for r in range(n - 1, -1, -1):
        x[r] = (m[r][n] - sum(m[r][k] * x[k] for k in range(r + 1, n))) / m[r][r]
    return x


def _sine_fit(phases, ys):
    """y = a sin(p) + b cos(p) + c -> (amplitude, phase rad) of
    A sin(p + theta), or None."""
    rows = [(math.sin(p), math.cos(p), 1.0) for p in phases]
    ata = [[sum(r[i] * r[j] for r in rows) for j in range(3)] for i in range(3)]
    aty = [sum(r[i] * y for r, y in zip(rows, ys)) for i in range(3)]
    sol = _solve(ata, aty)
    if sol is None:
        return None
    a, b, _ = sol
    return math.hypot(a, b), math.atan2(b, a)


def _fmt(x, digits=4):
    if x is None:
        return "-"
    return "%.*f" % (digits, x)


def _cmd_value(x):
    return "%.6g" % x


def _common(rec):
    """The result dict every analyser starts from: the header and config
    values it needs, plus empty warnings, commands and errors lists."""
    h, c = rec["header"], rec["config"]
    return {
        "kind": rec["kind"], "joint": int(h.get("j", 0)),
        "amp": float(h.get("amp", 0.0)), "red": float(c.get("red", 0.0)),
        "closed": int(c.get("closed", 0)), "bu": float(c.get("bu", 0.0)),
        "bd": float(c.get("bd", 0.0)), "done": rec["done"],
        "aborted": rec["aborted"], "n_samples": len(rec["samples"]),
        "warnings": [], "commands": [], "errors": [],
    }


# ---------------------------------------------------------------- reduction

def analyze_reduction(rec):
    """Real reduction from the motor and joint travel between the first dwell
    and the dwell at s0+amp; adds the `set reduction.J` command."""
    res = _common(rec)
    s = rec["samples"]
    j, red, amp = res["joint"], res["red"], res["amp"]
    # enc=motor in the header says where the encoder is; without the field,
    # ENCODER_ON_JOINT decides.
    enc = rec["header"].get("enc")
    on_motor = enc == "motor" if enc is not None else j not in ENCODER_ON_JOINT
    res["on_motor"] = on_motor
    if on_motor:
        res["warnings"].append(
            "J%d reads its encoder on the motor: this compares the steps sent "
            "with the motor's turn, not the gearbox; a difference means lost "
            "steps or a wrong steps_per_rev, not the reduction" % j)
    if res["bu"] or res["bd"]:
        res["warnings"].append(
            "backlash compensation was on (bu=%g bd=%g): motor_deg includes "
            "it; run the reduction test with bu=bd=0" % (res["bu"], res["bd"]))
    if red <= 0:
        res["errors"].append("no configured reduction (cal config red=)")
        return res
    if len(s) < 4:
        res["errors"].append("too few samples")
        return res
    runs = dwell_runs(s)
    first = runs[0]
    s0 = s[0][1]
    target = s0 + amp
    at_target = [r for r in runs if _same(s[r[0]][1], target)]
    if not at_target:
        res["errors"].append("no dwell at s0+amp=%g in the recording" % target)
        return res
    top = max(at_target, key=lambda r: r[1] - r[0])
    a = _tail(s, *first)
    b = _tail(s, *top)
    meas0, motor0 = _mean(x[2] for x in a), _mean(x[3] for x in a)
    meas1, motor1 = _mean(x[2] for x in b), _mean(x[3] for x in b)
    d_meas, d_motor = meas1 - meas0, motor1 - motor0
    res.update(s0=s0, commanded_travel=d_motor, measured_travel=d_meas,
               set_travel=s[top[0]][1] - s0)
    if abs(d_meas) < 1e-6:
        res["errors"].append("the joint did not move (measured travel 0)")
        return res
    real = red * d_motor / d_meas
    res["real_reduction"] = real
    res["diff_pct"] = (real - red) / red * 100.0
    # Cross-check, insensitive to backlash: slope of meas over motor in the
    # middle of the move up (between the two dwells).
    lo, hi = motor0 + 0.2 * d_motor, motor0 + 0.8 * d_motor
    mid = [x for x in s[first[1] + 1:top[0]]
           if min(lo, hi) <= x[3] <= max(lo, hi)]
    slope = _linfit([x[3] for x in mid], [x[2] for x in mid])
    res["real_reduction_slope"] = red / slope if slope else None
    if not on_motor:
        res["commands"].append("set reduction.%d %s" % (j, _cmd_value(real)))
    return res


def _print_reduction(res):
    print("commanded travel  %s deg (motor, at the configured reduction %g)"
          % (_fmt(res["commanded_travel"]), res["red"]))
    print("measured travel   %s deg (joint encoder)" % _fmt(res["measured_travel"]))
    if res.get("on_motor"):
        print("motor vs steps    %+.3f %%  (encoder on the motor: not the "
              "reduction)" % -res["diff_pct"])
        return
    print("real reduction    %s  (%+.3f %% vs configured)"
          % (_fmt(res["real_reduction"]), res["diff_pct"]))
    if res.get("real_reduction_slope"):
        print("  cross-check     %s  (slope of meas over motor during the move)"
              % _fmt(res["real_reduction_slope"]))


# ---------------------------------------------------------------- backlash

def analyze_backlash_outside(rec):
    """J4, J6: the link measured from outside at each wait by the operator.
    The readings going up and going down differ by the
    backlash; with no absolute reference (--expected) the commanded angle is
    taken in the middle of the two."""
    res = _common(rec)
    res["kind"] = "backlash (measured from outside)"
    j = res["joint"]
    ups = [d for way, _, d in rec["ext"] if way == "up"]
    downs = [d for way, _, d in rec["ext"] if way == "down"]
    res["up_readings"], res["down_readings"] = ups, downs
    if not ups or not downs:
        res["errors"].append("measurements going up and going down are both needed "
                             "(%d up, %d down)" % (len(ups), len(downs)))
        return res
    mu, md = _mean(ups), _mean(downs)
    res["gap"] = md - mu
    if rec.get("expected") is None:
        res["backlash_up"] = (mu - md) / 2.0
        res["backlash_down"] = (md - mu) / 2.0
        res["warnings"].append("no --expected level: the backlash is split evenly "
                               "around the middle of the two readings")
    else:
        res["backlash_up"] = mu - rec["expected"]
        res["backlash_down"] = md - rec["expected"]
    res["up_spread"] = max(ups) - min(ups)
    res["down_spread"] = max(downs) - min(downs)
    if max(res["up_spread"], res["down_spread"]) >= abs(res["gap"]):
        res["warnings"].append("the readings scatter as much as the backlash: measure "
                               "more carefully or with more repetitions")
    reps = int(rec["header"].get("reps", 0) or 0)
    if reps and (len(ups) != reps or len(downs) != reps):
        res["warnings"].append("%d repetitions asked, %d up and %d down measured"
                               % (reps, len(ups), len(downs)))
    res["commands"] += ["set backlash_up.%d %s" % (j, _cmd_value(res["backlash_up"])),
                        "set backlash_down.%d %s" % (j, _cmd_value(res["backlash_down"]))]
    return res


def _print_backlash_outside(res):
    if "gap" not in res:
        return
    print("readings going up:   " + " ".join("%.3f" % x for x in res["up_readings"]))
    print("readings going down: " + " ".join("%.3f" % x for x in res["down_readings"]))
    print("backlash (down - up) %.4f deg; spread up %.4f, down %.4f"
          % (res["gap"], res["up_spread"], res["down_spread"]))
    print("backlash_up %.4f deg, backlash_down %.4f deg"
          % (res["backlash_up"], res["backlash_down"]))


def analyze_backlash(rec):
    """Backlash per direction: the mean of meas - set at the dwells after each
    approach, added to the configured bu / bd; the outside variant when the
    header says outside=1 or the recording has `cal ext` lines."""
    if int(rec["header"].get("outside", 0) or 0) or rec["ext"]:
        return analyze_backlash_outside(rec)
    res = _common(rec)
    s = rec["samples"]
    if res["closed"]:
        res["warnings"].append(
            "closed loop: the PID hides the backlash in meas-set; run the "
            "backlash test in open loop (meas-motor is shown as a check)")
    if res["joint"] not in ENCODER_ON_JOINT:
        res["warnings"].append(
            "J%d reads its encoder on the motor: it cannot see its backlash"
            % res["joint"])
    up, down = [], []
    for run in dwell_runs(s):
        i0, i1 = run
        if i0 == 0 or _duration(s, run) < BACKLASH_DWELL_MIN_S:
            continue
        step = s[i0][1] - s[i0 - 1][1]
        if abs(step) <= SET_EPS:
            continue
        tail = _tail(s, i0, i1)
        entry = {"t": s[i0][0], "set": s[i0][1],
                 "error": _mean(x[2] - x[1] for x in tail),
                 "meas_minus_motor": _mean(x[2] - x[3] for x in tail)}
        (up if step > 0 else down).append(entry)
    res["up"], res["down"] = up, down
    reps = int(rec["header"].get("reps", 0))
    if reps and (len(up) != reps or len(down) != reps):
        res["warnings"].append("expected %d approaches each way, found %d up "
                               "and %d down" % (reps, len(up), len(down)))
    for name, lst, cur, key in (("up", up, res["bu"], "backlash_up"),
                                ("down", down, res["bd"], "backlash_down")):
        errs = [e["error"] for e in lst]
        if not errs:
            res["errors"].append("no dwell after an approach going %s" % name)
            continue
        res[name + "_mean"] = _mean(errs)
        res[name + "_spread"] = max(errs) - min(errs)
        res[name + "_std"] = _std(errs)
        res[key] = cur + _mean(errs)
        res["commands"].append("set %s.%d %s"
                               % (key, res["joint"], _cmd_value(res[key])))
    return res


def _print_backlash(res):
    if res["kind"].startswith("backlash (measured"):
        _print_backlash_outside(res)
        return
    print("approach  rep  at(deg)   meas-set   meas-motor")
    for name in ("up", "down"):
        for k, e in enumerate(res.get(name, []), 1):
            print("%-8s %4d  %8.3f  %9.4f  %11.4f"
                  % (name, k, e["set"], e["error"], e["meas_minus_motor"]))
    for name, cur, key in (("up", res["bu"], "backlash_up"),
                           ("down", res["bd"], "backlash_down")):
        if name + "_mean" in res:
            print("%-4s mean residual %+.4f deg, spread %.4f, std %.4f; "
                  "configured %g -> %s %.4f"
                  % (name, res[name + "_mean"], res[name + "_spread"],
                     res[name + "_std"], cur, key, res[key]))


# ---------------------------------------------------------------- step

def _crossing(seg, t_step, r_of, level):
    """Interpolated time (from the step) when r first reaches level."""
    prev = None
    for x in seg:
        r = r_of(x)
        if r >= level:
            if prev is None:
                return x[0] - t_step
            rp = r_of(prev)
            f = (level - rp) / (r - rp) if r != rp else 1.0
            return prev[0] + f * (x[0] - prev[0]) - t_step
        prev = x
    return None


def _step_metrics(s, i, i_end, i_prev):
    """The step whose new setpoint first shows at sample i; its dwell runs
    to i_end (inclusive); the previous dwell starts at i_prev."""
    before, after = s[i - 1][1], s[i][1]
    size = after - before
    t_step = (s[i - 1][0] + s[i][0]) / 2.0     # the jump is between samples
    pre = _tail(s, i_prev, i - 1, STEADY_WINDOW_S)
    y0 = _mean(x[2] for x in pre)
    seg = s[i:i_end + 1]
    steady = _tail(s, i, i_end, STEADY_WINDOW_S)
    y_final = _mean(x[2] for x in steady)
    span = y_final - y0
    out = {"from": before, "to": after, "size": size, "t": t_step,
           "dwell_s": s[i_end][0] - t_step,
           "steady_error": _mean(x[2] - x[1] for x in steady)}
    r_of = lambda x: (x[2] - y0) / size
    out["rise_time"] = None
    t10 = _crossing(seg, t_step, r_of, 0.1)
    t90 = _crossing(seg, t_step, r_of, 0.9)
    if t10 is not None and t90 is not None:
        out["rise_time"] = t90 - t10
    peak = max((x[2] - y0) / span for x in seg) if abs(span) > 1e-9 else 1.0
    out["overshoot_pct"] = max(0.0, (peak - 1.0) * 100.0)
    band = max(SETTLE_FRACTION * abs(size), SETTLE_MIN_DEG)
    out["band"] = band
    outside = [k for k, x in enumerate(seg) if abs(x[2] - after) > band]
    if not outside:
        out["settling_time"] = max(0.0, seg[0][0] - t_step)
    elif outside[-1] == len(seg) - 1:
        out["settling_time"] = None
    else:
        out["settling_time"] = seg[outside[-1] + 1][0] - t_step
    return out


def analyze_step(rec):
    """Metrics of the first two setpoint jumps (up and down) and tuning hints
    for the PID gains."""
    res = _common(rec)
    s = rec["samples"]
    if not res["closed"]:
        res["warnings"].append("open loop (closed=0): the PID gains were "
                               "not in use")
    amp = abs(res["amp"])
    threshold = amp / 2.0 if amp > 0 else 10 * SET_EPS
    jumps = [i for i in range(1, len(s)) if abs(s[i][1] - s[i - 1][1]) > threshold]
    steps = []
    prev_start = 0
    for k, i in enumerate(jumps[:2]):
        i_end = jumps[k + 1] - 1 if k + 1 < len(jumps) else len(s) - 1
        m = _step_metrics(s, i, i_end, prev_start)
        m["name"] = "up" if m["size"] > 0 else "down"
        m["partial"] = m["dwell_s"] < 2.0 - 0.1
        if m["partial"]:
            res["warnings"].append("the %s step's dwell is %.2f s, shorter "
                                   "than 2 s: its figures are partial"
                                   % (m["name"], m["dwell_s"]))
        steps.append(m)
        prev_start = i
    if not steps:
        res["errors"].append("no step in the setpoint")
    res["steps"] = steps
    hints = []
    for m in steps:
        if m["overshoot_pct"] > 10.0:
            hints.append("%s step: overshoot %.1f %% > 10 %%: lower kp or add kd"
                         % (m["name"], m["overshoot_pct"]))
        if abs(m["steady_error"]) > 0.2:
            hints.append("%s step: steady error %.3f deg > 0.2: add ki"
                         % (m["name"], m["steady_error"]))
        if m["settling_time"] is None:
            hints.append("%s step: not settled within the dwell" % m["name"])
        if m["rise_time"] is None:
            hints.append("%s step: never reached 90 %%: raise kp (or check "
                         "the joint is free)" % m["name"])
    res["hints"] = hints
    return res


def _print_step(res):
    print("step   from -> to (deg)       rise(s)  overshoot(%)  settle(s)  "
          "steady err(deg)  band(deg)")
    for m in res["steps"]:
        print("%-5s %8.3f -> %-8.3f  %8s  %12.1f  %9s  %15.4f  %9.3f%s"
              % (m["name"], m["from"], m["to"], _fmt(m["rise_time"], 3),
                 m["overshoot_pct"], _fmt(m["settling_time"], 3),
                 m["steady_error"], m["band"],
                 "  (partial)" if m["partial"] else ""))
    print("gains in use: kp=%g ki=%g kd=%g" % tuple(
        res.get(k, 0.0) for k in ("kp", "ki", "kd")))
    if res["hints"]:
        for h in res["hints"]:
            print("HINT (a rule of thumb, not a computed gain): " + h)
    else:
        print("HINT: nothing obvious to change")


# ---------------------------------------------------------------- sweep

def chirp_phase(tau, f0, f1, T):
    return 2.0 * math.pi * (f0 * tau + (f1 - f0) * tau * tau / (2.0 * T))


def chirp_freq(tau, f0, f1, T):
    return f0 + (f1 - f0) * tau / T


def _chirp_start(s, first, amp, f0, f1, T):
    """Time the chirp started: the first dwell ends at s[first[1]]; the next
    sample's setpoint gives how far into the chirp it is."""
    i1 = first[1]
    t_last = s[i1][0]
    if i1 + 1 >= len(s) or amp == 0:
        return t_last
    v = max(-1.0, min(1.0, (s[i1 + 1][1] - s[0][1]) / amp))
    phi = math.asin(v)
    a, b = math.pi * (f1 - f0) / T, 2.0 * math.pi * f0
    if phi <= 0:
        return t_last
    if abs(a) < 1e-12:
        tau = phi / b if b > 0 else 0.0
    else:
        disc = b * b + 4.0 * a * phi
        tau = (-b + math.sqrt(disc)) / (2.0 * a) if disc >= 0 else 0.0
    t_c = s[i1 + 1][0] - tau
    return min(max(t_c, t_last), s[i1 + 1][0])


def _window_for_cycles(tau, f0, f1, T, cycles):
    """The length from tau into the chirp that holds `cycles` periods."""
    f, k = max(chirp_freq(tau, f0, f1, T), 1e-6), (f1 - f0) / T
    if abs(k) < 1e-12:
        return cycles / f
    disc = f * f + 2.0 * k * cycles
    if disc <= 0:
        return float("inf")
    return (-f + math.sqrt(disc)) / k


def analyze_sweep(rec, window=1.0):
    """Gain and phase lag of meas against set, window by window along the
    chirp, and the frequency where the gain falls under 0.707."""
    res = _common(rec)
    s = rec["samples"]
    h = rec["header"]
    f0, f1, T = float(h.get("f0", 0)), float(h.get("f1", 0)), float(h.get("s", 0))
    amp = res["amp"]
    res.update(f0=f0, f1=f1, T=T, rows=[], cutoff_hz=None)
    if T <= 0 or f1 <= 0 or amp == 0 or len(s) < 10:
        res["errors"].append("no chirp to analyse (s, f1, amp or samples)")
        return res
    dt = _mean(s[k + 1][0] - s[k][0] for k in range(len(s) - 1))
    res["sample_rate_hz"] = 1.0 / dt if dt > 0 else None
    if dt > 0 and max(f0, f1) * dt > 0.2:
        res["warnings"].append("fewer than 5 samples per cycle above %.1f Hz: "
                               "the high-frequency rows are rough"
                               % (0.2 / dt))
    first = dwell_runs(s)[0]
    t_c = _chirp_start(s, first, amp, f0, f1, T)
    t_end = min(t_c + T, s[-1][0])
    if t_end < t_c + T - dt:
        res["warnings"].append("the chirp is cut at %.2f s of %.2f s"
                               % (t_end - t_c, T))
    res["chirp_start_s"] = t_c
    w = t_c
    prev_lag = None
    while w < t_end - 1e-9:
        length = max(window, _window_for_cycles(w - t_c, f0, f1, T,
                                                SWEEP_MIN_CYCLES))
        we = min(w + length, t_end)
        if we - w < 0.5 * length:
            break
        pts = [x for x in s if w <= x[0] < we]
        w = we
        if len(pts) < 6:
            continue
        ph = [chirp_phase(x[0] - t_c, f0, f1, T) for x in pts]
        fs = _sine_fit(ph, [x[1] for x in pts])
        fm = _sine_fit(ph, [x[2] for x in pts])
        if fs is None or fm is None or fs[0] <= 0:
            continue
        lag = math.degrees(fs[1] - fm[1])
        lag = (lag + 180.0) % 360.0 - 180.0
        if prev_lag is not None:                 # unwrap along the sweep
            while lag - prev_lag > 180.0:
                lag -= 360.0
            while lag - prev_lag < -180.0:
                lag += 360.0
        prev_lag = lag
        tm = (pts[0][0] + pts[-1][0]) / 2.0
        res["rows"].append({"t": tm - t_c, "freq": chirp_freq(tm - t_c, f0, f1, T),
                            "gain": fm[0] / fs[0], "phase_lag": lag,
                            "n": len(pts)})
    rows = res["rows"]
    for k, r in enumerate(rows):
        if r["gain"] < GAIN_CUTOFF:
            if k == 0:
                res["cutoff_hz"] = r["freq"]
                res["warnings"].append("the gain is under 0.707 already at "
                                       "the first window")
            else:
                p = rows[k - 1]
                f = (p["gain"] - GAIN_CUTOFF) / (p["gain"] - r["gain"])
                res["cutoff_hz"] = p["freq"] + f * (r["freq"] - p["freq"])
            break
    if not rows:
        res["errors"].append("no window could be fitted")
    return res


def _print_sweep(res):
    print("chirp %g -> %g Hz in %g s, amplitude %g deg, starts at %.3f s"
          % (res["f0"], res["f1"], res["T"], res["amp"], res["chirp_start_s"]))
    print("   t(s)   freq(Hz)    gain   gain(dB)  phase lag(deg)  samples")
    for r in res["rows"]:
        db = 20.0 * math.log10(r["gain"]) if r["gain"] > 0 else float("-inf")
        print("%7.2f  %9.3f  %6.3f  %8.2f  %14.1f  %7d"
              % (r["t"], r["freq"], r["gain"], db, r["phase_lag"], r["n"]))
    if res["cutoff_hz"] is not None:
        print("gain under 0.707 (-3 dB) from about %.3f Hz" % res["cutoff_hz"])
    else:
        print("gain stays over 0.707 (-3 dB) over the whole sweep")


# ---------------------------------------------------------------- main

ANALYZERS = {"reduction": analyze_reduction, "backlash": analyze_backlash,
             "step": analyze_step, "sweep": analyze_sweep}
PRINTERS = {"reduction": _print_reduction, "backlash": _print_backlash,
            "step": _print_step, "sweep": _print_sweep}


def analyze(rec, window=1.0):
    """Runs the analyser of the recording's kind and adds the gains and the
    warnings common to all kinds; None for an unknown kind."""
    kind = rec["kind"]
    if kind not in ANALYZERS:
        return None
    res = (analyze_sweep(rec, window) if kind == "sweep"
           else ANALYZERS[kind](rec))
    for k in ("kp", "ki", "kd"):
        res[k] = float(rec["config"].get(k, 0.0))
    if rec["restarts"]:
        res["warnings"].append("the file holds %d earlier test(s): only the "
                               "last one is analysed" % rec["restarts"])
    if not rec["config"]:
        res["warnings"].append("no 'cal config' line")
    if rec.get("dropped"):
        res["warnings"].append("the board dropped %d sample(s) (its queue was full): "
                               "the gaps are in the data" % rec["dropped"])
    return res


def main(argv=None):
    """Reads the recording, prints the analysis and the commands to apply;
    returns 2 for a file with no usable header, 1 when nothing could be
    analysed, else 0."""
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("file", help="the recording (arm_console.py --record)")
    ap.add_argument("--csv", metavar="OUT", help="write the samples as CSV")
    ap.add_argument("--expected", type=float, metavar="DEG",
                    help="backlash from outside: the level the link should read "
                         "at the test's position (else the two ways are split evenly)")
    ap.add_argument("--window", type=float, default=1.0,
                    help="sweep: window length in s (at least %g periods)"
                    % SWEEP_MIN_CYCLES)
    args = ap.parse_args(argv)
    rec = read_recording(args.file)
    rec["expected"] = args.expected
    if args.csv:
        write_csv(rec, args.csv)
        print("%d samples written to %s" % (len(rec["samples"]), args.csv))
    if rec["kind"] is None:
        print("no 'cal start' line in %s" % args.file)
        return 2
    if rec["kind"] not in KINDS:
        print("unknown test kind '%s'" % rec["kind"])
        return 2
    h = rec["header"]
    print("test %s, J%d, amp %g deg, %d samples%s"
          % (rec["kind"], int(h.get("j", 0)), float(h.get("amp", 0)),
             len(rec["samples"]),
             (", ABORTED: " + rec["aborted"]) if rec["aborted"]
             else ("" if rec["done"] else ", no 'cal done' (cut short?)")))
    for line in rec["other"]:
        print("board: " + line)
    res = analyze(rec, args.window)
    for wmsg in res["warnings"]:
        print("WARNING: " + wmsg)
    if res["errors"]:
        for e in res["errors"]:
            print("cannot analyse: " + e)
    try:
        PRINTERS[rec["kind"]](res)
    except (KeyError, TypeError):
        pass                                     # nothing to print
    if res["commands"]:
        print()
        print("To apply (arm_console.py), then 'save' with the arm disarmed:")
        for c in res["commands"]:
            print("  " + c)
    return 1 if res["errors"] and not res["commands"] and not (
        res.get("steps") or res.get("rows")) else 0


if __name__ == "__main__":
    sys.exit(main())
