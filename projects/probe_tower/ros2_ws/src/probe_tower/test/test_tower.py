# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""The tower's geometry and the simulated switches."""
from pathlib import Path

import pytest
import yaml

from probe_tower import tower

CONFIG = Path(__file__).resolve().parent.parent / "config" / "probe.yaml"
P = yaml.safe_load(CONFIG.read_text())["probe"]["ros__parameters"]
DEFS = {k: P[f"face_{k}"] for k in P["inputs"]}


def faces(pos="C"):
    return tower.faces(DEFS, P[f"position_{pos}"], P["table_z_mm"], P["disc_radius_mm"])


def test_faces_match_the_template():
    # Position C as the A3 template prints it (generar_palpador.py), with the
    # faces measured on the printed tower on 2026-12-11 (REAL_MEASUREMENTS.md).
    f = faces("C")
    assert f["x"].point == pytest.approx((0.22034, -0.021, 0.100))
    assert f["y"].point == pytest.approx((0.255, 0.03946, 0.100))
    assert f["z"].point == pytest.approx((0.239, -0.005, 0.1252))
    assert f["x"].direction == (1.0, 0.0, 0.0)
    assert f["z"].direction == (0.0, 0.0, -1.0)
    i = faces("I")
    assert i["z"].point == pytest.approx((0.199, 0.115, 0.1252))


def test_press_depth_and_offset():
    f = faces()["z"]
    depth, off = tower.press(f, (0.239, -0.005, f.point[2] - 0.001))
    assert depth == pytest.approx(0.001) and off == pytest.approx(0.0)
    depth, off = tower.press(f, (0.239 + 0.003, -0.005, f.point[2] + 0.0052))
    assert depth == pytest.approx(-0.0052) and off == pytest.approx(0.003)


def test_trip_release_hysteresis():
    sim = tower.SimProbe(faces(), 0.5, 0.3, 1.8)
    fx = faces()["x"].point

    def at(d_mm, lateral_mm=0.0):
        return sim.update((fx[0] + d_mm / 1000, fx[1] + lateral_mm / 1000, fx[2]))

    assert at(-5)[0]["x"] is False
    assert at(0.4)[0]["x"] is False
    assert at(0.5)[0]["x"] is True
    assert at(0.35)[0]["x"] is True        # still pressed: above release
    assert at(0.29)[0]["x"] is False
    assert at(1.0, lateral_mm=9.5)[0]["x"] is False   # beside the disc
    state, over = at(2.0)
    assert state["x"] is True and over == ["x"]
    assert state["y"] is False and state["z"] is False


def test_bad_settings():
    with pytest.raises(ValueError):
        tower.SimProbe(faces(), 0.5, 0.6, 1.8)
    with pytest.raises(ValueError):
        tower.faces({"x": [0, 0, 0, 0, 0, 0]}, (0, 0))


def test_yaml_repeats_the_defaults():
    for k, v in tower.FACES.items():
        assert P[f"face_{k}"] == v
    for k, v in tower.POSITIONS.items():
        assert P[f"position_{k}"] == v


def test_rcl_reads_the_yaml():
    # rcl parses params files as YAML 1.1, where a bare y in inputs is a bool
    # and the node does not start. PyYAML above (YAML 1.2) does not notice, so
    # this goes through rcl.
    import rclpy
    ctx = rclpy.Context()
    rclpy.init(args=["--ros-args", "--params-file", str(CONFIG)], context=ctx)
    ctx.shutdown()


def test_each_switch_its_own_numbers():
    # Z trips at 0.69 and stops at 1.41; X keeps the common 0.5 / 0.3 / 1.8.
    sim = tower.SimProbe(faces(), 0.5, 0.3, 1.8, per={"z": (0.69, 0.68, 1.41)})
    fz, fx = faces()["z"].point, faces()["x"].point
    assert sim.update((fz[0], fz[1], fz[2] - 0.00065))[0]["z"] is False
    assert sim.update((fz[0], fz[1], fz[2] - 0.00070))[0]["z"] is True
    state, over = sim.update((fz[0], fz[1], fz[2] - 0.00145))
    assert over == ["z"]
    assert sim.update((fx[0] + 0.0005, fx[1], fx[2]))[0]["x"] is True
    with pytest.raises(ValueError):
        tower.SimProbe(faces(), per={"z": (0.69, 0.70, 1.41)})


def test_the_configured_switches_leave_room():
    # The routine's floor (1.2 mm past the released disc) must be past the
    # trip and short of the stop, as configured for Z.
    t, r, o = P["switch_z"]
    assert r < t < 1.2 < o
