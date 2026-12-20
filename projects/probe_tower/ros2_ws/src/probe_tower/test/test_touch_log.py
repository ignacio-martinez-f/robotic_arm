# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

import pytest

from probe_tower import touch_log, tower


def faces():
    return tower.faces(tower.FACES, tower.POSITIONS["C"])


def test_compare_along_the_press_direction():
    z = faces()["z"]                      # (239, -5, top) mm, pressed down
    trip = z.point[2] - 0.0005            # it fires 0.5 mm in
    exp, meas, err, across = touch_log.compare(z, 0.0005, (0.239, -0.005, trip))
    assert exp == pytest.approx(-trip)    # along -z
    assert err == pytest.approx(0.0, abs=1e-9)
    assert across == pytest.approx(0.0, abs=1e-9)
    # 0.2 mm higher than where it fires: the arm says it went less deep
    _, _, err, across = touch_log.compare(z, 0.0005, (0.242, -0.001, trip + 0.0002))
    assert err == pytest.approx(-0.0002)
    assert across == pytest.approx(0.005)


def test_compare_on_x():
    x = faces()["x"]                      # (x, -21, 100) mm, pressed towards +x
    # 0.3 mm past where it fires (0.5 mm in)
    _, _, err, _ = touch_log.compare(x, 0.0005, (x.point[0] + 0.0008, -0.021, 0.100))
    assert err == pytest.approx(0.0003)


def test_pressed_face():
    assert touch_log.pressed_face({"x": False, "z": True}, []) == "z"
    assert touch_log.pressed_face({"x": True, "z": True}, []) is None
    assert touch_log.pressed_face({"x": False}, ["x"]) == "x"
    assert touch_log.pressed_face({"x": False}, ["x", "z"]) is None
    assert touch_log.pressed_face(None, []) is None


def test_place():
    assert touch_log.place("C z +x4 pass 12") == "C z +x4"
    assert touch_log.place("C z centre") == "C z centre"
    assert touch_log.place("") == ""


def test_file_and_summary(tmp_path):
    log = touch_log.TouchLog(tmp_path, ["a header"])
    for i, e in enumerate((0.30, 0.34, 0.32)):
        log.add({"hit": True, "face": "z", "position": "C", "label": f"C z +x4 pass {i + 1}",
                 "capture": "touch", "error_mm": e})
        log.add({"hit": True, "face": "z", "position": "C", "label": f"C z +x4 pass {i + 1}",
                 "capture": "first", "error_mm": 0.5})
    log.add({"hit": False, "position": "C", "label": "z", "capture": "touch"})
    rows = touch_log.read(log.path)
    assert len(rows) == 7 and rows[0]["error_mm"] == pytest.approx(0.30)
    groups = touch_log.summary(rows)
    assert set(groups) == {("C", "z", "C z +x4", "touch"), ("C", "z", "C z +x4", "first")}
    s = groups[("C", "z", "C z +x4", "touch")]
    assert s["n"] == 3
    assert s["mean"] == pytest.approx(0.32)
    assert s["spread"] == pytest.approx(0.04)
    assert touch_log.report_main([log.path]) == 0
    assert open(log.path).readline() == "# a header\n"
