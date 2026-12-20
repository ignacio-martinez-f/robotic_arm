# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""check on the examples' sheets, in both languages, and on tools that break the contract.

check starts each tool from its sheet as BARC will (the gripper: its driver
first, then the adapter), in a ROS domain of its own, runs every action, the
stop and a cancel, and brings it all down. The examples must pass with no
failure; a sheet that asks for an action the node does not serve, and a node
that is not there, must not.
"""

import io
import os

import yaml

from barc_tool_sdk.check import run_check

SHEETS = os.path.join(os.environ.get("EXAMPLES_SHARE", ""), "sheets")


def _sheet(tmp_path, name, change=None):
    with open(os.path.join(SHEETS, f"{name}.yaml"), encoding="utf-8") as fh:
        data = yaml.safe_load(fh)
    if change:
        change(data)
    path = tmp_path / f"{name}.yaml"
    path.write_text(yaml.safe_dump(data, allow_unicode=True, sort_keys=False), encoding="utf-8")
    return str(path)


def _check(path):
    out = io.StringIO()
    report = run_check(path, out=out)
    return report, out.getvalue()


def _cpp(data):
    for e in data["driver"]["start"]:
        if "run" in e:
            e["run"]["executable"] = e["run"]["executable"].replace("_py", "_cpp")


def test_the_screwdriver_passes(tmp_path):
    report, text = _check(_sheet(tmp_path, "example_screwdriver"))
    assert report.failures == 0, text
    assert "ended by the stop" in text and "cancelled" in text, text
    assert "everything that was started is down" in text, text


def test_the_cpp_screwdriver_passes(tmp_path):
    report, text = _check(_sheet(tmp_path, "example_screwdriver", _cpp))
    assert report.failures == 0, text


def test_the_gripper_with_its_driver_passes(tmp_path):
    report, text = _check(_sheet(tmp_path, "example_gripper"))
    assert report.failures == 0, text
    assert "driver: ready" in text and "adapter: ready" in text, text
    assert "close_to 40: done" in text, text


def test_the_cpp_gripper_adapter_passes(tmp_path):
    report, text = _check(_sheet(tmp_path, "example_gripper", _cpp))
    assert report.failures == 0, text


def test_an_action_the_node_does_not_serve_fails(tmp_path):
    def add(data):
        data["actions"]["drill"] = {"timeout": 5}
    report, text = _check(_sheet(tmp_path, "example_screwdriver", add))
    assert report.failures >= 1
    assert "'drill' is in the sheet, and the node does not serve it" in text, text
    assert "everything that was started is down" in text, text


def test_a_node_that_never_comes_fails(tmp_path):
    def wrong_node(data):
        data["driver"]["node"] = "/not_the_screwdriver"
        data["driver"]["ready_timeout"] = 5
    report, text = _check(_sheet(tmp_path, "example_screwdriver", wrong_node))
    assert report.failures >= 1
    assert "nothing on /not_the_screwdriver/state" in text, text
