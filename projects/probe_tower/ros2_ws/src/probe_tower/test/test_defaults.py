# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""The code's fallback for `active_level` equals the value in config/probe.yaml.
ProbeNode needs rclpy to be built, so both files are read as text."""
import ast
from pathlib import Path

import yaml

PKG = Path(__file__).resolve().parent.parent


def declared_default(name):
    """The fallback of the `p("<name>", default)` call in ProbeNode.__init__."""
    tree = ast.parse((PKG / "probe_tower" / "probe_node.py").read_text(encoding="utf-8"))
    for node in ast.walk(tree):
        if (isinstance(node, ast.Call) and isinstance(node.func, ast.Name)
                and node.func.id == "p" and len(node.args) >= 2
                and isinstance(node.args[0], ast.Constant) and node.args[0].value == name):
            return ast.literal_eval(node.args[1])
    raise AssertionError(f"no declaration of {name}")


def test_active_level_fallback_matches_the_config():
    cfg = yaml.safe_load((PKG / "config" / "probe.yaml").read_text(encoding="utf-8"))
    params = next(iter(cfg.values()))["ros__parameters"]
    assert declared_default("active_level") == params["active_level"] == "low"
