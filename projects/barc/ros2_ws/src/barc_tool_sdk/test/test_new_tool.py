# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""new_tool's packages, read: what goes where, from a sheet or from --actions.

That they build and run, in both languages and both kinds, is tested in
barc_tool_examples (test_generated.py), where the SDK is installed.
"""

import os
import py_compile

import pytest
import yaml

from barc_tool_sdk import new_tool

# A sheet to generate from. The `description:` texts are free operator text, so
# any language goes there (these are Spanish); they only end up in comments.
SHEET = """
info: {description: Atornillador, supply_v: 24.0}
mount: {tcp_mm: [0, 0, 92], rpy_deg: [0, 0, 0], mass_kg: 0.42, com_mm: [0, 0, 40]}
driver: {type: external, node: /driver_x}
actions:
  screw:
    arg: {unit: "N·m", range: [0.2, 2.0], default: 1.2}
    timeout: 15
    results: {torque: "N·m", turns: ""}
    description: atornillar hasta el torque
  unscrew: {timeout: 15, description: soltar}
  delete: {timeout: 5}
  toggle: [screw, unscrew]
"""


@pytest.fixture
def library(tmp_path, monkeypatch):
    monkeypatch.setenv("BARC_DATA_DIR", str(tmp_path / "data"))
    return tmp_path / "data" / "tools"


def test_from_actions_python_writes_package_and_draft_sheet(tmp_path, library):
    package, notes = new_tool.generate("my_tool", "python", actions=["open", "close_to"],
                                       dest=tmp_path)
    for rel in ("package.xml", "setup.py", "setup.cfg", "README.md", "resource/my_tool",
                "my_tool/__init__.py", "my_tool/my_tool_node.py"):
        assert os.path.isfile(os.path.join(package, rel)), rel
    node = os.path.join(package, "my_tool", "my_tool_node.py")
    py_compile.compile(node, doraise=True)
    text = open(node, encoding="utf-8").read()
    assert 'super().__init__("my_tool")' in text
    assert '@BarcTool.action("open")' in text and "def close_to(self, goal):" in text
    assert "is not written yet" in text and "def on_estop(self):" in text
    assert os.access(node, os.X_OK)

    sheet = yaml.safe_load(open(library / "my_tool.yaml", encoding="utf-8"))
    assert sheet["driver"]["type"] == "external" and sheet["driver"]["node"] == "/my_tool"
    assert sheet["driver"]["start"] == [
        {"name": "my_tool", "run": {"package": "my_tool", "executable": "my_tool_node"}}]
    assert list(sheet["actions"]) == ["open", "close_to"]
    assert any("draft sheet written" in n for n in notes)


def test_from_the_library_sheet_cpp_adapter(tmp_path, library):
    library.mkdir(parents=True)
    (library / "driver_x.yaml").write_text(SHEET, encoding="utf-8")
    package, notes = new_tool.generate("driver_x", "cpp", adapter=True, dest=tmp_path)
    src = open(os.path.join(package, "src", "driver_x_node.cpp"), encoding="utf-8").read()
    # The sheet's actions, with their value and results in the comments.
    assert 'register_action("screw", [this](Goal & g) {return screw(g);});' in src
    assert "Its value is in N·m, from 0.2 to 2.0, 1.2 when not given." in src
    assert 'Result::ok({{"torque", 0.0, "N·m"}, {"turns", 0.0}})' in src
    # A C++ word is not a method name; a toggle is not an action of its own.
    assert "Result delete_action(Goal & goal)" in src
    assert '"toggle"' not in src
    assert any("toggles left out" in n for n in notes)
    # The adapter's stand-in driver, and nothing written over the sheet.
    assert "std_srvs::srv::Trigger" in src and "call_driver(goal)" in src
    cmake = open(os.path.join(package, "CMakeLists.txt"), encoding="utf-8").read()
    assert "find_package(std_srvs REQUIRED)" in cmake
    assert (library / "driver_x.yaml").read_text(encoding="utf-8") == SHEET


def test_the_adapter_draft_lists_the_driver_first(tmp_path, library):
    new_tool.generate("grip", "python", adapter=True, actions=["open"], dest=tmp_path)
    sheet = yaml.safe_load(open(library / "grip.yaml", encoding="utf-8"))
    names = [e["name"] for e in sheet["driver"]["start"]]
    assert names == ["driver", "grip"]
    assert "launch" in sheet["driver"]["start"][0]


def test_nothing_is_written_over(tmp_path, library):
    new_tool.generate("twice", "python", actions=["a"], dest=tmp_path)
    with pytest.raises(ValueError, match="already exists"):
        new_tool.generate("twice", "cpp", actions=["a"], dest=tmp_path)


def test_a_bad_name_is_refused(tmp_path, library):
    with pytest.raises(ValueError, match="package name"):
        new_tool.generate("My-Tool", dest=tmp_path)


def test_no_sheet_and_no_actions_is_one_action(tmp_path, library):
    package, _ = new_tool.generate("bare", "python", dest=tmp_path, write_sheet=False)
    text = open(os.path.join(package, "bare", "bare_node.py"), encoding="utf-8").read()
    assert '@BarcTool.action("run")' in text and "def run_action(self, goal):" in text
    assert not (library / "bare.yaml").exists()


def test_the_command_line(tmp_path, library, capsys):
    rc = new_tool.main(["cli_tool", "--lang", "cpp", "--actions", "a, b",
                        "--dest", str(tmp_path), "--no-sheet"])
    assert rc == 0
    assert "colcon build --packages-select cli_tool" in capsys.readouterr().out
    assert new_tool.main(["cli_tool", "--dest", str(tmp_path)]) == 1
