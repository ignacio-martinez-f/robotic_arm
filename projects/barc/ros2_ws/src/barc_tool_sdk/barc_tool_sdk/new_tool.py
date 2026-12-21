# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""new_tool: the package of an external tool's node, written from a template.

    ros2 run barc_tool_sdk new_tool NAME [--lang python|cpp] [--adapter]
                                         [--actions a,b,...] [--sheet FILE]
                                         [--dest DIR] [--no-sheet]

It writes the ROS 2 package NAME in DIR (the current folder by default): the
node NAME_node with BARC's side already in place (barc_tool_sdk) and one
method per action, left for the programmer to fill in. Two kinds:

  from scratch  the node talks to the hardware itself (the default)
  --adapter     the node translates for a ROS 2 driver that already exists;
                a std_srvs/Trigger client stands in for the driver's
                interface, to be replaced with the real one

The actions come from the tool's sheet when there is one -- --sheet FILE, or
NAME.yaml in BARC's tool library -- with their argument, results and
description in the comments; otherwise from --actions. When the library has
no NAME.yaml, a draft sheet is written there (driver: external, `start`
already listing the node, and the driver for an adapter), unless --no-sheet.
Nothing that exists is overwritten.

WHAT IT WRITES
  Python (ament_python), in DIR/NAME:
    NAME/NAME_node.py   the node, a BarcTool subclass with one method per action
    NAME/__init__.py    empty
    resource/NAME       empty marker file for the ament index
    package.xml, setup.py, setup.cfg, README.md
  C++ (ament_cmake), in DIR/NAME:
    src/NAME_node.cpp   the node, a barc_tool_sdk::BarcTool subclass
    package.xml, CMakeLists.txt, README.md
  Both: the draft sheet NAME.yaml in BARC's tool library, as described above.

WHAT IT DOES NOT DO
  It does not build the package and does not write the tool's logic: every
  method is left as a TODO. It does not need ROS running; it imports
  barc_tool_sdk only to read the names a method must not reuse.

WHY ONE FILE
  The file is over 600 lines (R6 of docs/en/conventions.md) because most of it
  is the template text of the files above, which is program output. One
  responsibility (writing a tool's package) and one command, so it is not
  divided: splitting the templates by language would need a third module for
  what both share (Action, camel, _kind, PACKAGE_XML) to avoid an import
  cycle, with no gain for a reader.

The guide: docs/en/packages/barc_tool_sdk.md.
"""

import argparse
import datetime
import keyword
import os
import re
import sys

import yaml

NAME_RE = re.compile(r"^[a-z][a-z0-9_]*$")

# C++ words an action may not be named as a method.
CPP_KEYWORDS = {
    "alignas", "alignof", "and", "and_eq", "asm", "auto", "bitand", "bitor", "bool",
    "break", "case", "catch", "char", "class", "compl", "concept", "const",
    "consteval", "constexpr", "constinit", "const_cast", "continue", "decltype",
    "default", "delete", "do", "double", "dynamic_cast", "else", "enum", "explicit",
    "export", "extern", "false", "float", "for", "friend", "goto", "if", "inline",
    "int", "long", "mutable", "namespace", "new", "noexcept", "not", "not_eq",
    "nullptr", "operator", "or", "or_eq", "private", "protected", "public",
    "register", "reinterpret_cast", "requires", "return", "short", "signed",
    "sizeof", "static", "static_assert", "static_cast", "struct", "switch",
    "template", "this", "thread_local", "throw", "true", "try", "typedef",
    "typeid", "typename", "union", "unsigned", "using", "virtual", "void",
    "volatile", "wchar_t", "while", "xor", "xor_eq", "main",
}
# What a tool's method must not hide: BarcTool's and rclcpp::Node's own names.
CPP_TAKEN = {
    "on_estop", "on_shutdown", "simulated", "estop", "running", "tool_name",
    "register_action", "set_ready", "set_status", "set_value", "clear_value",
    "set_fault", "now", "get_logger", "get_name", "get_clock", "declare_parameter",
    "get_parameter", "create_publisher", "create_subscription", "create_client",
    "create_service", "create_wall_timer", "create_timer", "call_driver",
    "watch_driver",
}


# ----------------------------------------------------------------------
# What the package is made from
# ----------------------------------------------------------------------
class Action:
    """One action, as the sheet (or --actions) says it."""

    def __init__(self, name, spec=None):
        spec = spec if isinstance(spec, dict) else {}
        self.name = name
        self.description = str(spec.get("description", "") or "")
        arg = spec.get("arg")
        self.arg = arg if isinstance(arg, dict) else None
        results = spec.get("results")
        self.results = results if isinstance(results, dict) else {}
        self.timeout = spec.get("timeout")

    def arg_text(self):
        """The action's value in words (unit, range, default), for comments and the README."""
        if not self.arg:
            return "it takes no value"
        unit = self.arg.get("unit", "")
        parts = [f"in {unit}" if unit else "a number"]
        if "range" in self.arg:
            lo, hi = self.arg["range"]
            parts.append(f"from {lo} to {hi}")
        if "default" in self.arg:
            parts.append(f"{self.arg['default']} when not given")
        return "its value is " + ", ".join(parts)

    def method(self, taken):
        """The method name for this action: a valid identifier not in `taken`."""
        base = re.sub(r"[^0-9a-zA-Z_]", "_", self.name)
        if not base or base[0].isdigit():
            base = "action_" + base
        if base in taken:
            base += "_action"
        return base


def actions_from_sheet(path):
    """The actions of a sheet, and the ones skipped (toggle, initial), in its order."""
    with open(path, encoding="utf-8") as fh:
        sheet = yaml.safe_load(fh) or {}
    actions, skipped = [], []
    for name, spec in (sheet.get("actions") or {}).items():
        if not isinstance(spec, dict) and spec is not None:   # toggle, initial: name others
            skipped.append(name)
        else:
            actions.append(Action(str(name), spec))
    return actions, skipped


def _sentence(text):
    """The first letter up, the rest as it is ("N·m" stays N·m)."""
    return text[:1].upper() + text[1:]


def camel(name):
    """The class name for a package name: gripper_adapter -> GripperAdapter."""
    return "".join(p.capitalize() for p in name.split("_") if p) or "Tool"


def py_taken():
    """Names a Python method must not take: BarcTool's, Python's keywords, main, run."""
    try:
        from barc_tool_sdk.barc_tool import BarcTool
        return set(dir(BarcTool)) | set(keyword.kwlist) | {"main", "run"}
    except ImportError:          # rclpy missing: the names known by heart
        return CPP_TAKEN | set(keyword.kwlist) | {"main", "run", "action"}


# ----------------------------------------------------------------------
# Python
# ----------------------------------------------------------------------
def py_results(action):
    """The action's results as a Python dict literal with placeholder values, or "None"."""
    if not action.results:
        return "None"
    items = ", ".join(
        f'"{k}": (0.0, "{u}")' if u else f'"{k}": 0.0' for k, u in action.results.items())
    return "{" + items + "}"


def py_method(action, method, adapter):
    """The text of one action method of the Python node (from scratch or adapter)."""
    doc = action.description or action.name
    lines = [
        f'    @BarcTool.action("{action.name}")                  # BARC: the sheet\'s action',
        f"    def {method}(self, goal):",
        f'        """{doc}. {_sentence(action.arg_text())}."""',
    ]
    if adapter:
        lines += [
            f"        # TODO: translate '{action.name}' into the driver's request, and its",
            "        # answer into the sheet's results.",
            "        self._call_driver(goal)",
        ]
        if action.results:
            lines.append(f"        return {py_results(action)}   # TODO: from the driver's answer")
        else:
            lines.append("        return None")
    else:
        lines += [
            "        # TODO: do it. goal.value is the value (None when not given).",
            "        # Long work: look at goal.stopped in every loop (or use goal.wait()",
            "        # instead of time.sleep) and raise ToolError when it is stopped.",
            f"        raise ToolError(\"'{action.name}' is not written yet\")",
        ]
        if action.results:
            lines.append(f"        # The sheet's results: return {py_results(action)}")
    return "\n".join(lines)


PY_NODE = '''#!/usr/bin/env python3
"""{name}: a BARC external tool{kind_note}.

Written by new_tool on {date}, from {source}. The lines marked BARC are the
link with BARC, the same in every tool; the rest is yours. The guide:
barc_tool_sdk/NEW_TOOL_NODE.md.
"""
{imports}
from barc_tool_sdk import BarcTool, ToolError, run      # BARC: the link

# Your imports: whatever the tool needs.


class {cls}(BarcTool):

    def __init__(self):
        super().__init__("{name}")                    # BARC: the sheet's driver.node
{init}

{methods}

    def on_estop(self):                               # BARC: mandatory
{estop}
        self.set_status("stopped by the E-stop")
{helpers}

def main():
    run({cls})                                        # BARC: spins it properly


if __name__ == "__main__":
    main()
'''

PY_INIT_SCRATCH = '''        # TODO: connect to the hardware. In the simulator BARC sets simulated:
        # fake the hardware then, or say that you cannot:
        #     if self.simulated: ...
        # When it cannot work, say why instead of pretending to be ready:
        #     self.set_fault("no answer on /dev/ttyUSB0"); return
        self.set_status("idle")
        self.set_ready(True)                          # BARC: actions may come now'''

PY_INIT_ADAPTER = '''        # Where the driver is: the sheet's `params` set it for each installation.
        self.driver_service = self.declare_parameter(
            "driver_service", "/my_driver/trigger").value
        # TODO: the driver's real interface. A std_srvs/Trigger service stands
        # in here: replace it with the driver's action, topic or service (the
        # gripper adapter in barc_tool_examples drives an action). In a
        # reentrant group, so that its answers come in while an action waits.
        group = ReentrantCallbackGroup()
        self.driver = self.create_client(Trigger, self.driver_service,
                                         callback_group=group)
        self.create_timer(0.5, self._watch_driver, callback_group=group)
        self._up = None
        self._watch_driver()'''

PY_HELPERS_ADAPTER = '''
    # --- the driver -----------------------------------------------------------
    def _call_driver(self, goal):
        future = self.driver.call_async(Trigger.Request())
        while not future.done():
            if not goal.wait(0.02):                   # BARC: stop, E-stop, timeout, cancel
                raise ToolError("stopped before the driver answered")
        answer = future.result()
        if not answer.success:
            raise ToolError(f"the driver said no: {answer.message}")
        return answer

    def _watch_driver(self):
        up = self.driver.service_is_ready()
        if up != self._up:
            self._up = up
            self.set_status("idle" if up else f"waiting for the driver ({self.driver_service})")
            self.set_ready(up)                        # BARC: actions only with the driver
'''


def python_files(name, actions, adapter, source):
    """The Python package's files: {path inside the package: text}."""
    taken = py_taken()
    methods = "\n\n".join(py_method(a, a.method(taken), adapter) for a in actions)
    node = PY_NODE.format(
        name=name, cls=camel(name), date=datetime.date.today().isoformat(), source=source,
        kind_note=", an adapter to a ROS 2 driver" if adapter else ", written from scratch",
        imports=("\nfrom rclpy.callback_groups import ReentrantCallbackGroup\n"
                 "from std_srvs.srv import Trigger\n") if adapter else "",
        init=PY_INIT_ADAPTER if adapter else PY_INIT_SCRATCH,
        methods=methods,
        estop=("        # TODO: tell the driver to stop: cancel its goal, call its stop service."
               if adapter else
               "        # TODO: make the tool safe, NOW: cut its motors, release pressure..."),
        helpers=PY_HELPERS_ADAPTER if adapter else "")
    extra = "  <exec_depend>std_srvs</exec_depend>\n" if adapter else ""
    return {
        f"{name}/{name}_node.py": node,
        f"{name}/__init__.py": "",
        f"resource/{name}": "",
        "package.xml": PACKAGE_XML.format(
            name=name, kind=_kind(adapter), build_type="ament_python",
            deps=("  <exec_depend>rclpy</exec_depend>\n"
                  "  <exec_depend>barc_tool_sdk</exec_depend>\n" + extra)),
        "setup.py": SETUP_PY.format(name=name),
        "setup.cfg": f"[develop]\nscript_dir=$base/lib/{name}\n"
                     f"[install]\ninstall_scripts=$base/lib/{name}\n",
    }


SETUP_PY = '''from setuptools import find_packages, setup

package_name = "{name}"

setup(
    name=package_name,
    version="0.0.1",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml", "README.md"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    description="{name}: a BARC external tool",
    license="TODO",
    entry_points={{
        "console_scripts": [
            "{name}_node = {name}.{name}_node:main",
        ],
    }},
)
'''


# ----------------------------------------------------------------------
# C++
# ----------------------------------------------------------------------
def cpp_results(action):
    """The action's results as a C++ Result::ok(...) expression with placeholder values."""
    if not action.results:
        return "Result::ok()"
    items = ", ".join(
        f'{{"{k}", 0.0, "{u}"}}' if u else f'{{"{k}", 0.0}}' for k, u in action.results.items())
    return "Result::ok({" + items + "})"


def cpp_method(action, method, adapter):
    """The text of one action method of the C++ node (from scratch or adapter)."""
    doc = action.description or action.name
    lines = [
        f"  // {doc}. {_sentence(action.arg_text())}.",
        f"  Result {method}(Goal & goal)",
        "  {",
    ]
    if adapter:
        lines += [
            f"    // TODO: translate '{action.name}' into the driver's request, and its",
            "    // answer into the sheet's results.",
            "    Result asked = call_driver(goal);",
            "    if (!asked.success) {",
            "      return asked;",
            "    }",
            f"    return {cpp_results(action)};"
            + ("   // TODO: from the driver's answer" if action.results else ""),
        ]
    else:
        lines += [
            "    // TODO: do it. goal.value is the value (goal.has_value: whether it was given).",
            "    // Long work: look at goal.stopped() in every loop (or use goal.wait()",
            "    // instead of sleeping) and return Result::fail(...) when it is stopped.",
            "    (void)goal;",
            f"    return Result::fail(\"'{action.name}' is not written yet\");",
        ]
        if action.results:
            lines.append(f"    // The sheet's results: return {cpp_results(action)};")
    lines.append("  }")
    return "\n".join(lines)


CPP_NODE = '''// {name}: a BARC external tool{kind_note}.
//
// Written by new_tool on {date}, from {source}. The lines marked BARC are the
// link with BARC, the same in every tool; the rest is yours. The guide:
// barc_tool_sdk/NEW_TOOL_NODE.md.

#include <string>
{includes}
#include <barc_tool_sdk/barc_tool.hpp>                   // BARC: the link

// Your includes: whatever the tool needs.

class {cls} : public barc_tool_sdk::BarcTool
{{
public:
  using Goal = barc_tool_sdk::Goal;
  using Result = barc_tool_sdk::Result;

  {cls}()
  : BarcTool("{name}")                                  // BARC: the sheet's driver.node
  {{
{registers}
{init}
  }}

  void on_estop() override                              // BARC: mandatory
  {{
{estop}
    set_status("stopped by the E-stop");
  }}

private:
{methods}
{helpers}}};

int main(int argc, char ** argv)
{{
  return barc_tool_sdk::run<{cls}>(argc, argv);         // BARC: spins it properly
}}
'''

CPP_INIT_SCRATCH = '''    // TODO: connect to the hardware. In the simulator BARC sets simulated():
    // fake the hardware then, or say that you cannot.
    // When it cannot work, say why instead of pretending to be ready:
    //     set_fault("no answer on /dev/ttyUSB0"); return;
    set_status("idle");
    set_ready(true);                                    // BARC: actions may come now'''

CPP_INIT_ADAPTER = '''    // Where the driver is: the sheet's `params` set it for each installation.
    driver_service_ = declare_parameter<std::string>("driver_service", "/my_driver/trigger");
    // TODO: the driver's real interface. A std_srvs/Trigger service stands in
    // here: replace it with the driver's action, topic or service (the gripper
    // adapter in barc_tool_examples drives an action). In a reentrant group,
    // so that its answers come in while an action waits in the SDK's thread.
    driver_group_ = create_callback_group(rclcpp::CallbackGroupType::Reentrant);
    driver_ = create_client<Trigger>(
      driver_service_, rclcpp::ServicesQoS(), driver_group_);
    watch_ = create_wall_timer(
      std::chrono::milliseconds(500), [this]() {{watch_driver();}}, driver_group_);
    watch_driver();'''

CPP_HELPERS_ADAPTER = '''
  // --- the driver ---------------------------------------------------------
  using Trigger = std_srvs::srv::Trigger;

  Result call_driver(Goal & goal)
  {
    auto sent = driver_->async_send_request(std::make_shared<Trigger::Request>());
    while (sent.future.wait_for(std::chrono::milliseconds(20)) != std::future_status::ready) {
      if (goal.stopped()) {                               // BARC: stop, E-stop, timeout, cancel
        return Result::fail("stopped before the driver answered");
      }
    }
    const auto answer = sent.future.get();
    if (!answer->success) {
      return Result::fail("the driver said no: " + answer->message);
    }
    return Result::ok();
  }

  void watch_driver()
  {
    const bool up = driver_->service_is_ready();
    if (!known_ || up != up_) {
      known_ = true;
      up_ = up;
      set_status(up ? "idle" : "waiting for the driver (" + driver_service_ + ")");
      set_ready(up);                                      // BARC: actions only with the driver
    }
  }

  std::string driver_service_;
  bool known_{false};
  bool up_{false};
  rclcpp::CallbackGroup::SharedPtr driver_group_;
  rclcpp::Client<Trigger>::SharedPtr driver_;
  rclcpp::TimerBase::SharedPtr watch_;
'''


def cpp_files(name, actions, adapter, source):
    """The C++ package's files: {path inside the package: text}."""
    taken = CPP_KEYWORDS | CPP_TAKEN
    named = [(a, a.method(taken)) for a in actions]
    registers = "\n".join(
        f'    register_action("{a.name}", [this](Goal & g) {{return {m}(g);}});   // BARC'
        for a, m in named)
    methods = "\n\n".join(cpp_method(a, m, adapter) for a, m in named)
    node = CPP_NODE.format(
        name=name, cls=camel(name), date=datetime.date.today().isoformat(), source=source,
        kind_note=", an adapter to a ROS 2 driver" if adapter else ", written from scratch",
        includes=("#include <chrono>\n#include <future>\n#include <memory>\n\n"
                  "#include <std_srvs/srv/trigger.hpp>\n") if adapter else "",
        registers=registers,
        init=(CPP_INIT_ADAPTER.replace("{{", "{").replace("}}", "}") if adapter
              else CPP_INIT_SCRATCH),
        estop=("    // TODO: tell the driver to stop: cancel its goal, call its stop service."
               if adapter else
               "    // TODO: make the tool safe, NOW: cut its motors, release pressure..."),
        methods=methods,
        helpers=CPP_HELPERS_ADAPTER if adapter else "")
    find = "find_package(std_srvs REQUIRED)\n" if adapter else ""
    link = "\n  ${std_srvs_TARGETS}" if adapter else ""
    return {
        f"src/{name}_node.cpp": node,
        "package.xml": PACKAGE_XML.format(
            name=name, kind=_kind(adapter), build_type="ament_cmake",
            deps=("  <buildtool_depend>ament_cmake</buildtool_depend>\n"
                  "  <depend>barc_tool_sdk</depend>\n"
                  + ("  <depend>std_srvs</depend>\n" if adapter else ""))),
        "CMakeLists.txt": CMAKE.format(name=name, find=find, link=link),
    }


CMAKE = '''cmake_minimum_required(VERSION 3.16)
project({name})

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(barc_tool_sdk REQUIRED)
{find}
add_executable({name}_node src/{name}_node.cpp)
target_link_libraries({name}_node
  barc_tool_sdk::barc_tool_sdk{link})
install(TARGETS {name}_node DESTINATION lib/${{PROJECT_NAME}})

ament_package()
'''


# ----------------------------------------------------------------------
# Shared
# ----------------------------------------------------------------------
def _kind(adapter):
    """The kind of tool in words, for package.xml and the README."""
    return "an adapter to a ROS 2 driver" if adapter else "written from scratch"


PACKAGE_XML = '''<?xml version="1.0"?>
<?xml-model href="http://download.ros.org/schema/package_format3.xsd" schematypens="http://www.w3.org/2001/XMLSchema"?>
<package format="3">
  <name>{name}</name>
  <version>0.0.1</version>
  <description>{name}: a BARC external tool, {kind}.</description>
  <maintainer email="todo@example.com">TODO</maintainer>
  <license>TODO</license>

{deps}
  <export>
    <build_type>{build_type}</build_type>
  </export>
</package>
'''


def readme(name, lang, adapter, actions, sheet_note):
    """The package's README.md: its actions, how to build and run it, and `sheet_note`."""
    run_line = f"ros2 run {name} {name}_node --ros-args -p simulated:=true"
    lines = [
        f"# {name}",
        "",
        f"A BARC external tool, {_kind(adapter)}, in {'Python' if lang == 'python' else 'C++'}.",
        "Written by `new_tool`; the guide is `barc_tool_sdk/NEW_TOOL_NODE.md`.",
        "",
        "| Action | Its value | Results |",
        "|---|---|---|",
    ]
    for a in actions:
        res = ", ".join(f"{k} ({u})" if u else k for k, u in a.results.items()) or "-"
        lines.append(f"| `{a.name}` | {a.arg_text()} | {res} |")
    lines += [
        "",
        "```bash",
        f"colcon build --packages-select {name}",
        run_line,
        f"ros2 topic echo /{name}/state",
        "```",
        "",
        sheet_note,
        "",
    ]
    return "\n".join(lines)


def sheet_yaml(name, actions, adapter):
    """The text of the draft sheet written into the tool library."""
    out = [
        f"# {name}: an external tool. A draft written by new_tool on "
        f"{datetime.date.today().isoformat()}:",
        "# fill in the TODOs. See config/tools/README.md, \"External tools\".",
        "info:",
        f"  description: {name}                # TODO: what it is, for the operator",
        "  supply_v: 5.0                     # TODO: one of the arm's supplies",
        "",
        "mount:",
        "  tcp_mm: [0.0, 0.0, 0.0]           # TODO: its working point, from the flange",
        "  rpy_deg: [0.0, 0.0, 0.0]",
        "  mass_kg: 0.0                      # TODO: weigh it",
        "  com_mm: [0.0, 0.0, 0.0]",
        "",
        "driver:",
        "  type: external",
        f"  node: /{name}",
        "  start:                            # what it needs running, in order",
    ]
    if adapter:
        out += [
            "    - name: driver                  # TODO: the driver that already exists",
            "      launch: {package: TODO_driver_package, file: TODO_driver.launch.py}",
            "      ready: {service: /my_driver/trigger}",
        ]
    out += [
        f"    - name: {name}",
        f"      run: {{package: {name}, executable: {name}_node}}",
    ]
    if adapter:
        out.append("      params: {driver_service: /my_driver/trigger}")
    out += [
        "  ready_timeout: 15",
        "",
        "actions:",
    ]
    for a in actions:
        out.append(f"  {a.name}:")
        if a.arg:
            out.append(f"    arg: {_flow(a.arg)}")
        out.append(f"    timeout: {a.timeout if a.timeout is not None else 10}"
                   "                       # [s] TODO: how long it may take")
        if a.results:
            out.append(f"    results: {_flow(a.results)}")
        out.append(f"    description: {a.description or 'TODO'}")
    return "\n".join(out) + "\n"


def _flow(d):
    return yaml.safe_dump(d, default_flow_style=True, allow_unicode=True,
                          sort_keys=False).strip()


def library_dir():
    """BARC's tool library folder (the data folder's `tools`)."""
    try:
        from barc_utils.paths import data_path
        return data_path("tools")
    except ImportError:
        env = os.environ.get("BARC_DATA_DIR")
        root = env or os.path.join(os.environ.get("XDG_DATA_HOME")
                                   or os.path.expanduser("~/.local/share"), "barc")
        return os.path.join(root, "tools")


# ----------------------------------------------------------------------
# The command
# ----------------------------------------------------------------------
def generate(name, lang="python", adapter=False, actions=None, sheet=None,
             dest=".", write_sheet=True):
    """Write the package; returns (the package's folder, notes for the operator)."""
    if not NAME_RE.match(name):
        raise ValueError(f"'{name}' is not a ROS 2 package name: lower case, digits and _,"
                         " starting with a letter")
    if lang not in ("python", "cpp"):
        raise ValueError("--lang is python or cpp")
    package = os.path.abspath(os.path.join(dest, name))
    if os.path.exists(package):
        raise ValueError(f"{package} already exists: nothing was written")

    notes = []
    library_sheet = os.path.join(library_dir(), f"{name}.yaml")
    if sheet is None and os.path.isfile(library_sheet):
        sheet = library_sheet
    if sheet is not None:
        found, skipped = actions_from_sheet(sheet)
        source = f"the sheet {sheet}"
        if actions:
            notes.append("--actions ignored: the actions come from the sheet")
        if skipped:
            notes.append("toggles left out (they name the others): " + ", ".join(skipped))
        actions = found
    else:
        names = actions or ["run"]
        actions = [Action(a) for a in names]
        source = "--actions" if names != ["run"] else "no sheet and no --actions (one action, run)"
    if not actions:
        raise ValueError("the sheet declares no actions")

    files = (python_files if lang == "python" else cpp_files)(name, actions, adapter, source)

    if sheet is not None:
        sheet_note = f"Its sheet: `{sheet}`."
    elif write_sheet:
        if os.path.exists(library_sheet):
            sheet_note = f"Its sheet: `{library_sheet}`."
        else:
            os.makedirs(os.path.dirname(library_sheet), exist_ok=True)
            with open(library_sheet, "w", encoding="utf-8") as fh:
                fh.write(sheet_yaml(name, actions, adapter))
            notes.append(f"draft sheet written: {library_sheet} (fill in its TODOs)")
            sheet_note = (f"Its sheet: `{library_sheet}`, a draft written with the package: "
                          "fill in its TODOs.")
    else:
        sheet_note = "No sheet written (--no-sheet): BARC needs one to fit the tool."
    files["README.md"] = readme(name, lang, adapter, actions, sheet_note)

    for rel, text in files.items():
        path = os.path.join(package, rel)
        os.makedirs(os.path.dirname(path), exist_ok=True)
        with open(path, "w", encoding="utf-8", newline="\n") as fh:
            fh.write(text)
        if rel.endswith("_node.py"):
            os.chmod(path, 0o755)
    return package, notes


def main(argv=None):
    """The command line of `ros2 run barc_tool_sdk new_tool`. Returns the exit code."""
    parser = argparse.ArgumentParser(
        prog="new_tool",
        description="Write the package of a BARC external tool's node from a template.")
    parser.add_argument("name", help="the package and node name (snake_case)")
    parser.add_argument("--lang", choices=("python", "cpp"), default="python")
    parser.add_argument("--adapter", action="store_true",
                        help="an adapter to a ROS 2 driver that already exists")
    parser.add_argument("--actions", default="",
                        help="comma-separated actions, when there is no sheet")
    parser.add_argument("--sheet", help="the tool's sheet (default: NAME.yaml in the library)")
    parser.add_argument("--dest", default=".", help="where to write the package (default: here)")
    parser.add_argument("--no-sheet", action="store_true",
                        help="do not write a draft sheet in the library")
    args = parser.parse_args(argv)
    actions = [a.strip() for a in args.actions.split(",") if a.strip()]
    try:
        package, notes = generate(args.name, args.lang, args.adapter, actions or None,
                                  args.sheet, args.dest, not args.no_sheet)
    except (ValueError, OSError, yaml.YAMLError) as e:
        print(f"new_tool: {e}", file=sys.stderr)
        return 1
    print(f"written: {package}")
    for note in notes:
        print(f"  {note}")
    print("next:")
    print(f"  colcon build --packages-select {args.name}")
    print(f"  ros2 run {args.name} {args.name}_node --ros-args -p simulated:=true")
    print("  fill in the TODOs; the guide is barc_tool_sdk/NEW_TOOL_NODE.md")
    return 0


if __name__ == "__main__":
    sys.exit(main())
