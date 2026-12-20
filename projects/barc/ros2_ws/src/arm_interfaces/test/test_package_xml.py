# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""package.xml parses the way colcon parses it, and stays self-contained.

A malformed manifest shows up as colcon skipping or misordering the package,
far from the file that caused it. And this package has one rule of its own:
it depends on no other message package, because the arm's firmware compiles
it inside its micro-ROS build and would have to compile every dependency as
well. A <depend> added for convenience would break the firmware build, not
this one, so it is checked here.
"""

from pathlib import Path

from catkin_pkg.package import parse_package


PACKAGE = Path(__file__).resolve().parent.parent

# The only packages it may depend on: the code generators and their runtime.
ALLOWED = {
    "ament_cmake",
    "rosidl_default_generators",
    "rosidl_default_runtime",
}


def _package():
    package = parse_package(str(PACKAGE / "package.xml"))
    package.validate()
    return package


def test_manifest_is_valid():
    package = _package()
    assert package.name == PACKAGE.name
    assert package.package_format == 3


def test_is_an_interface_package():
    groups = [group.name for group in _package().member_of_groups]
    assert "rosidl_interface_packages" in groups, (
        "without rosidl_interface_packages the generators are not run "
        "for it in a clean workspace")


def test_depends_on_no_other_messages():
    package = _package()
    declared = {
        dep.name for dep in (
            package.buildtool_depends + package.build_depends
            + package.build_export_depends + package.exec_depends)
    }
    extra = sorted(declared - ALLOWED)
    assert not extra, (
        f"{PACKAGE.name} depends on {extra}. The firmware's micro-ROS build "
        "compiles this package and would have to compile those too.")
