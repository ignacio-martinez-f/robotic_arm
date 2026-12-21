# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

from setuptools import find_packages, setup

package_name = "probe_tower"

setup(
    name=package_name,
    version="0.5.1",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/config", ["config/probe.yaml"]),
        ("share/" + package_name + "/launch", ["launch/probe.launch.py"]),
        ("share/" + package_name + "/meshes", ["meshes/probe_tip.stl"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    # colcon runs pytest only when the package declares it here (the same as
    # barc_gamepad_driver).
    extras_require={"test": ["pytest"]},
    maintainer="Ignacio Martinez",
    maintainer_email="nachomartinez.f@gmail.com",
    description="The probe tower's switches as topics (serial board or simulated).",
    license="PolyForm-Noncommercial-1.0.0",
    entry_points={
        "console_scripts": [
            "probe_node = probe_tower.probe_node:main",
            "fake_probe = probe_tower.fake_device:main",
            "make_tip_tool = probe_tower.tip_tool:main",
            "probe_touch_report = probe_tower.touch_log:report_main",
        ],
    },
)
