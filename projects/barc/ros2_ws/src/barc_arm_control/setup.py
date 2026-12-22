# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

from setuptools import find_packages, setup

package_name = "barc_arm_control"

setup(
    name=package_name,
    version="1.0.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml", "README.md"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    # Without this colcon does not use pytest: it falls back to the setup.py
    # test runner, which never looks in test/ and answers "Ran 0 tests",
    # which reads as a pass.
    extras_require={"test": ["pytest"]},
    maintainer="Ignacio Martinez",
    maintainer_email="nachomartinez.f@gmail.com",
    description="The real arm's trajectory server, towards the firmware's playback ring.",
    license="PolyForm-Noncommercial-1.0.0",
    entry_points={
        "console_scripts": [
            "arm_control = barc_arm_control.arm_control_node:main",
        ],
    },
)
