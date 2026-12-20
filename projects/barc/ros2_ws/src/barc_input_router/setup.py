# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

from setuptools import find_packages, setup

package_name = "barc_input_router"

setup(
    name=package_name,
    version="0.6.3",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml", "README.md"]),
        ("share/" + package_name + "/launch", ["launch/input_router.launch.py"]),
        # The command catalogue every console's help reads (barc_gui through
        # ament_index; barc_cmd.sh from the source tree).
        ("share/" + package_name + "/config", ["config/commands.yaml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    # Without this colcon does not use pytest: it falls back to the setup.py
    # test runner, which never looks in test/ and answers "Ran 0 tests",
    # which reads as a pass.
    extras_require={"test": ["pytest"]},
    maintainer="Ignacio Martinez",
    maintainer_email="nachomartinez.f@gmail.com",
    description="Where human input becomes a system request.",
    license="PolyForm-Noncommercial-1.0.0",
    entry_points={
        "console_scripts": [
            "input_router = barc_input_router.input_router_node:main",
        ],
    },
)
