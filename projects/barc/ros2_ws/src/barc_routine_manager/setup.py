# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

from setuptools import find_packages, setup

package_name = "barc_routine_manager"

setup(
    name=package_name,
    version="0.6.3",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml", "README.md"]),
        ("share/" + package_name + "/launch", ["launch/routine_manager.launch.py"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    # Without this colcon does not use pytest: it falls back to the setup.py
    # test runner, which never looks in test/ and answers "Ran 0 tests",
    # which reads as a pass.
    extras_require={"test": ["pytest"]},
    maintainer="Ignacio Martinez",
    maintainer_email="nachomartinez.f@gmail.com",
    description="The routine library.",
    license="PolyForm-Noncommercial-1.0.0",
    entry_points={
        "console_scripts": [
            "routine_manager = barc_routine_manager.routine_manager_node:main",
        ],
    },
)
