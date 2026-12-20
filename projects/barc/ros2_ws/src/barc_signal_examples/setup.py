# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

from glob import glob

from setuptools import find_packages, setup

package_name = "barc_signal_examples"

setup(
    name=package_name,
    version="0.6.3",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml", "README.md"]),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
        ("share/" + package_name + "/routines", glob("routines/*.yaml")),
        ("share/" + package_name + "/sketch/serial_bridge", glob("sketch/serial_bridge/*.ino")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    # Without this colcon does not use pytest (see barc_utils/setup.py).
    extras_require={"test": ["pytest"]},
    maintainer="Ignacio Martinez",
    maintainer_email="nachomartinez.f@gmail.com",
    description="Signals for routines: a serial bridge for a board's pins, and examples.",
    license="PolyForm-Noncommercial-1.0.0",
    entry_points={
        "console_scripts": [
            "serial_bridge = barc_signal_examples.serial_bridge:main",
        ],
    },
)
