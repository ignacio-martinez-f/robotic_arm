from setuptools import find_packages, setup

package_name = "barc_probe"

setup(
    name=package_name,
    version="0.5.1",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml", "README.md"]),
        ("share/" + package_name + "/config", ["config/probe.yaml"]),
        ("share/" + package_name + "/launch", ["launch/probe.launch.py"]),
        ("share/" + package_name + "/firmware/barc_probe", ["firmware/barc_probe/barc_probe.ino"]),
        ("share/" + package_name + "/meshes", ["meshes/probe_tip.stl"]),
        ("share/" + package_name + "/routines", ["routines/probe_tower_z.yaml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    # Without this colcon does not use pytest (see barc_gamepad_driver).
    extras_require={"test": ["pytest"]},
    maintainer="Ignacio Martinez",
    maintainer_email="nachomartinez.f@gmail.com",
    description="The probe tower's switches as topics (serial board or simulated).",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "probe_node = barc_probe.probe_node:main",
            "fake_probe = barc_probe.fake_device:main",
            "make_tip_tool = barc_probe.tip_tool:main",
            "probe_touch_report = barc_probe.touch_log:report_main",
        ],
    },
)
