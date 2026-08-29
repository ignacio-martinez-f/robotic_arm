from setuptools import find_packages, setup

package_name = "sim_gui"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml", "README.md"]),
        ("share/" + package_name + "/launch", ["launch/sim_gui.launch.py"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Ignacio Martinez",
    maintainer_email="nachomartinez.f@gmail.com",
    description="The operator interface.",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "sim_gui = sim_gui.sim_gui_node:main",
        ],
    },
)
