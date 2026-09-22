from setuptools import find_packages, setup

package_name = "mode_manager"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml", "README.md"]),
        ("share/" + package_name + "/launch", ["launch/mode_manager.launch.py"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Ignacio Martinez",
    maintainer_email="nachomartinez.f@gmail.com",
    description="Operating mode and authority for the arm.",
    license="Apache-2.0",
    # Sin esto colcon no usa pytest: cae al runner de setup.py test, que no mira
    # test/ y responde "Ran 0 tests" en verde-ish. Es como test_estop_qos.py se
    # quedo sin ejecutar la primera vez sin que nada lo dijera.
    extras_require={"test": ["pytest"]},
    entry_points={
        "console_scripts": [
            "mode_manager = mode_manager.mode_manager_node:main",
        ],
    },
)
