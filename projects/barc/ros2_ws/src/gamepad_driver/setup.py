from setuptools import find_packages, setup

package_name = "gamepad_driver"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml", "README.md"]),
        ("share/" + package_name + "/launch", ["launch/gamepad_driver.launch.py"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    # Sin esto colcon no usa pytest: cae al runner de setup.py test, que no mira
    # test/ y responde "Ran 0 tests" en verde-ish.
    extras_require={"test": ["pytest"]},
    maintainer="Ignacio Martinez",
    maintainer_email="nachomartinez.f@gmail.com",
    description="The gamepad as a peripheral, asking through input_router.",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "gamepad_driver = gamepad_driver.gamepad_driver_node:main",
        ],
    },
)
