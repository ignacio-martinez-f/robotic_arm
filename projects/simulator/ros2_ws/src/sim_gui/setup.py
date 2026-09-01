from glob import glob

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
        # El icono, en los tamanos que pide un escritorio. Se instalan todos y
        # Qt elige: darle uno solo y dejar que lo escale da bordes sucios justo
        # en los tamanos pequenos, que son los que mas se ven.
        ("share/" + package_name + "/icons", glob("icons/*")),
        ("share/" + package_name + "/config", glob("config/*")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    # Sin esto colcon no usa pytest: cae al runner de setup.py test, que no mira
    # test/ y responde "Ran 0 tests" en verde-ish.
    extras_require={"test": ["pytest"]},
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
