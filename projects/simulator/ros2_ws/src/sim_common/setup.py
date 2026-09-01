from setuptools import find_packages, setup

package_name = "sim_common"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml", "README.md"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    # Sin esto colcon no usa pytest: cae al runner de setup.py test, que no mira
    # test/ y responde "Ran 0 tests" en verde-ish.
    extras_require={"test": ["pytest"]},
    maintainer="Ignacio Martinez",
    maintainer_email="nachomartinez.f@gmail.com",
    description="Shared pieces every node in this system uses the same way.",
    license="Apache-2.0",
)
