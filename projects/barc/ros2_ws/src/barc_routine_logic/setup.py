from setuptools import find_packages, setup

package_name = "barc_routine_logic"

setup(
    name=package_name,
    version="0.6.3",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml", "README.md"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    # Without this colcon does not use pytest (see barc_utils/setup.py).
    extras_require={"test": ["pytest"]},
    maintainer="Ignacio Martinez",
    maintainer_email="nachomartinez.f@gmail.com",
    description="Routine logic: expressions, signal fields and the compiler.",
    license="Apache-2.0",
)
