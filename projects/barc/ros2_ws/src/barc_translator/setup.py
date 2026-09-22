from setuptools import find_packages, setup

package_name = "barc_translator"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml", "README.md"]),
        ("share/" + package_name + "/launch", ["launch/barc_translator.launch.py"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    # Sin esto colcon no usa pytest: cae al runner de setup.py test, que no mira
    # test/ y responde "Ran 0 tests" en verde-ish.
    extras_require={"test": ["pytest"]},
    maintainer="Ignacio Martinez",
    maintainer_email="nachomartinez.f@gmail.com",
    description="Translates the system's own messages for whoever is showing them.",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "barc_translator = barc_translator.translator_node:main",
        ],
    },
)
