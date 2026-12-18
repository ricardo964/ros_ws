from glob import glob

from setuptools import find_packages, setup

package_name = "navigation"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="ricardo",
    maintainer_email="ricardo@todo.todo",
    description="Low-level navigation: Mahony attitude, heading PID, WAIT/RUNNING state machine, "
                "ultrasonic safety stop and motor output",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "navigation_node = navigation.navigation_node:main",
        ],
    },
)
