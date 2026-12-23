from glob import glob

from setuptools import find_packages, setup

package_name = "robot_tasks"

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
    maintainer="maintainer",
    maintainer_email="maintainer@example.com",
    description="Warehouse missions: stations, mission runner, fake battery, mission API stub.",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "mission_runner = robot_tasks.mission_runner:main",
            "fake_battery = robot_tasks.fake_battery:main",
            "mission_api = robot_tasks.mission_api:main",
        ],
    },
)
