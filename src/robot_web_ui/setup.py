import os
from glob import glob
from setuptools import setup

package_name = "robot_web_ui"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
        ("share/" + package_name + "/static", glob(package_name + "/static/*")),
        # mode_*.sh for this robot (OB15 nav_bringup / moveit_live / lerobot bridge); run directly, keep +x
        ("share/" + package_name + "/scripts", glob("scripts/*.sh")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="ob15",
    maintainer_email="robot@ob15.local",
    description="LAN web control panel for the OB15 mode scripts.",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "web_ui = robot_web_ui.server:main",
        ],
    },
)
