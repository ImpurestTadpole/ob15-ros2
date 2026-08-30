from setuptools import find_packages, setup
import os
from glob import glob

package_name = "robot_lerobot_bridge"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (f"share/{package_name}", ["package.xml"]),
        (f"share/{package_name}/launch", glob("launch/*.py")),
        (f"share/{package_name}/config", glob("config/*.yaml")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="ob15",
    maintainer_email="robot@ob15.local",
    description="ZMQ shim bridge between ROS2 skill executor and LeRobot ob15_host",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "bridge_node = robot_lerobot_bridge.bridge_node:main",
        ],
    },
)
