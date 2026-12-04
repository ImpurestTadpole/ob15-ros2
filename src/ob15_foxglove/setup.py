from glob import glob
from setuptools import setup

package_name = "ob15_foxglove"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
        ("share/" + package_name + "/layouts", glob("layouts/*.json")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="ob15",
    maintainer_email="robot@example.com",
    description="Foxglove bridge launch, topic/service allowlists and a layout for the OB15.",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={"console_scripts": ["drive_relay = ob15_foxglove.drive_relay:main",
                                         "waypoint_saver = ob15_foxglove.waypoint_saver:main",
                                         "nav_relay = ob15_foxglove.nav_relay:main",
                                         "task_launcher = ob15_foxglove.task_launcher:main",
                                         "ob15_api = ob15_foxglove.ob15_api:main",
                                         "map_saver = ob15_foxglove.map_saver:main"]},
)
