from glob import glob

from setuptools import setup

package_name = "ob15_mission"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml", "README.md"]),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
        ("share/" + package_name + "/config/missions", glob("config/missions/*.json")),
    ],
    install_requires=["setuptools", "pyyaml", "numpy", "scipy"],
    zip_safe=True,
    maintainer="ob15",
    maintainer_email="robot@ob15.local",
    description="OB15 missions: drive to a known pose, run a LeRobot policy, drive to the next.",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "mission_runner = ob15_mission.mission_node:main",
            "save_waypoint = ob15_mission.save_waypoint:main",
            "teach_station = ob15_mission.teach_station:main",
            "explore = ob15_mission.explore_node:main",
            "relocalize = ob15_mission.relocalize_node:main",
            "tag_map = ob15_mission.tag_map:main",
            "rederive_predock = ob15_mission.rederive_predock:main",
            "do_task = ob15_mission.do_task:main",
            "set_predock = ob15_mission.set_predock:main",
        ],
    },
)
