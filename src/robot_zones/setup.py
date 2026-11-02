from setuptools import find_packages, setup
from glob import glob

package_name = "robot_zones"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (f"share/{package_name}", ["package.xml"]),
        (f"share/{package_name}/config", glob("config/*.yaml")),
        (f"share/{package_name}/maps", glob("maps/*.yaml") + glob("maps/*.pgm")),
    ],
    install_requires=["setuptools", "pyyaml"],
    zip_safe=True,
    maintainer="ob15",
    maintainer_email="robot@ob15.local",
    description="Zone server for ob15 apartment robot",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "zone_server = robot_zones.zone_server:main",
        ],
    },
)
