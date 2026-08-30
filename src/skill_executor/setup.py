from setuptools import find_packages, setup

package_name = "skill_executor"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (f"share/{package_name}", ["package.xml"]),
    ],
    install_requires=["setuptools", "pyyaml"],
    zip_safe=True,
    maintainer="ob15",
    maintainer_email="robot@ob15.local",
    description="Skill executor: nav → lift → policy sequence for ob15",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "skill_executor = skill_executor.skill_executor_node:main",
        ],
    },
)
