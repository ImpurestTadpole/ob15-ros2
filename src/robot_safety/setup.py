from setuptools import setup
from glob import glob
import os

package_name = 'robot_safety'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='TODO',
    maintainer_email='TODO@email.com',
    description='Velocity limiter, watchdog, and E-stop handler',
    license='BSD',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'cmd_vel_limiter = robot_safety.cmd_vel_limiter:main',
            'safety_monitor = robot_safety.safety_monitor:main',
            'cmd_vel_source = robot_safety.cmd_vel_source:main',
            'cmd_vel_gate = robot_safety.cmd_vel_gate:main',
            'footprint_pub = robot_safety.footprint_pub:main',
            'scan_self_filter = robot_safety.scan_self_filter:main',
        ],
    },
)
