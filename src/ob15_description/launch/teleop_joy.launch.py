"""teleop_joy.launch.py -- Xbox controller manual override for OB15.

A WIRED Xbox controller needs no pairing: Linux's `xpad` kernel driver picks
it up on USB plug-in and exposes it as a joystick device automatically.

Controls (see config/xbox_teleop.yaml for the actual indices):
  Left  stick   -> drive (forward/back + strafe)
  Right stick X -> rotate
  A             -> activate (sticks start driving) -- starts INACTIVE on launch
  B             -> deactivate (stop all input immediately)
  LB / RB       -> speed scale down / up, one step per press
  X             -> resume mapping (slam_toolbox incorporates new scans again)
  Y             -> pause mapping (stop incorporating new scans, keep driving)

Uses a custom node (xbox_teleop_node.py) instead of teleop_twist_joy: that
stock node can't do a continuously adjustable speed scale (only one fixed
"turbo" alternate) or arbitrary button-triggered actions (the mapping
toggle), both needed here.

IMPORTANT topic wiring: xbox_teleop_node publishes to /cmd_vel/teleop_joy, NOT
/cmd_vel directly. twist_mux (started by nav_bringup.launch.py, config/twist_mux.yaml)
gives it priority 100, above Nav2 (10), docking (60) and the Foxglove drive (90): moving
a stick overrides whatever else is driving, and releasing it (0.3 s) hands control back.
The mux output goes to /cmd_vel_raw; robot_safety's cmd_vel_limiter (use_safety:=true,
the default) is the sole authoritative publisher on /cmd_vel and applies the E-stop gate +
velocity clamp before anything reaches kiwi_drive_node. The Nav2 goal is NOT cancelled by
the override: it resumes when the stick is released (task pre-emption is a later phase).

Usage:
  ros2 launch ob15_description teleop_joy.launch.py
  ros2 launch ob15_description teleop_joy.launch.py joy_device_id:=1

Before trusting it on the real robot:
  ros2 run joy joy_enumerate_devices        # confirm the kernel sees it
  ros2 topic echo /joy                      # confirm axis/button indices
                                             # match config/xbox_teleop.yaml
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    teleop_config = os.path.join(
        get_package_share_directory("ob15_description"), "config", "xbox_teleop.yaml"
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "joy_device_id",
                default_value="0",
                description="Index into /dev/input/js<N> (ls /dev/input/js* to see what's "
                "connected). joy_node's `device_name` param is a substring match against "
                "the SDL-reported joystick name (e.g. 'Xbox'), NOT a device path -- use "
                "this integer index instead unless multiple controllers are ever plugged "
                "in simultaneously, in which case device_name becomes worth setting.",
            ),
            DeclareLaunchArgument(
                "teleop_config",
                default_value=teleop_config,
                description="Path to xbox_teleop.yaml",
            ),
            Node(
                package="joy",
                executable="joy_node",
                name="joy_node",
                output="screen",
                parameters=[
                    {
                        "device_id": ParameterValue(
                            LaunchConfiguration("joy_device_id"), value_type=int
                        ),
                        "deadzone": 0.05,
                        "autorepeat_rate": 20.0,
                    }
                ],
            ),
            Node(
                package="ob15_description",
                executable="xbox_teleop_node.py",
                name="xbox_teleop_node",
                output="screen",
                parameters=[LaunchConfiguration("teleop_config")],
            ),
        ]
    )
