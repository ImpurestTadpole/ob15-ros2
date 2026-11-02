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

IMPORTANT topic wiring: xbox_teleop_node publishes to /cmd_vel_raw, NOT
/cmd_vel directly. robot_safety's cmd_vel_limiter (started by
nav_bringup.launch.py when use_safety:=true, the default) is the sole
authoritative publisher on /cmd_vel, subscribing to /cmd_vel_raw and applying
the E-stop gate + velocity clamp before anything reaches kiwi_drive_node.

No arbitration/priority exists between this and an active Nav2 goal -- unlike
a twist_mux setup, both would publish to /cmd_vel_raw simultaneously with no
override if you drive the joystick while Nav2 is mid-goal. Cancel any active
goal first (see go_home_node's ~/cancel service) before taking manual control.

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
