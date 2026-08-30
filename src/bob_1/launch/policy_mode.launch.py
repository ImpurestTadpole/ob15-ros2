"""
policy_mode.launch.py — Tear down navigation stack and release bus1 for ob15 host.

The ob15 robot shares Feetech bus1 (ttyACM1) between:
  - sts3215_node  (ROS2, Python 3.10) — wheel driver used by Nav2/kiwi_drive
  - ob15 host     (conda lerobot env, Python 3.12) — arm + wheel control during policy

They CANNOT run simultaneously on the same serial bus.

This launch file cleanly shuts down the navigation nodes (sts3215_node, kiwi_drive_node,
Nav2) so bus1 is free, then prints a reminder to start the ob15 host.

Typical workflow:

  # Terminal 1: Nav2 navigation (normal operation)
  ros2 launch bob_1 bringup.launch.py

  # When you want to run a policy or collect data —
  # Terminal 2: release bus1
  ros2 launch bob_1 policy_mode.launch.py

  # Terminal 3 (conda env): start ob15 host
  conda activate lerobot
  python -m lerobot.robots.ob15.ob15_host

  # Terminal 4 (GPU machine or same Jetson): collect data / run policy
  lerobot-teleoperate --robot.type=ob15_client --robot.remote_ip=<jetson_ip>

  # When done with policy — restart navigation:
  conda activate lerobot  (Ctrl-C ob15 host)
  ros2 launch bob_1 bringup.launch.py

Note: this launch file emits a LogInfo reminder rather than programmatically
killing nodes (which would require lifecycle management). The cleanest method
is to Ctrl-C the bringup terminal and then launch this, or simply kill the
sts3215_node and kiwi_drive_node processes directly.
"""

from launch import LaunchDescription
from launch.actions import LogInfo, EmitEvent
from launch.events import Shutdown


def generate_launch_description():
    return LaunchDescription([
        LogInfo(msg=(
            "\n"
            "═══════════════════════════════════════════════════════════════\n"
            "  POLICY MODE: switching bus1 (ttyACM1) from ROS2 → ob15 host\n"
            "═══════════════════════════════════════════════════════════════\n"
            "\n"
            "  1. Ctrl-C the bringup terminal (stops sts3215_node + Nav2)\n"
            "     OR kill just the wheel driver:\n"
            "       ros2 lifecycle set /sts3215_node shutdown\n"
            "\n"
            "  2. Start ob15 host in the lerobot conda env:\n"
            "       conda activate lerobot\n"
            "       python -m lerobot.robots.ob15.ob15_host\n"
            "\n"
            "  3. Connect from GPU machine (or this Jetson):\n"
            "       lerobot-teleoperate \\\n"
            "         --robot.type=ob15_client \\\n"
            "         --robot.remote_ip=<jetson_ip>\n"
            "\n"
            "  To return to navigation:\n"
            "       Ctrl-C ob15 host, then:\n"
            "       ros2 launch bob_1 bringup.launch.py\n"
            "\n"
            "  robot_safety cmd_vel_limiter is INACTIVE during policy mode.\n"
            "  The ob15 host has its own watchdog (500 ms) and velocity limits.\n"
            "═══════════════════════════════════════════════════════════════\n"
        )),
    ])
