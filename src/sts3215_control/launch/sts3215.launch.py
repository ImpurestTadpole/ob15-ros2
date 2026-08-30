from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch.launch_context import LaunchContext
from ament_index_python.packages import get_package_share_directory
import os


def _node_with_params(context: LaunchContext, *args, **kwargs):
    """If params_file does not exist, fall back to package motors.yaml and warn."""
    default_params = os.path.join(
        get_package_share_directory("sts3215_control"),
        "config", "motors.yaml",
    )
    requested = LaunchConfiguration("params_file").perform(context)
    if not os.path.isfile(requested):
        print(
            f"\n[sts3215_control] ERROR: params_file is not a file:\n"
            f"  {requested}\n"
            f"  Using default instead:\n  {default_params}\n"
            f"  Create that YAML or fix the path before relying on motor IDs.\n"
        )
        params_path = default_params
    else:
        params_path = requested

    return [
        Node(
            package="sts3215_control",
            executable="sts3215_node",
            name=LaunchConfiguration("node_name"),
            output="screen",
            parameters=[params_path],
        ),
    ]


def generate_launch_description():
    default_params = os.path.join(
        get_package_share_directory("sts3215_control"),
        "config", "motors.yaml",
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            "params_file",
            default_value=default_params,
            description="Full path to a motors.yaml config file. "
                        "Robot description packages pass their own file here.",
        ),
        DeclareLaunchArgument(
            "node_name",
            default_value="sts3215_node",
            description="ROS node name (change to namespace multiple buses)",
        ),
        OpaqueFunction(function=_node_with_params),
    ])
