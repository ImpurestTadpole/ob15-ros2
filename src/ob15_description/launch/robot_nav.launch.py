"""
robot_nav.launch.py — OB15 mobile base + sensors for Nav2.

Publishes TF from ob15.xacro (the bug-fixed, PincOpen-integrated description --
NOT the legacy urdf/ob15.urdf, which uses an unrelated joint-naming scheme, has no
gripper, and is kept only as a superseded reference; see urdf/README.md), sts3215
wheel driver on bus1 (IDs 7-9), ob15_kiwi_drive kinematics, LD06, RealSense, and
BNO055 + EKF by default.

ros2_control is NOT started here (arms/head/gantry/grippers ros2_control is in
bringup.launch.py) -- but robot_state_publisher still needs the SAME xacro (with the
SAME use_mock_arm_hardware/use_mock_gripper_hardware args) that bringup.launch.py
uses, so both launch files publish one consistent robot_description when run
together for the full robot. robot_state_publisher ignores the <ros2_control> tags
either way; they don't affect TF.

Wheels: bus1 (/dev/serial/by-id/...5AE6086368, shared with the left arm), motor IDs 7-9 --
see config/ob15_motors.yaml. Normally included by nav_bringup.launch.py, which sets imu_type.

Usage:
  ros2 launch ob15_description robot_nav.launch.py
  ros2 launch ob15_description robot_nav.launch.py lidar_port:=/dev/ttyUSB0
  ros2 launch ob15_description robot_nav.launch.py imu_type:=none use_realsense:=false
  ros2 launch ob15_description robot_nav.launch.py imu_type:=bno055
  ros2 launch ob15_description robot_nav.launch.py imu_type:=icm20948   # fallback IMU, if wired
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _build_robot_nodes(context, *args, **kwargs):
    ob15_share = get_package_share_directory("ob15_description")

    xacro_file = os.path.join(ob15_share, "urdf", "ob15.xacro")
    robot_description = Command(
        [
            "xacro ",
            xacro_file,
            " use_mock_arm_hardware:=",
            LaunchConfiguration("use_mock_arm_hardware"),
            " use_mock_gripper_hardware:=",
            LaunchConfiguration("use_mock_gripper_hardware"),
            " finger_mesh_variant:=",
            LaunchConfiguration("finger_mesh_variant"),
        ]
    ).perform(context)

    default_motors = os.path.join(ob15_share, "config", "ob15_motors.yaml")
    motors_config = LaunchConfiguration("motors_config").perform(context)
    if not os.path.isfile(motors_config):
        print(f"\n[ob15] WARNING: motors_config not found, falling back to {default_motors}\n")
        motors_config = default_motors

    default_kin = os.path.join(ob15_share, "config", "ob15_kinematics.yaml")
    kin_config = LaunchConfiguration("kinematics_config").perform(context)
    if not os.path.isfile(kin_config):
        kin_config = default_kin

    lsd_raw = LaunchConfiguration("laser_scan_dir").perform(context).strip().lower()
    laser_scan_dir_bool = lsd_raw in ("1", "true", "yes")
    lidar_frame_id = LaunchConfiguration("lidar_frame_id").perform(context).strip()

    imu_type = LaunchConfiguration("imu_type").perform(context).strip().lower()
    use_imu = imu_type not in ("none", "false", "0", "no", "")

    pk_raw = LaunchConfiguration("publish_kiwi_tf").perform(context).strip().lower()
    publish_kiwi_tf = pk_raw in ("1", "true", "yes")
    # EKF publishes odom→base_link when IMU fusion is active; wheel-only uses kiwi TF.
    if use_imu:
        publish_kiwi_tf = False
    wheel_odom_only = LaunchConfiguration("wheel_odom_only").perform(context).strip().lower() in (
        "true",
        "1",
        "yes",
    )
    if wheel_odom_only:
        publish_kiwi_tf = True
        use_imu = False

    print(
        f"\n[ob15] robot_nav: motors_config={motors_config}\n"
        f"[ob15] robot_nav: kinematics_config={kin_config}\n",
        flush=True,
    )

    nodes = []
    if not use_imu:
        nodes.append(
            LogInfo(
                msg=(
                    "[ob15] robot_nav: imu_type:=none — wheel odometry only "
                    "(no BNO055/ICM EKF). Set imu_type:=bno055 for fused odom."
                ),
            ),
        )

    publish_default_js = (
        LaunchConfiguration("publish_default_joint_states").perform(context).strip().lower()
        in ("true", "1", "yes")
    )
    publish_real_head_js = (
        LaunchConfiguration("publish_real_head_joint_states").perform(context).strip().lower()
        in ("true", "1", "yes")
    )
    # Real-feedback nodes publish on their own topic and joint_state_publisher merges
    # them (source_list) into the single /joint_states stream. If both published
    # head_pan/head_tilt on /joint_states directly, robot_state_publisher would take
    # whichever arrived last and the head TF would flicker between the real angle
    # and the fallback's 0.0.
    head_js_topic = "/head_feedback/joint_states"
    # Read-only arm positions (readonly_ids in the motors yamls): the wheel node reports
    # the left arm (shares bus1), head_feedback_node the right arm (shares bus2).
    left_arm_js_topic = "/arm_feedback/left/joint_states"
    right_arm_js_topic = "/arm_feedback/right/joint_states"
    if publish_default_js:
        sources = [left_arm_js_topic]
        if publish_real_head_js:
            sources += [head_js_topic, right_arm_js_topic]
        nodes.append(
            Node(
                package="joint_state_publisher",
                executable="joint_state_publisher",
                name="joint_state_publisher",
                output="screen",
                parameters=[{
                    "robot_description": ParameterValue(robot_description, value_type=str),
                    "source_list": sources,
                    "rate": 20,  # match head_feedback_node's feedback_hz
                }],
            )
        )

    if publish_real_head_js:
        head_feedback_config = os.path.join(
            ob15_share, "config", "ob15_head_feedback_motors.yaml"
        )
        nodes.append(
            Node(
                package="sts3215_control",
                executable="sts3215_node",
                name="head_feedback_node",
                output="screen",
                parameters=[head_feedback_config],
                remappings=[
                    ("~/joint_states", head_js_topic if publish_default_js else "/joint_states"),
                    ("~/readonly_joint_states", right_arm_js_topic),
                ],
            )
        )

    nodes.extend(
        [
            Node(
                package="robot_state_publisher",
                executable="robot_state_publisher",
                name="robot_state_publisher",
                output="screen",
                parameters=[
                    {"robot_description": ParameterValue(robot_description, value_type=str)}
                ],
            ),
            Node(
                package="sts3215_control",
                executable="sts3215_node",
                name="sts3215_node",
                output="screen",
                parameters=[motors_config],
                remappings=[
                    ("~/joint_states", "/joint_states"),
                    ("~/readonly_joint_states", left_arm_js_topic),
                ],
            ),
            Node(
                package="ob15_description",
                executable="ob15_kiwi_drive_node.py",
                name="ob15_kiwi_drive_node",
                output="screen",
                parameters=[
                    kin_config,
                    {"publish_tf": publish_kiwi_tf},
                ],
            ),
            Node(
                package="ldlidar_stl_ros2",
                executable="ldlidar_stl_ros2_node",
                name="ldlidar",
                output="screen",
                parameters=[
                    {
                        "product_name": "LDLiDAR_LD06",
                        "topic_name": "scan",
                        "port_name": ParameterValue(
                            LaunchConfiguration("lidar_port"), value_type=str
                        ),
                        "port_baudrate": 230400,
                        "laser_scan_dir": laser_scan_dir_bool,
                        # Front-180-degree field of view: mask the rear half
                        # [90, 270] deg (driver's raw angle, 0deg = the LD06's
                        # forward arrow, symmetric so scan direction doesn't
                        # matter). The chassis blocks roughly the rear 170deg
                        # anyway (centered on 180deg, plus the unreliable gaps
                        # beside the rear bracing), so only the front half is
                        # trusted. Masked beams are NaN: they neither mark nor
                        # clear costmap cells, so obstacles behind the robot are
                        # only known from when it last faced them.
                        "enable_angle_crop_func": LaunchConfiguration("lidar_enable_angle_crop"),
                        "angle_crop_min": ParameterValue(
                            LaunchConfiguration("lidar_angle_crop_min"), value_type=float
                        ),
                        "angle_crop_max": ParameterValue(
                            LaunchConfiguration("lidar_angle_crop_max"), value_type=float
                        ),
                        "frame_id": lidar_frame_id,
                    }
                ],
                condition=IfCondition(LaunchConfiguration("use_lidar")),
            ),
        ]
    )

    if imu_type == "bno055":
        imu_launch = os.path.join(ob15_share, "launch", "imu_bno055.launch.py")
        nodes.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(imu_launch),
                launch_arguments={
                    "bno055_params_file": LaunchConfiguration("bno055_params_file"),
                    "robot_localization_config": LaunchConfiguration(
                        "robot_localization_config"
                    ),
                }.items(),
            ),
        )
    elif imu_type == "icm20948":
        imu_launch = os.path.join(ob15_share, "launch", "imu_icm20948.launch.py")
        nodes.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(imu_launch),
                launch_arguments={
                    "i2c_bus": LaunchConfiguration("imu_i2c_bus"),
                    "i2c_address": LaunchConfiguration("imu_i2c_address"),
                    "frame_id": LaunchConfiguration("imu_frame_id"),
                    "pub_rate": LaunchConfiguration("imu_pub_rate"),
                    "use_mag": LaunchConfiguration("imu_use_mag"),
                }.items(),
            ),
        )
        # imu_icm20948.launch.py already includes EKF with /imu (Madgwick output)
    elif use_imu:
        # Fail loudly: carrying on would leave nothing publishing odom->base_link (kiwi TF
        # is switched off whenever an IMU is expected), and Nav2 would just never localize.
        raise ValueError(
            f"[robot_nav] unknown imu_type '{imu_type}' -- use bno055, icm20948 or none"
        )

    return nodes


def _build_realsense_nodes(context, *args, **kwargs):
    """Same RealSense + depth_scan pipeline as the archived bob_1/robot.launch.py."""
    use_rs = LaunchConfiguration("use_realsense").perform(context).strip().lower()
    if use_rs not in ("true", "1", "yes"):
        return []

    ob15_share = get_package_share_directory("ob15_description")
    serial = LaunchConfiguration("realsense_serial").perform(context).strip()
    # Colour-to-depth alignment only matters for RTAB-Map (aligned_depth_to_color). It's a
    # per-frame reprojection on the Jetson CPU, so it's off unless asked for --
    # nav_bringup.launch.py turns it on with use_rtabmap:=true.
    align = LaunchConfiguration("realsense_align_depth").perform(context).strip().lower() in (
        "true", "1", "yes",
    )
    pc_raw = LaunchConfiguration("realsense_pointcloud").perform(context).strip().lower()
    pc_en = "false" if pc_raw in ("false", "0", "no") else "true"
    cfg_name = "realsense_pc_on.yaml" if pc_en == "true" else "realsense_pc_off.yaml"
    config_path = os.path.join(ob15_share, "config", cfg_name)
    print(
        f"[ob15] RealSense pointcloud.enable:={pc_en} config_file:={config_path}",
        flush=True,
    )

    rs_launch_pkg = get_package_share_directory("realsense2_camera")
    rs_launch_file = os.path.join(rs_launch_pkg, "launch", "rs_launch.py")

    launch_args = [
        "camera_name:=camera",
        "camera_namespace:=camera",
        "enable_color:=true",
        "enable_depth:=true",
        "enable_gyro:=true",
        "enable_accel:=true",
        "unite_imu_method:=1",
        "depth_module.depth_profile:=424x240x15",
        "rgb_camera.color_profile:=424x240x15",
        # Set explicitly (not via config_file) -- config_file alone wasn't producing
        # /camera/camera/aligned_depth_to_color/image_raw when RTAB-Map needed it.
        # pointcloud.enable works reliably as an explicit CLI arg (rs_launch.py's
        # whitelist), so align_depth.enable gets the same treatment.
        f"align_depth.enable:={'true' if align else 'false'}",
        f"pointcloud.enable:={pc_en}",
        f"config_file:={config_path}",
        "publish_tf:=true",
    ]
    if serial:
        launch_args.append(f"serial_no:={serial}")

    return [
        ExecuteProcess(
            cmd=["ros2", "launch", rs_launch_file] + launch_args,
            output="screen",
            respawn=True,
            respawn_delay=3.0,
        ),
        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            name="realsense_link_to_camera_link",
            # FIXED: --frame-id was "realsense_Link", a name that appears nowhere in
            # ob15.xacro -- it had no parent of its own, so this transform's whole
            # subtree (camera_link and everything realsense2_camera_node publishes
            # under it, including camera_color_optical_frame) was a second, disconnected
            # TF root. RTAB-Map's "getTransform base_link -> camera_color_optical_frame
            # ... two or more unconnected trees" error was this exact break (confirmed by
            # bisecting with tf2_echo: base_link->head_camera worked, head_camera->
            # realsense_Link did not). head_camera is the real URDF link (child of
            # head_tilt, see head_camera_joint) that "realsense_Link" was presumably
            # meant to alias -- using it directly connects the RealSense's tree to the
            # robot's actual kinematic chain instead of a free-floating placeholder name.
            arguments=[
                "--frame-id",
                "head_camera",
                "--child-frame-id",
                "camera_link",
                "--x",
                "0",
                "--y",
                "0",
                "--z",
                "0",
                "--roll",
                "0",
                "--pitch",
                "0",
                "--yaw",
                "0",
            ],
        ),
        Node(
            package="depthimage_to_laserscan",
            executable="depthimage_to_laserscan_node",
            name="depth_to_scan",
            output="screen",
            parameters=[
                {
                    "scan_height": 5,
                    "range_min": 0.2,
                    "range_max": 4.0,
                    "output_frame_id": "camera_depth_optical_frame",
                }
            ],
            remappings=[
                ("image", "/camera/camera/depth/image_rect_raw"),
                ("camera_info", "/camera/camera/depth/camera_info"),
                ("scan", "/depth_scan"),
            ],
        ),
    ]


def generate_launch_description():
    ob15_share = get_package_share_directory("ob15_description")
    default_motors = os.path.join(ob15_share, "config", "ob15_motors.yaml")
    default_kin = os.path.join(ob15_share, "config", "ob15_kinematics.yaml")
    default_bno = os.path.join(ob15_share, "config", "bno055_params.yaml")
    default_rl = os.path.join(ob15_share, "config", "robot_localization.yaml")

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "use_mock_arm_hardware",
                default_value="true",
                description="Passed through to ob15.xacro -- keep true (see bringup.launch.py)",
            ),
            DeclareLaunchArgument(
                "use_mock_gripper_hardware",
                default_value="true",
                description="Passed through to ob15.xacro -- true unless bringup.launch.py is "
                "also running with real PincOpen hardware",
            ),
            DeclareLaunchArgument(
                "finger_mesh_variant",
                default_value="detailed",
                description="Passed through to ob15.xacro: detailed | simple | new",
            ),
            DeclareLaunchArgument("motors_config", default_value=default_motors),
            DeclareLaunchArgument("kinematics_config", default_value=default_kin),
            DeclareLaunchArgument(
                "publish_default_joint_states",
                default_value="true",
                description="Start a plain joint_state_publisher (default/zero values, no "
                "hardware feedback) for the non-fixed head_pan/head_tilt/arm/gripper joints "
                "-- required for robot_state_publisher to complete the TF chain from "
                "base_link out to head_camera/RealSense when arms/head ros2_control "
                "(bringup.launch.py) is NOT also running, otherwise those joints have no "
                "/joint_states source and robot_state_publisher silently stops publishing "
                "TF past head_pan, leaving the camera's TF tree disconnected from base_link "
                "(RTAB-Map's 'two or more unconnected trees' error is this exact symptom). "
                "Set false when bringup.launch.py IS running (full_bringup.launch.py does "
                "this automatically) -- its real joint_state_broadcaster would otherwise "
                "double-publish /joint_states alongside this one.",
            ),
            DeclareLaunchArgument(
                "publish_real_head_joint_states",
                default_value="true",
                description="Start a second sts3215_node instance (config/"
                "ob15_head_feedback_motors.yaml) reading the REAL head_pan/head_tilt servo "
                "positions on bus2 (IDs 7-8) and publishing them to /joint_states, "
                "instead of relying on publish_default_joint_states' static 0.0 for those two "
                "joints. Fixes TF assuming the head is centered when it might physically be "
                "pointed somewhere else -- Nav2/RTAB-Map would otherwise register the camera's "
                "obstacles at the wrong position/orientation. Also engages torque on the head "
                "(InitMotor's default), holding it at its current position rather than letting "
                "it drift while driving. Same false-when-bringup.launch.py-is-running rule as "
                "publish_default_joint_states applies (full_bringup.launch.py handles this "
                "automatically); additionally MUST be false if LeRobot's ob15_host is also "
                "holding this same port -- two processes on one Feetech bus will corrupt each "
                "other's reads/writes (see ARCHITECTURE.md section 1 on this workspace's "
                "existing Nav2/LeRobot mutual-exclusion convention).",
            ),
            DeclareLaunchArgument(
                "publish_kiwi_tf",
                default_value="true",
                description="Forced false when imu_type is not none (EKF owns odom→base_link).",
            ),
            DeclareLaunchArgument(
                "imu_type",
                default_value="none",
                description="none (BNO055 currently faulty) | bno055 | icm20948 -- matches nav_bringup",
            ),
            DeclareLaunchArgument(
                "wheel_odom_only",
                default_value="false",
                description="Skip IMU/EKF; kiwi_drive publishes odom→base_link (use if BNO055 unavailable)",
            ),
            DeclareLaunchArgument(
                "lidar_frame_id",
                # Must match ob15.xacro's lidar <link> name exactly (it's "lidar", not
                # "lidar_Link" -- a prior mismatch here would silently break every LD06
                # scan's TF lookup, since no such frame exists in the URDF).
                default_value="lidar",
                description="Must match ob15.xacro LD06 link name",
            ),
            DeclareLaunchArgument(
                "bno055_params_file",
                default_value=default_bno,
            ),
            DeclareLaunchArgument(
                "robot_localization_config",
                default_value=default_rl,
            ),
            DeclareLaunchArgument("imu_i2c_bus", default_value="7"),
            DeclareLaunchArgument("imu_i2c_address", default_value="104"),
            DeclareLaunchArgument("imu_frame_id", default_value="imu"),
            DeclareLaunchArgument("imu_pub_rate", default_value="50"),
            DeclareLaunchArgument("imu_use_mag", default_value="false"),
            DeclareLaunchArgument("use_lidar", default_value="true"),
            DeclareLaunchArgument(
                "lidar_port",
                default_value="/dev/ttyTHS1",
                description="LD06 serial (ttyTHS1=Jetson UART; ttyUSB0=USB adapter)",
            ),
            DeclareLaunchArgument("laser_scan_dir", default_value="true"),
            DeclareLaunchArgument(
                "lidar_enable_angle_crop",
                default_value="true",
                description="Mask the LD06 arc blocked by the robot's own chassis (see "
                "comment above the ldlidar node). Set false to see raw 360-degree scan.",
            ),
            DeclareLaunchArgument(
                "lidar_angle_crop_min",
                default_value="90.0",
                description="Start of the masked arc (deg). 90/270 keeps exactly the "
                "front 180deg -- verify against a live /scan in RViz.",
            ),
            DeclareLaunchArgument(
                "lidar_angle_crop_max",
                default_value="270.0",
                description="See lidar_angle_crop_min -- verify/adjust against real hardware.",
            ),
            DeclareLaunchArgument("use_realsense", default_value="true"),
            DeclareLaunchArgument("realsense_serial", default_value=""),
            DeclareLaunchArgument("realsense_pointcloud", default_value="true"),
            DeclareLaunchArgument(
                "realsense_align_depth",
                default_value="false",
                description="Publish aligned_depth_to_color (RTAB-Map only; costs Jetson CPU)",
            ),
            OpaqueFunction(function=_build_robot_nodes),
            OpaqueFunction(function=_build_realsense_nodes),
        ]
    )
