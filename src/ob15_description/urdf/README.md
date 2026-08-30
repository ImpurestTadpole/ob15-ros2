# urdf/ — which file is which

**`ob15.xacro`** is the canonical, actively-used robot description. Every launch
file in this package (`bringup.launch.py`, `robot_nav.launch.py`) processes this
file via `xacro`. It has:
- Bug-fixed joint names/limits vs. the raw SolidWorks export (see the header comment
  in the file for the list of fixes).
- Real meshes/inertials from CAD.
- The PincOpen gripper macro wired in as the end effector for both arms
  (`ob15_pincopen_gripper.xacro` + `ob15_pincopen_gripper_{links,joints,ros2_control}.xacro`).
- A `<ros2_control>` block for arms/gantry/head (mock-only -- see the comment at the
  top of the file for why) and for each gripper (mock or real `pinc_open_driver`,
  independently selectable).

Joint names use the SolidWorks-derived convention: `left_arm_joint_1`..`left_arm_joint_5`,
`gantry_axis`, `head_pan_joint`, `head_tilt_joint`, `wheel_1_joint`..`wheel_3_joint`,
plus `left_pinc_open_gripper`/`right_pinc_open_gripper` from the gripper macro.

## `ob15.urdf`, `ob15_sw_export_v3.6.1.urdf`, `ob15_v3.6.1.csv` — legacy, not used

**`ob15.urdf`** is a separate, hand-authored robot description that predates the
xacro rewrite. It uses a **completely different joint-naming convention** --
`left_arm_shoulder_pan`, `left_arm_elbow_flex`, `left_arm_wrist_flex`,
`left_arm_wrist_roll`, `left_arm_gripper`, `lift_joint`, `head_gimbal_yaw`,
`head_gimbal_pitch` -- that matches LeRobot's `OB15` motor-naming scheme
(`lerobot/robots/ob15/ob15.py`) exactly, rather than the SolidWorks export's naming.
It has no PincOpen gripper integration and no `<ros2_control>` block.

No launch file processes this file anymore (`robot_nav.launch.py` used to load it
directly as static text -- that was a bug: it meant the nav stack's
`robot_state_publisher` and the arm stack's (`bringup.launch.py`, via `ob15.xacro`)
were publishing two different, incompatible robot descriptions if run together.
Fixed to both use `ob15.xacro`).

Kept for reference only: `ob15_sw_export_v3.6.1.urdf` is the raw, unfixed SolidWorks
export `ob15.xacro` was derived from, and `ob15_v3.6.1.csv` is SolidWorks' mass
properties export for the same revision. Neither is referenced by any launch file.

### If you need LeRobot-matching joint names in ROS

`ob15.urdf`'s naming scheme was presumably written to let ROS-side `/joint_states`
line up 1:1 with LeRobot's `.pos` action/observation keys (e.g. ROS joint
`left_arm_shoulder_pan` ↔ LeRobot key `left_arm_shoulder_pan.pos`). That's a real,
useful property that `ob15.xacro`'s SolidWorks-derived names
(`left_arm_joint_1`..`5`) don't have today. If you want it back, the correct fix is
to **rename `ob15.xacro`'s arm joints** to the LeRobot convention (and update
`ob15_controllers.yaml` + any launch file joint lists to match) -- not to resurrect
`ob15.urdf`, which would reintroduce the dual-description bug above. This hasn't
been done yet; flagging it here since it's exactly the kind of naming mismatch that
matters once a ROS↔LeRobot bridge tries to correlate joint state by name.
