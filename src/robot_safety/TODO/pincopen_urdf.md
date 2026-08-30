# URDF Refactoring: SolidWorks Export → Xacro Macros

Convert the flat SolidWorks-exported URDF into modular xacro macros that let you swap grippers, cameras, and other end-effectors via launch arguments instead of editing files.

> **The reference**: Pollen Robotics' PincOpen driver. Its `pinc_open_driver/urdf/` layout is the pattern to copy. **The principle**: each subsystem is a macro with a uniform `(prefix, parent_link)` interface. **The win**: testing a new gripper means adding one file and one launch arg, not restructuring the URDF.

---

## Target Layout

```
robot_description/urdf/
├── robot.urdf.xacro              # Composes everything; reads launch args
├── arms/
│   └── so101_arm.urdf.xacro      # SO-101 arm as parameterized macro
├── grippers/
│   ├── so101_default_gripper.urdf.xacro
│   ├── pinc_open_adapter.urdf.xacro   # Wraps PincOpen for our contract
│   └── parallel_gripper.urdf.xacro
├── cameras/
│   ├── realsense_d435i.urdf.xacro
│   ├── realsense_d405.urdf.xacro
│   └── opencv_camera.urdf.xacro
├── base/
│   ├── holonomic_base.urdf.xacro
│   └── lift_gantry.urdf.xacro
├── sensors/
│   ├── ld06_lidar.urdf.xacro
│   └── icm20948_imu.urdf.xacro
└── common/
    ├── inertia_macros.xacro
    ├── frame_macros.xacro
    └── materials.xacro
```

---

## The Macro Contract

Every gripper/camera macro must:

1. Take parameters `prefix` and `parent_link`
2. Connect its base to `parent_link` via a fixed joint at the macro's start
3. Expose a joint named `${prefix}gripper` for the primary actuator (grippers only)
4. Expose a frame named `${prefix}tcp` at the manipulation reach point (grippers only)
5. Optionally expose `${prefix}wrist_camera_mount` if a wrist camera attaches

This contract is what makes swapping work. Stick to it for every macro you write.

---

## The Refactoring Procedure

### Step 1: Find the cut points in the SolidWorks export

Open the exported URDF. Identify the boundaries:

- Where does the base end and the lift/gantry begin?
- Where do the arms attach to the lift carriage?
- Where does each arm end and its gripper begin?

These boundaries become file boundaries.

### Step 2: Extract the SO-101 arm into a macro

```xml
<!-- arms/so101_arm.urdf.xacro -->
<?xml version="1.0"?>
<robot xmlns:xacro="http://www.ros.org/wiki/xacro">

  <xacro:macro name="so101_arm" params="prefix parent xyz:='0 0 0' rpy:='0 0 0'">

    <!-- Base joint connecting to whatever the arm mounts on -->
    <joint name="${prefix}base_joint" type="fixed">
      <parent link="${parent}"/>
      <child link="${prefix}base_link"/>
      <origin xyz="${xyz}" rpy="${rpy}"/>
    </joint>

    <link name="${prefix}base_link">
      <!-- Inertial, visual, collision from SolidWorks export -->
    </link>
    
    <link name="${prefix}shoulder_pan_link"><!-- ... --></link>
    
    <joint name="${prefix}shoulder_pan" type="revolute">
      <parent link="${prefix}base_link"/>
      <child link="${prefix}shoulder_pan_link"/>
      <!-- Origin and limits from SolidWorks export -->
    </joint>
    
    <!-- Continue for all 6 joints + final wrist link -->
    
    <!-- THE CRITICAL ADDITION: tool mount frame at end of arm.
         This is what the gripper attaches to. Distance from wrist
         to mount point comes from CAD measurements. -->
    <link name="${prefix}tool_mount"/>
    <joint name="${prefix}tool_mount_joint" type="fixed">
      <parent link="${prefix}wrist_roll_link"/>
      <child link="${prefix}tool_mount"/>
      <origin xyz="0 0 0.045" rpy="0 0 0"/>
    </joint>

  </xacro:macro>
</robot>
```

When pasting links from the SolidWorks export:
- Prefix every link name: `arm_base_link` → `${prefix}base_link`
- Prefix every joint name
- Prefix every parent/child reference
- Convert mesh paths to `package://robot_description/meshes/...`

### Step 3: Wrap your existing gripper as a macro

```xml
<!-- grippers/so101_default_gripper.urdf.xacro -->
<?xml version="1.0"?>
<robot xmlns:xacro="http://www.ros.org/wiki/xacro">

  <xacro:macro name="so101_default_gripper" params="prefix parent_link">

    <joint name="${prefix}gripper_base_joint" type="fixed">
      <parent link="${parent_link}"/>
      <child link="${prefix}gripper_base"/>
    </joint>

    <link name="${prefix}gripper_base">
      <!-- Visual, collision from SolidWorks gripper -->
    </link>

    <link name="${prefix}gripper_finger"><!-- ... --></link>
    
    <joint name="${prefix}gripper" type="revolute">
      <parent link="${prefix}gripper_base"/>
      <child link="${prefix}gripper_finger"/>
      <origin xyz="0.015 0 0.02"/>
      <axis xyz="1 0 0"/>
      <limit lower="0.0" upper="1.5" effort="5" velocity="2"/>
    </joint>

    <!-- TCP frame (where the policy "reaches to") -->
    <link name="${prefix}tcp"/>
    <joint name="${prefix}tcp_joint" type="fixed">
      <parent link="${prefix}gripper_base"/>
      <child link="${prefix}tcp"/>
      <origin xyz="0 0 0.075"/>
    </joint>

    <!-- Wrist camera mount on the gripper body -->
    <link name="${prefix}wrist_camera_mount"/>
    <joint name="${prefix}wrist_camera_mount_joint" type="fixed">
      <parent link="${prefix}gripper_base"/>
      <child link="${prefix}wrist_camera_mount"/>
      <origin xyz="0 -0.025 0.015" rpy="${pi/2} 0 0"/>
    </joint>

  </xacro:macro>
</robot>
```

### Step 4: Wrap PincOpen with an adapter

PincOpen uses different parameter conventions. Wrap it instead of modifying it:

```xml
<!-- grippers/pinc_open_adapter.urdf.xacro -->
<xacro:macro name="pinc_open_adapter" params="prefix parent_link">
  <joint name="${prefix}pinc_attach" type="fixed">
    <parent link="${parent_link}"/>
    <child link="${prefix}base_link"/>
  </joint>
  
  <!-- Invoke PincOpen's own macro -->
  <xacro:pinc_open_gripper name="pinc_open" prefix="${prefix}"/>
  
  <!-- Add contract pieces PincOpen doesn't provide -->
  <link name="${prefix}tcp"/>
  <joint name="${prefix}tcp_joint" type="fixed">
    <parent link="${prefix}base_link"/>
    <child link="${prefix}tcp"/>
    <origin xyz="0.090 0 0"/>  <!-- Tip of fingers; measure on real gripper -->
  </joint>
  
  <link name="${prefix}wrist_camera_mount"/>
  <!-- ... if a camera bracket has been added to PincOpen ... -->
</xacro:macro>
```

This is why the contract matters: a third-party gripper macro is wrapped to fit our conventions without modifying the third-party code.

### Step 5: Camera macros (with optical frames)

Cameras need optical frames following REP 103: z forward, x right, y down. Standard rotation from camera body to optical frame is `rpy="-pi/2 0 -pi/2"`.

```xml
<!-- cameras/realsense_d435i.urdf.xacro -->
<xacro:macro name="realsense_d435i" params="prefix parent_link xyz rpy">

  <link name="${prefix}_camera_link">
    <visual>
      <geometry>
        <mesh filename="package://robot_description/meshes/cameras/d435.stl"/>
      </geometry>
    </visual>
    <collision>
      <geometry><box size="0.090 0.025 0.025"/></geometry>
    </collision>
    <inertial>
      <mass value="0.072"/>
      <inertia ixx="2.3e-5" ixy="0" ixz="0" iyy="6.9e-5" iyz="0" izz="6.9e-5"/>
    </inertial>
  </link>

  <joint name="${prefix}_camera_mount_joint" type="fixed">
    <parent link="${parent_link}"/>
    <child link="${prefix}_camera_link"/>
    <origin xyz="${xyz}" rpy="${rpy}"/>
  </joint>

  <!-- Optical frames -->
  <link name="${prefix}_camera_color_optical_frame"/>
  <joint name="${prefix}_camera_color_optical_joint" type="fixed">
    <parent link="${prefix}_camera_link"/>
    <child link="${prefix}_camera_color_optical_frame"/>
    <origin xyz="0 0 0" rpy="${-pi/2} 0 ${-pi/2}"/>
  </joint>

  <link name="${prefix}_camera_depth_optical_frame"/>
  <joint name="${prefix}_camera_depth_optical_joint" type="fixed">
    <parent link="${prefix}_camera_link"/>
    <child link="${prefix}_camera_depth_optical_frame"/>
    <origin xyz="-0.0175 0 0" rpy="${-pi/2} 0 ${-pi/2}"/>
  </joint>

</xacro:macro>
```

### Step 6: Top-level composition

```xml
<!-- robot.urdf.xacro -->
<?xml version="1.0"?>
<robot xmlns:xacro="http://www.ros.org/wiki/xacro" name="xlerobot">

  <!-- Configurable arguments — what makes the URDF modular -->
  <xacro:arg name="left_gripper" default="so101_default"/>
  <xacro:arg name="right_gripper" default="so101_default"/>
  <xacro:arg name="head_camera" default="realsense_d435i"/>

  <!-- Includes -->
  <xacro:include filename="$(find robot_description)/urdf/base/holonomic_base.urdf.xacro"/>
  <xacro:include filename="$(find robot_description)/urdf/base/lift_gantry.urdf.xacro"/>
  <xacro:include filename="$(find robot_description)/urdf/arms/so101_arm.urdf.xacro"/>
  <xacro:include filename="$(find robot_description)/urdf/grippers/so101_default_gripper.urdf.xacro"/>
  <xacro:include filename="$(find robot_description)/urdf/grippers/pinc_open_adapter.urdf.xacro"/>
  <xacro:include filename="$(find robot_description)/urdf/cameras/realsense_d435i.urdf.xacro"/>
  <xacro:include filename="$(find robot_description)/urdf/cameras/realsense_d405.urdf.xacro"/>

  <xacro:property name="left_gripper_choice" value="$(arg left_gripper)"/>
  <xacro:property name="right_gripper_choice" value="$(arg right_gripper)"/>

  <!-- Compose the robot -->
  <link name="base_footprint"/>
  
  <xacro:holonomic_base prefix="" parent="base_footprint"/>
  <xacro:lift_gantry prefix="" parent="chassis_link" xyz="0 0 0.40"/>

  <!-- Left arm + gripper (conditional) -->
  <xacro:so101_arm prefix="left_" parent="lift_carriage_link" xyz="0 0.10 0"/>
  <xacro:if value="${left_gripper_choice == 'so101_default'}">
    <xacro:so101_default_gripper prefix="left_" parent_link="left_tool_mount"/>
  </xacro:if>
  <xacro:if value="${left_gripper_choice == 'pinc_open'}">
    <xacro:pinc_open_adapter prefix="left_" parent_link="left_tool_mount"/>
  </xacro:if>

  <!-- Right arm + gripper (same pattern) -->
  <xacro:so101_arm prefix="right_" parent="lift_carriage_link" xyz="0 -0.10 0"/>
  <xacro:if value="${right_gripper_choice == 'so101_default'}">
    <xacro:so101_default_gripper prefix="right_" parent_link="right_tool_mount"/>
  </xacro:if>
  <xacro:if value="${right_gripper_choice == 'pinc_open'}">
    <xacro:pinc_open_adapter prefix="right_" parent_link="right_tool_mount"/>
  </xacro:if>

  <!-- Head pan/tilt + camera -->
  <link name="head_pan_link"/>
  <joint name="head_pan" type="revolute">
    <parent link="lift_top_link"/>
    <child link="head_pan_link"/>
    <axis xyz="0 0 1"/>
    <limit lower="-1.57" upper="1.57" effort="2" velocity="3.14"/>
  </joint>
  <link name="head_tilt_link"/>
  <joint name="head_tilt" type="revolute">
    <parent link="head_pan_link"/>
    <child link="head_tilt_link"/>
    <axis xyz="0 1 0"/>
    <limit lower="-0.785" upper="0.785" effort="2" velocity="3.14"/>
  </joint>

  <xacro:realsense_d435i prefix="head" parent_link="head_tilt_link" xyz="0.05 0 0" rpy="0 0 0"/>

  <!-- Wrist cameras attach to the wrist_camera_mount frames from gripper macros -->
  <xacro:realsense_d405 prefix="left_wrist" parent_link="left_wrist_camera_mount" xyz="0 0 0" rpy="0 0 0"/>
  <xacro:realsense_d405 prefix="right_wrist" parent_link="right_wrist_camera_mount" xyz="0 0 0" rpy="0 0 0"/>

</robot>
```

---

## What to Subtract from the SolidWorks Export

| Item | Reason | What to do |
|---|---|---|
| Auto-generated inertia | SolidWorks assumes wrong densities | Recompute or measure |
| Inline `<gazebo>` blocks | Sim-specific | Move to `*_gazebo.urdf.xacro` |
| Hardcoded absolute mesh paths | Won't work on other systems | Convert to `package://...` |
| Identity origins everywhere | Noise; defaults are zero | Remove |
| Per-link material entries | Repetition | Move to `materials.xacro` |
| `world` link | Robot floats from your base | Delete; let integration provide parent |

## What to Add

| Item | Why |
|---|---|
| Tool mount frame at end of arm | Single most important addition; grippers attach here |
| TCP frames in grippers | Manipulation policies reach toward TCP |
| Optical frames for cameras | ROS image processing needs REP 103 conventions |
| Camera mount frames on robot | Plug-in points for camera macros |
| Joint limits and dynamics | SolidWorks rarely produces good limits |
| ros2_control blocks | In separate file like `gripper_ros2_control.xacro` |

---

## Conversion Script

Handles the mechanical 80%. The remaining 20% (macro decomposition, tool mount frames, inertia fixes) is manual.

```python
#!/usr/bin/env python3
"""
solidworks_to_xacro.py — Convert SolidWorks URDF export to parameterized macro.
Usage: solidworks_to_xacro.py <input_urdf> <output_xacro>
"""
import re, sys
from pathlib import Path

def convert(input_path: Path, output_path: Path, prefix_arg: str = "${prefix}"):
    text = input_path.read_text()
    
    # 1. Convert mesh paths to package:// URIs
    text = re.sub(
        r'filename="[^"]*meshes/([^"]+)"',
        r'filename="package://robot_description/meshes/\1"',
        text
    )
    
    # 2. Prefix all link names
    text = re.sub(r'<link name="([^"]+)">', rf'<link name="{prefix_arg}\1">', text)
    
    # 3. Prefix all joint names
    text = re.sub(r'<joint name="([^"]+)"', rf'<joint name="{prefix_arg}\1"', text)
    
    # 4. Prefix parent/child references
    text = re.sub(r'<parent link="([^"]+)"/>', rf'<parent link="{prefix_arg}\1"/>', text)
    text = re.sub(r'<child link="([^"]+)"/>', rf'<child link="{prefix_arg}\1"/>', text)
    
    # 5. Wrap in macro skeleton
    template = '''<?xml version="1.0"?>
<robot xmlns:xacro="http://www.ros.org/wiki/xacro">

  <xacro:macro name="MACRO_NAME" params="prefix parent xyz:='0 0 0' rpy:='0 0 0'">

    <joint name="${prefix}base_joint" type="fixed">
      <parent link="${parent}"/>
      <child link="${prefix}base_link"/>
      <origin xyz="${xyz}" rpy="${rpy}"/>
    </joint>

    <!-- ===== Pasted from SolidWorks below ===== -->
%CONTENT%
    <!-- ===== End pasted content ===== -->

    <!-- TODO: add tool_mount or other terminal frames here -->

  </xacro:macro>
</robot>
'''
    inner = re.search(r'<robot[^>]*>(.*)</robot>', text, re.DOTALL)
    content = inner.group(1) if inner else text
    
    output_path.write_text(template.replace('%CONTENT%', content))
    print(f"Wrote {output_path}")
    print("\nManual cleanup still needed:")
    print("  - Replace MACRO_NAME with your macro's name")
    print("  - Remove previous 'world' link")
    print("  - Remove original base joint (connecting to world)")
    print("  - Add tool_mount frame at terminal link")
    print("  - Verify all parent/child references are prefixed")
    print("  - Move ros2_control blocks to a separate file")
    print("  - Move any <gazebo> tags to a separate file")


if __name__ == '__main__':
    if len(sys.argv) != 3:
        print(f"Usage: {sys.argv[0]} <input_urdf> <output_xacro>")
        sys.exit(1)
    convert(Path(sys.argv[1]), Path(sys.argv[2]))
```

---

## Validation After Conversion

```bash
# 1. Parse with xacro
xacro robot_description/urdf/robot.urdf.xacro > /tmp/robot.urdf

# 2. URDF structural check
check_urdf /tmp/robot.urdf

# 3. Visual check
ros2 launch robot_description description.launch.py

# 4. Try with each gripper variant
ros2 launch robot_description description.launch.py left_gripper:=pinc_open

# 5. TF tree check
ros2 run tf2_tools view_frames
```

**Pass criterion**: TF tree has no orphan frames, no duplicate transforms, all expected frames present. URDF parses without errors.

---

## What This Gets You

| Capability | How |
|---|---|
| Swap PincOpen in/out | `left_gripper:=pinc_open` at launch time |
| Compare gripper performance | Collect data with each, train, compare |
| Add cameras | New camera macro + one `xacro:foo_camera` line |
| Single-arm dev variant | Skip the second arm instantiation in top-level |
| Add new robot variant | Compose existing macros differently |

---

## Things That Will Bite You

**Mesh scale mismatches**: SolidWorks exports in mm; ROS expects meters. Add `scale="0.001 0.001 0.001"` to mesh tags or convert meshes.

**Joint axis sign**: SolidWorks and your motor controller may disagree on positive direction. Command `+0.1 rad`, watch direction, flip `<axis>` if needed.

**Forgotten parent references**: Prefixing link names without prefixing references in joint parent/child fields = broken TF tree at launch.

**The `world` link**: SolidWorks includes one. Yours is `base_footprint` or `chassis_link`. Don't import the SolidWorks `world`.

**Inertia recomputation**: Garbage inertias confuse Gazebo. For non-sim deployment exact values don't matter much, but verify they're not wildly wrong.
