# Day Zero: First Day With the Parts

You ordered everything from the BOM. The boxes have arrived. You have a free weekend. What now?

This document is what to do *before* any other document applies. Most builders skip this and pay for it later in mystery bugs and re-assembly. The discipline here is short but essential.

> **The single most important rule of Day Zero**: do not power on anything that costs more than $100 until you've verified its wiring with a multimeter. There's no glory in catching the smell of burning electronics later.

---

## Before You Start

You need these tools available before unboxing anything. If you don't have them, get them first:

- Multimeter (any cheap one is fine — you're checking continuity and voltage, not microvolts)
- Anti-static wrist strap (if working with the Jetson, 3090 Ti, or any PCB)
- Phone or camera (for photographing everything)
- Notebook and pen (paper, not digital — your hands will be dirty)
- Hex/Allen key set (metric, M2-M8)
- Phillips and flathead screwdrivers
- Wire strippers and crimpers
- A clear workspace at least 1m × 2m
- Good lighting

If any of these are missing, get them today and start tomorrow. Working without proper tools wastes more time than it saves.

---

## Step 1: Unbox and Inventory (1-2 hours)

Don't try to assemble anything yet. The first task is verifying you have everything.

### Procedure

1. **Find the BOM.xlsx file from the project documentation.** Print it or have it open on a second screen.

2. **Set up an inventory area.** Clear table, organized by BOM categories. Group items by category (Arms, Base, Cameras, etc.) as you unbox them.

3. **Open each package carefully.** Don't damage packaging until you've confirmed contents — you may need to return items.

4. **For each item, verify against BOM:**
   - Exact model number (LD06 vs LD19 vs LD20 — they're different)
   - Quantity matches (you ordered 2 D405s, you got 2 D405s)
   - Visible damage check (shipping is hard on PCBs)
   - Cable/accessory completeness (D435i comes with USB cable; D405 may not)

5. **Photograph the inventory laid out by category.** This becomes useful evidence for returns, insurance claims, and remembering what you had.

6. **Note serial numbers and revisions of major components:**
   - Jetson Orin Nano: full part number and revision
   - RealSense cameras: each one's serial (printed on label)
   - Motors and motor controllers
   - Battery model and date of manufacture

7. **Check critical hardware compatibility:**
   - Jetson power supply matches Jetson voltage spec
   - USB cables are USB 3.0 (RealSense requires USB 3.0; USB 2.0 cables are visually identical but will silently underperform)
   - Servo voltages match your DC-DC converter outputs

### Red Flags to Catch Now

Any of these means stop and resolve before continuing:

- Bent pins on connectors or PCBs
- Damaged USB ports on the Jetson
- LiFePO4 battery that's hot, swollen, or smells wrong
- Servos that rattle when shaken (internal mechanical damage)
- Motor controllers with visible burn marks
- Cracked lenses on cameras
- Aluminum extrusion that's bent or has stripped T-slot grooves

Returning damaged components now is easy. After you've started assembly, much harder.

### Output of Step 1

A folder (digital or physical) containing:
- BOM checklist with every item ticked off
- Photos of laid-out inventory
- Notes on serial numbers, revisions, and any concerns
- A pile of empty boxes (keep them for at least 30 days in case of returns)

---

## Step 2: Power Supply Verification (1 hour)

Before connecting anything expensive to power, verify the power supplies themselves.

### Procedure

1. **Plug in each DC-DC converter individually with no load.**
2. **Measure output voltage with multimeter.**
3. **Verify against expected voltage:**
   - 24V → 12V converter should output 11.8-12.2V
   - 24V → 5V converter should output 4.9-5.1V
   - Servo bus power should match your servo spec
4. **Check polarity.** Confirm positive and negative match your wiring expectations before connecting anything sensitive.
5. **Test under simulated load.** Connect a known resistor (e.g., 100Ω at 12V draws ~1.4W) and verify voltage stays stable.

If any converter outputs wrong voltage or has reversed polarity, **replace it now**. Do not "fix" cheap converters with electrical tape. Buy a new one.

### Battery Specific

Your LiFePO4 battery deserves special attention:

1. Read the BMS specifications carefully. Know its undervoltage cutoff, overcurrent protection, and charging requirements.
2. Charge it fully on its proper charger before any use.
3. Measure terminal voltage when fully charged (24V system: should be ~28-29V at full charge for LiFePO4).
4. Never short the terminals, even briefly. The current capability of these batteries can weld a screwdriver to itself.

---

## Step 3: Bench-Test Each Subsystem in Isolation

Before any integration, verify each major component works on its own bench. This catches DOA (dead on arrival) components when you can still return them.

### Test 1: Jetson Orin Nano (30 minutes)

Goal: Verify Jetson boots, network works, USB ports function.

1. Connect monitor, keyboard, mouse directly to Jetson (not via robot)
2. Power on with provided power supply
3. Boot Ubuntu — verify boot completes without errors
4. Connect via Ethernet, verify internet
5. Run `lsusb` — verify USB ports are detected by the OS
6. Update the OS: `sudo apt update && sudo apt upgrade -y`
7. Reboot to verify nothing breaks

If Jetson doesn't boot or has thermal issues, you'll catch it now. Returning a defective Jetson at this stage is straightforward.

### Test 2: 3090 Ti Workstation (30 minutes)

Goal: Verify GPU drivers, CUDA, internet.

1. Boot Ubuntu on the workstation
2. Install NVIDIA drivers if not already present
3. Verify with `nvidia-smi` — should show the 3090 Ti and driver version
4. Install CUDA 12.x and verify with `nvcc --version`
5. Test GPU with a simple CUDA workload (rocm-smi or `gpu-burn`)
6. Verify the GPU thermals are reasonable under load

If GPU drivers don't install cleanly, you'll have headaches forever. Sort this out in isolation.

### Test 3: Each Servo Individually (1-2 hours)

Goal: Confirm every servo works before installing it in an arm.

1. Connect one servo at a time to a USB-TTL adapter
2. Use Feetech's official tool or Python `scservo_sdk` to:
   - Read the servo's current ID
   - Set a unique ID (1, 2, 3, ...)
   - Command small position changes
   - Verify smooth motion in both directions
   - Read back position to verify encoder works
3. Note any servo that:
   - Doesn't respond
   - Has rough motion (clicking, grinding)
   - Has electrical noise (random position jumps)
   - Gets unusually hot

**Do not install a suspect servo in the robot.** Replacing a servo inside an assembled arm is hours of work. Replacing a bad one before assembly is minutes.

This step takes time but you'll catch any DOA servos when returns are easy. Test all of them — the lift servo, gripper servos, every arm joint, every leader arm joint. Out of 30+ servos, expect 1-2 to have issues. That's normal manufacturing variance.

### Test 4: Each Camera (30 minutes per camera)

Goal: Verify the RealSense cameras stream correctly.

1. Connect one camera at a time to a workstation with realsense-viewer installed
2. Verify RGB stream works at expected resolution
3. Verify depth stream works
4. Move the camera while watching the streams — verify smooth video, no dropouts
5. For D435i: verify the IMU stream (gyro + accel)
6. Note the firmware version of each camera

Test on workstation, not Jetson. The Jetson's USB will get tested later — for now you want to verify the cameras themselves are good.

### Test 5: LD06 Lidar (15 minutes)

Goal: Confirm lidar produces scan data.

1. Connect to a workstation via USB
2. Use the manufacturer's tool or a simple Python script to read scans
3. Verify 360° coverage at expected rate (10 Hz typical)
4. Move the lidar around — verify ranges update sensibly

### Test 6: IMU (15 minutes)

Goal: Confirm ICM20948 communication.

1. Connect to a microcontroller or development board (or directly to Jetson via I2C)
2. Read raw accel, gyro, magnetometer values
3. Verify they're not all zeros, not stuck at constants
4. Move and rotate the IMU — verify values change as expected

### Output of Step 3

A list, in your build journal, of:
- Each tested subsystem and its result
- Any components flagged for return
- Firmware versions for cameras
- Servo IDs as configured
- Any quirks discovered (this servo has slight backlash, this camera's firmware is older, etc.)

---

## Step 4: Establish Your Build Journal

This is critical and almost everyone skips it.

### What a Build Journal Is

A single file (or notebook) where you record every notable decision, configuration value, and issue encountered. Not a polished document — a working log.

### What Goes In It

- Date and what you worked on
- Any non-default configuration values (servo IDs, motor controller settings, calibration offsets)
- Wiring photos with annotations
- Things that went wrong and how you fixed them
- Reminders for future you ("Need to re-check IMU mounting orientation")

### Why It Matters

Six months into the build, you will not remember which firmware version is on the D435i, why servo #14 has a 5° offset in calibration, or which day you swapped the lift motor. The journal is the source of truth.

### Format Recommendation

A single markdown file: `build_journal.md` in the project root, with entries in reverse chronological order (newest at top). Photos as files in a `journal_photos/` directory, referenced by filename.

If you're a paper-notebook person, use one of those. The medium matters less than the discipline.

---

## Step 5: First Real Decisions

By the end of Day Zero you'll have made some decisions that affect everything else. Document them explicitly.

### Decision 1: Servo ID Assignment

You have 14+ STS3215 servos. Each needs a unique ID. The ID assignment is mostly arbitrary but must be **consistent and documented**.

Recommended scheme:
- Left arm: IDs 1-6 (shoulder pan, shoulder lift, elbow, wrist flex, wrist roll, gripper)
- Right arm: IDs 11-16 (same order)
- Head: IDs 20-21 (pan, tilt)
- Lift: ID 30

Document this in the journal and on physical labels stuck to each servo.

### Decision 2: USB Device Names (udev Rules)

USB devices enumerate randomly. `/dev/ttyACM0` might be the left arm bus today and the lidar tomorrow. This breaks everything.

Set up udev rules early. For each USB device, find a unique attribute (serial number, vendor ID) and assign a stable symlink:

```bash
# Example: /etc/udev/rules.d/99-robot.rules
SUBSYSTEM=="tty", ATTRS{serial}=="ABC123", SYMLINK+="feetech_left_arm"
SUBSYSTEM=="tty", ATTRS{serial}=="DEF456", SYMLINK+="feetech_right_arm"
SUBSYSTEM=="tty", ATTRS{serial}=="GHI789", SYMLINK+="ld06_lidar"
```

Document the serial-to-function mapping. This file becomes invaluable.

### Decision 3: Workspace Layout

Decide where the robot will live and where you'll work on it:

- Build space: ~2m × 2m of clear floor, accessible from multiple sides
- Tool storage: nearby, organized
- Battery charging: dedicated location away from flammables
- Documentation station: laptop or screen positioned for reference during work

This sounds trivial but a bad workspace layout costs time every single day of the build.

---

## What Day Zero Does NOT Cover

Things that are explicitly **not** day-zero work:

- ❌ Assembly of arms (multi-day, separate process)
- ❌ Frame construction (CAD-dependent, separate process)
- ❌ Software installation beyond OS basics
- ❌ Calibration (requires assembled hardware)
- ❌ ROS2 workspace build (requires more decisions)

If you find yourself doing any of these on Day Zero, you're skipping ahead. Stop. The verification work above is foundational.

---

## End of Day Zero Checklist

By end of day, you should have:

- [ ] BOM verified against received parts; any returns initiated
- [ ] Power supplies verified safe
- [ ] Battery charged and tested
- [ ] Jetson booted and updated
- [ ] 3090 Ti workstation drivers installed and verified
- [ ] Every servo individually tested and ID-assigned
- [ ] Every camera verified
- [ ] LD06 lidar verified
- [ ] IMU verified
- [ ] Build journal started
- [ ] Servo ID scheme documented
- [ ] udev rule plan started (won't be complete until devices installed in robot, but at least understood)
- [ ] Workspace organized

If you've done all of this, you're ready for Phase 1 (Robot Build and Calibration) per the README. If you haven't, finish before moving on.

---

## Things That Will Bite You If You Skip This

To make the case for not skipping:

**Skipping inventory check**: discover at week 3 of assembly that you're missing 2 wheel motors. Order, wait, lose momentum.

**Skipping power verification**: cook the Jetson on first power-on because a DC-DC converter was outputting 12V instead of 5V. $500 replacement, weeks of delay.

**Skipping servo bench testing**: install a dead servo deep in an arm assembly. Discover during calibration. Disassemble the arm, replace, reassemble, recalibrate. Two days lost.

**Skipping the build journal**: month 4, the lift drift is back. Don't remember what you changed in week 6 that fixed it before. Re-debug from scratch.

**Skipping udev rules**: every reboot has a 30% chance of swapping which arm is which. Spend hours debugging "intermittent" issues that are actually device name shuffling.

Day Zero takes 6-10 hours. Saves dozens of hours later. It is not optional discipline.

---

## When Day Zero Is Complete

Open the README. Find Phase 1. Open `BUILD_SEQUENCE.md`. Begin Phase 1 work with confidence that the foundation is solid.

Now you can build.
