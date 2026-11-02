# Nav2 → LeRobot policy handoff: plan

How ROS 2 (Nav2, sensors, safety) and LeRobot (`ob15_host` + policy rollout) share OB15
so the robot can drive to a zone, run a learned policy there, and drive on afterwards.

Status: **plan**. Verified facts are marked ✅ with how they were checked (2026-11-02).
Everything else is design. Owners: **ROS** = the ROS/nav session, **Zones** = the
apartment-zones session (`robot_zones/` only), **LeRobot** = changes in `~/lerobot`.

---

## 1. What exists today

```
caller ─ RunPolicy goal (policy_path := zone name, overloaded) ─► skill_executor
  1. zone lookup (zone_server GetZone)
  2. NavigateToPose → zone.parking_pose
  3. bridge ~/lerobot_mode true (cancel Nav2, release servo buses)
     ready_pose_runner.py (lift + head + arms, LeRobot python, no cameras)
  4. RunPolicy → lerobot_bridge_node
       cancel Nav2 → enable_bus false → spawn ob15_host → spawn lerobot_rollout
       (ob15_client over ZMQ 5555/5556) → wait/timeout/cancel → kill both
       → enable_bus true
```

The skeleton is sound: buses go to LeRobot via `<node>/enable_bus`, inference runs as a
ZMQ client so only `ob15_host` touches hardware, and the buses always come back in a
`finally`. None of it has run end to end on the robot.

## 2. Gaps found (verified), by severity

### G1 — Serial ports disagree between ROS and LeRobot ✅ (fixed by H1)
A read-only Feetech ping (no writes, no torque) on 2026-11-02 found:

| Port | IDs found | Meaning |
|---|---|---|
| `/dev/ttyACM0` (by-id `…5AE6086368`) | 1–6, **7w 8w 9w** | arm + **base wheels** (wheel mode) = bus1 |
| `/dev/ttyACM1` (by-id `…5AE6080648`) | 1–6, 7, 8, **9w** | arm + **head** pan/tilt + **lift** = bus2 |

ROS (`ob15_motors.yaml`, `ob15_head_feedback_motors.yaml`) matches this. LeRobot's
`OB15Config` defaults have `left_arm_port=/dev/ttyACM1` with `base_port` following it,
and `right_arm_port=/dev/ttyACM0` with `head_port` following it. That is the **opposite**.
`ob15_host` (spawned by the bridge with no port overrides) and `ready_pose_runner.py` both
use those defaults. As things stand, base velocity commands would go to the head and lift
IDs, and head position commands to the wheels.

Both sides were "confirmed live" at different times, which means **ttyACM numbering is
not stable across boots/replugs**. Fix this with stable names, not by swapping defaults.

### G2 — RealSense has two owners ✅
Nav runs `realsense2_camera` (424×240 @ 15 Hz, `respawn=True`) for STVL, `/depth_scan` and
the IMU. The policy was trained with `observation.images.head` at **640×480** from the same
D435i (`OB15Config` head camera serial `342222071125`). `ob15_host` opens it directly.
`ready_pose_runner` avoids this by disabling cameras, but `ob15_host` doesn't. Result: the
host fails to open the camera or steals it from nav, and `respawn=True` fights back.

### G3 — ROS safety isn't in the loop during a policy ✅
While `ob15_host` owns the buses, wheels and arms get commands straight from the policy.
`cmd_vel_limiter`, `/e_stop` and the Xbox **B** button have no effect. The only stop is
`ob15_host`'s 500 ms no-command watchdog, which stops the base but leaves the arms in
whatever pose they're in. (XLeRobot's inference panel has an E-stop relay feature; check
whether it cuts servo power.)

### G4 — Odometry goes dark while the policy drives the base ✅
The action includes `x.vel/y.vel/theta.vel`, so the base can move. `sts3215_node` has
released ttyACM0, so `/odom` stops and the EKF holds `odom→base_link` frozen. After the
handoff, AMCL or slam_toolbox see scans that don't match the frozen pose. AMCL may
recover from small offsets, but slam_toolbox can bake the error into the map.

### G5 — IMU-based E-stop trips after the handoff ✅
With the BNO055 off the bus (currently broken, see the runbook), `nav_bringup imu_type:=none`
makes `safety_monitor` watch the RealSense IMU. Releasing the camera for the policy
(G2) silences it, so the monitor latches the E-stop and the base is dead when nav resumes.

### G6 — No stow before driving away
After a policy the arms are wherever the policy left them, often reaching forward. Nav2
then drives with a 0.15 m circular footprint that doesn't include them.

### G7 — Parking accuracy is uncontrolled
Nav2 goal tolerance is 0.12 m / 0.15 rad and goals near counters fight inflation. Policy
success depends on standing where the demos were recorded.

### Map frame for zones ✅
All zone poses and masks are in the PC2 scan map's frame (`robot_zones/maps/`, origin
[-6.2906, -3.5421], 0.05 m). Skills must run in localize mode on that map. Not SLAM, and
not the old `~/ros_maps/apartment.yaml`. `skill_executor` PRECHECK should verify that
`/map`'s origin matches before driving to a zone.

### G8 — Interface debt
`skill_executor` reuses `RunPolicy` (zone name in `policy_path`, skill key parsed from the
first word of `task_description`). There's no phase feedback, no per-phase timeouts, and no
pre-flight check that nothing else (e.g. the XLeRobot inference panel on :8765) has the
serial ports open.

## 3. Target sequence

`skill_executor` becomes an explicit state machine. Every state has a timeout and a
defined failure path. Any failure after step 4 still runs steps 8–10 (the "unwind").

| # | State | What happens | Exit check |
|---|---|---|---|
| 0 | PRECHECK | zone has policy; bridge idle; `/e_stop` false; localized (AMCL cov < threshold, or SLAM TF fresh); no foreign process on `/dev/ob15_bus*` (`fuser`) | all true |
| 1 | NAVIGATE | `NavigateToPose` → `zone.approach_pose` (falls back to `parking_pose`) | SUCCEEDED |
| 2 | FINAL_APPROACH | straight, forward/strafe-only move to `parking_pose` at ≤0.05 m/s with footprint check (Nav2 `DriveOnHeading`, or a small closed-loop P-controller on `map→base_link`) | error ≤ 3 cm / 3° (retry once) |
| 3 | FREEZE_NAV | cancel Nav2 goals; save `pose_before` (map→base_link); `slam_toolbox/pause_new_measurements`; `safety_monitor` IMU check → paused | done |
| 4 | HANDOVER | `enable_bus false` (wheels, head feedback); camera supervisor → release RealSense; verify ports and camera free | `fuser` empty |
| 5 | PRE_POSITION | `ready_pose_runner` (lift, head, arms) with explicit stable ports | rc 0 |
| 6 | RUN_POLICY | `ob15_host` + `lerobot_rollout` (ob15_client); bridge watches `/e_stop` and the cancel request → kill inference immediately | rc 0 / timeout / cancel |
| 7 | STOW | `ready_pose_runner` → global `transport_pose` (arms tucked, lift travel height, head nav tilt) | rc 0 |
| 8 | RETURN | stop `ob15_host`; camera supervisor → restart RealSense; `enable_bus true` | `/odom`, `/scan`, depth cloud, `/joint_states` all fresh |
| 9 | RELOCALIZE | localize mode: `/initialpose` = `pose_before` with inflated covariance + a few `request_nomotion_update`. SLAM mode: resume measurements, check scan-match residual. Clear both costmaps. Resume `safety_monitor` IMU check | pose covariance OK |
| 10 | DONE | result + per-phase timings; caller may chain the next skill | — |

Design choices:
- **Nav2 stays active but idle** during the policy (goals cancelled). Lifecycle-deactivating
  it costs ~10 s per handoff on the Jetson and gains nothing, since the wheels are released anyway.
- **Stow happens while LeRobot still owns the buses** (step 7 before 8), so arms are never
  out while Nav2 can drive.
- **Odometry during the policy (G4), phased.** First: relocalize after (step 9), plus prefer
  localize mode for skill runs. Later: `ob15_host` publishes base wheel velocity on a ZMQ PUB
  side-channel and the bridge republishes it as `/odom`, so the EKF never freezes.

## 4. Work items

### Must do before the first live handoff
| ID | Owner | Item |
|---|---|---|
| H1 | ROS + LeRobot | **Done 2026-11-02.** Both sides now name the buses by adapter USB serial via `/dev/serial/by-id/usb-1a86_USB_Single_Serial_<serial>-if00` (no udev install needed): `5AE6086368` = bus1 (left arm + base), `5AE6080648` = bus2 (right arm + head + lift). ROS: `ob15_motors.yaml`, `ob15_base_only_motors.yaml`, `ob15_head_feedback_motors.yaml`. LeRobot: `OB15Config.left_arm_port/right_arm_port/lift_port` defaults (+ `tests/robots/test_ob15.py`, 9/9 pass), so `ob15_host`, `ready_pose_runner` and recording all get the right buses with no extra flags. `99-ob15.rules` bus lines filled in (and product id corrected 55d4→55d3) for optional `/dev/ob15_bus1/2` aliases. Not yet done: a live run of `ob15_host` on the new paths (test ladder step 2). The bridge's `robot_config_path` is passed to both `ob15_host --robot-config` and `lerobot_rollout --config_path`, which expect different files. Leave it empty until it's split into two params. |
| H2 | ROS | **Camera supervisor (G2).** Replace the `ExecuteProcess(respawn=True)` RealSense launch with a small node exposing `~/enable` (SetBool) that starts/stops `rs_launch`. Bridge calls it next to `enable_bus`. Costmaps tolerate the gap (STVL `expected_update_rate: 0`). |
| H3 | ROS | **Safety during policy (G3, G5).** Bridge subscribes `/e_stop` (and later a joystick button) → kill inference + `ob15_host` immediately (host watchdog stops the base). Add a `~/suspend_imu_check` (SetBool) to `safety_monitor`, used in steps 3/9. |
| H4 | ROS | **Stow (G6).** Step 7 using `transport_pose`, run even on policy failure or cancel. |
| H5 | ROS | **Partly done 2026-11-02:** `SCServo_Linux` `SCSerial::begin` now takes `flock` + `TIOCEXCL` on the bus, so while a ROS servo node owns a bus any second opener (another nav_bringup, LeRobot/pyserial) gets `EBUSY`. Verified: second SDK open, ttyACM alias and pyserial all refused, reopen after close OK. Locks drop on close, so `enable_bus false` still hands the bus to LeRobot. **Remaining:** LeRobot doesn't lock its side, so if it opens first, a ROS node can still open the bus. Bridge pre-flight `fuser` check before `enable_bus true`, plus the camera. |

### Next
| ID | Owner | Item |
|---|---|---|
| N1 | Zones | **Schema done 2026-11-02:** optional per-zone `approach_pose {x,y,yaw}` (Nav2 goal, default parking − 0.30 m along yaw, same yaw, forward-only to parking); `parking_pose` = exact demo pose; top-level `transport_pose` (sibling of `zones:`, ready_pose key format, read via `yaml.safe_load(f).get("transport_pose")`, not served by zone_server). `render_zones.py` validates approach→parking. **Still to do:** real values. They need the map from PC2 and the robot physically at the demo spots (user). |
| N2 | ROS | Final approach (step 2) + pose check. |
| N3 | ROS | Relocalize step (9) + SLAM pause/resume. |
| N4 | ROS | `skill_msgs/ExecuteSkill.action`: goal `zone_name, skill, task_description, policy_timeout_s`; feedback `phase, elapsed_s`; result `success, failed_phase, failure_reason`. Replace the overloaded `RunPolicy` use in `skill_executor`. |
| N5 | ROS | Real footprint polygon (mast + tucked arms) replacing `robot_radius: 0.15`. |
| N6 | Zones → ROS | **Done 2026-11-02.** Masks in `robot_zones/maps/` (Zones). Wired behind `use_costmap_filters:=true` (localize mode only) + optional `static_map:=` in `navigation.launch.py`/`nav_bringup.launch.py` (ROS). Mask topics verified offline. Not yet run with the full stack. |

### Later
| ID | Owner | Item |
|---|---|---|
| L1 | LeRobot + ROS | Base odometry side-channel from `ob15_host` → `/odom` during policies (removes G4 at the source). |
| L2 | LeRobot | Inference placement: measure SmolVLA rate on the Orin Nano. If it's too slow, run the async-inference policy server on PC1 and keep only `ob15_host` + robot client on the Jetson. The bridge's `robot_type`/`robot_remote_ip` already allow this. |
| L3 | LeRobot + ROS | Real application-level readiness from `ob15_host` (ZMQ status RPC) instead of the TCP-port probe. |
| L4 | ROS | Behavior-tree version of the state machine (BT.CPP) once there are 3+ skills. |

## 5. Test ladder (each step passes before the next)

1. **Bench, no motion:** bridge `~/lerobot_mode true/false` 10× → `fuser` shows ownership
   flipping cleanly; ROS `/odom` and `/joint_states` resume every time.
2. **Ports (after H1):** read-only ping through the new `/dev/ob15_bus*` names; then
   `ob15_host` with the profile JSON, wheels off the ground, tiny `x.vel` → correct wheels turn.
3. **Camera handover (after H2):** supervisor off → `ob15_host` opens the head camera at
   640×480 → supervisor on → `/camera/camera/depth/color/points` back within 10 s.
4. **E-stop (after H3):** during a dummy rollout, set `/e_stop` → base stops < 0.5 s and the
   inference process is gone.
5. **Stationary policy:** robot parked by hand, `RunPolicy` directly on the bridge, wheels
   chocked. Watch the full unwind (stow, return, relocalize).
6. **Full skill:** `execute_skill packing_station` from ~2 m away, localize mode.
   Record per-phase timings and success. Target unwind ≤ 30 s.

## 6. Coordination

- Zones session edits only `robot_zones/` (zones yaml, render script, masks). The ROS
  session owns `skill_executor/`, `robot_lerobot_bridge/`, `robot_safety/`, `nav2_params.yaml`
  and launch files. LeRobot-side changes (H1 profile, L1, L2) need the user's go-ahead,
  since `~/lerobot` is a separate repo.
- New optional zone fields show up through `GetZone` automatically (it returns raw YAML),
  so no message changes are needed for N1.
