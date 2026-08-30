# Architecture v2: 18D Whole-Body Action Space

This document captures the architectural decisions that shape the rest of the project. It supersedes any older "arms-only" framing in earlier drafts of the change list documents. All other documents must be consistent with this one.

> **Status**: Authoritative architecture document. Other documents (README, bridge spec, zone_control, build_sequence, verification_gates, cotrain_changes, structure) align to this. Discrepancies should be resolved in favor of this document.

---

## The Three Architectural Decisions

### Decision 1: Always-18D Action Space with Masking-Based Co-Training

The policy operates on an 18-dimensional action space at all times:

```
[ left_arm_×6, right_arm_×6, head_pan, head_tilt, base_x_vel, base_y_vel, base_theta_vel, gantry_height_mm ]
```

This matches the existing data collection pipeline (`ob15_general_dataset_v1` and related datasets), which is already structured 18D. No infrastructure changes are needed in the dataset format.

The policy is trained via co-training on mixed sources:

- **Your apartment 18D data** (full mask, all 18 dimensions active): the core training signal. Smaller dataset by episode count but most relevant.
- **Public stationary-arm data** (masked to 12 active dimensions, 4 base/lift dimensions ignored, plus head treated per-source): provides visual and language diversity. Large episode count.
- **Other matched-arm sources** (varying masks): contribute visual variation without polluting action signal.

The masking strategy is in `policy_training.md` with per-source mask profiles.

**Why this over per-task action modes**: an earlier draft proposed two robot classes (arms-only 14D and whole-body 18D) with the action mode declared per task. That design has implementation overhead — two robot classes to maintain, action-mode metadata on every skill, bridge protocol changes for variable action dimensions. The 18D-with-masking approach trades that complexity for training data complexity: every policy outputs 18 dimensions even when most are stationary. The masking strategy absorbs public datasets to provide enough training signal without requiring proportionally more local data collection. This is the standard pattern in modern VLA work (RT-2, Octo, π0 use variants of this).

The trade is worth it because the data pipeline is already 18D, teleop infrastructure already exists, and previous projects in this lineage have established the workflow.

### Decision 2: Bridge Bypasses Nav2 During Policy Execution

When a policy is active, the bridge routes its base and lift commands directly to the hardware drivers, not through Nav2.

**Why bypass**: Nav2 is built for navigation through free space. Its costmap layers treat anything in space as an obstacle to avoid. Manipulation requires driving toward objects — the clothes pile, the shelf edge, the table — which Nav2's costmap would block by inflating around them and refusing to plan paths into them.

Routing through Nav2 would create a fight: policy commands "move base 3cm forward toward target," Nav2 sees the target as a costmap obstacle and refuses, the base doesn't move, the policy re-commands. The robot freezes mid-manipulation.

**What the bridge does instead**:

During policy execution:

1. Bridge cancels any pending Nav2 goals
2. Bridge commands `/cmd_vel` directly to wheel controllers (not via Nav2's controller_server)
3. Bridge enforces velocity and acceleration limits at its own layer
4. Hardware-level safety (motor controller current limits, mechanical E-stop) remains active
5. Watchdog timer aborts policy if commands go silent or invalid
6. Behavior tree continues monitoring for timeout or obvious failure

When policy execution ends:

1. Bridge sends final stop command (`/cmd_vel = 0`)
2. Nav2 resumes normal operation
3. Skill executor can issue new navigation goals

**Safety story**: the safety burden moves from Nav2's costmap layer to:

- ROS2 wheel controller velocity/acceleration limits (hardware-enforced)
- Bridge's own command limit enforcement
- Hardware E-stop button (always live)
- BT timeout monitoring
- Optionally: a separate `safety_monitor` node watching for current spikes, IMU spikes indicating collision, sudden depth changes

This is the same safety model used in Mobile ALOHA and similar mobile manipulation research. It works in practice.

### Decision 3: Charger Is an Optional Known Zone

The charging station is a known location but not a required starting point. The robot can start operations from any known pose.

**Implementation**: the charger is registered in `apartment_zones.yaml` as a zone of type `charging`:

```yaml
zones:
  - name: charging_station
    type: charging
    parking_pose: { x: 0.0, y: 0.0, yaw: 0.0 }
    docking_pose: { x: 0.05, y: 0.0, yaw: 0.0 }
    # No workspace_volume — no manipulation here
```

Charging-specific BT primitives (DockToCharger, UndockFromCharger, ReturnToCharger) exist but are not part of the mandatory startup sequence. The skill executor can invoke them as part of a "return to charger" task or as an automatic suffix to long tasks.

**What this means for daily operation**: the robot can be powered on from any known pose. RTAB-Map relocalizes against the saved map and figures out where it is. The user's first command kicks off operation from wherever the robot happens to be.

**Future work** (not in v1):

- Automatic return to charger when battery drops below threshold
- Charge-aware task scheduling
- Auto-dock from approximate position using visual fiducial

These can be added incrementally without changing the architecture.

---

## What This Means in Practice

### The Operational Flow

A typical voice-commanded task end-to-end:

1. Robot is somewhere in the apartment (charger, parked, or arbitrary location)
2. RTAB-Map has relocalized; robot knows its pose
3. User: "Hey robot, pick up the clothes from the bedroom floor"
4. Voice stack processes the command → structured intent
5. Skill executor identifies the skill (`pickup_clothes`), zone (`bedroom_floor`), and target object
6. **Navigation phase**: Nav2 plans path to zone parking pose; robot drives there
7. **Pre-policy handoff**: skill executor stops Nav2, commands `/cmd_vel = 0`, waits for base settled
8. **Policy execution phase**: bridge invokes 18D policy. Policy commands arms, head, base velocities, lift. Bridge routes all of them to ROS2 drivers directly. Nav2 is dormant.
9. **Post-policy handoff**: policy completes (or BT times out). Bridge sends final stop. Skill executor confirms.
10. **Return phase** (optional): Nav2 navigates robot to a parking pose or charger

The policy controls everything that needs coordination during manipulation. Nav2 controls navigation between zones. The bridge mediates the handoff.

### Action Authority Table

| Subsystem | Hardware driver | During navigation | During policy execution |
|---|---|---|---|
| Base wheels | ROS2 | Nav2 → controller → wheels | Bridge → wheel controller (Nav2 dormant) |
| Lift axis | ROS2 | Skill exec or manual | Policy → bridge → lift driver |
| Head pan/tilt | ROS2 | Held or manual | Policy → bridge → pan/tilt driver |
| Arms (×2) | ROS2 | Held in travel pose | Policy → bridge → trajectory controller |

Hardware driver ownership never changes. ROS2 always owns the drivers. What changes is who's commanding them.

### State Observation

State observation is always 18-dimensional, matching the action space:

```python
observation = {
    "observation.images.head": (H, W, 3),
    "observation.images.left_wrist": (H, W, 3),
    "observation.images.right_wrist": (H, W, 3),
    "observation.state": [18 values matching action space order]
}
```

The state vector mirrors the action vector dimension-by-dimension. The policy sees current values for arms, head, base velocities, and lift height. It outputs target values for the same.

---

## Bridge Protocol

The bridge protocol stays simple because there's only one action space.

### Proto Schema

```protobuf
message StartPolicyRequest {
  string policy_name = 1;
  string task_description = 2;
  string pretrained_path = 3;
  int32 chunk_size = 4;
  int32 chunk_threshold = 5;
}

message Observation {
  map<string, bytes> images_jpeg = 1;
  repeated float state = 2;          // 18 floats matching the joint order
  map<string, FloatArray> auxiliary = 3;
  double timestamp = 4;
}

message ActionChunk {
  repeated FloatArray actions = 1;   // Each action is 18 floats
  float dt = 2;
  uint64 chunk_id = 3;
}
```

No action mode enum. No per-task configuration. The bridge always sends 18D state, always receives 18D actions, always routes to all four subsystems.

### Joint Order (Canonical)

The 18 dimensions are ordered as in the existing dataset:

```
0:  left_arm_shoulder_pan
1:  left_arm_shoulder_lift
2:  left_arm_elbow_flex
3:  left_arm_wrist_flex
4:  left_arm_wrist_roll
5:  left_arm_gripper
6:  right_arm_shoulder_pan
7:  right_arm_shoulder_lift
8:  right_arm_elbow_flex
9:  right_arm_wrist_flex
10: right_arm_wrist_roll
11: right_arm_gripper
12: head_pan
13: head_tilt
14: x.vel               (base linear x velocity)
15: y.vel               (base linear y velocity)
16: theta.vel           (base angular velocity)
17: gantry.height_mm    (absolute lift height in mm)
```

This order is canonical and is enforced across the dataset, bridge, policy, and ROS2 trajectory controllers. **A swap of any two indices produces silent action mis-routing** — joint 5's command going to motor 7. This is the single highest-risk integration concern.

### Action Routing in the Bridge

- Dimensions 0-13 (arms + head) → ROS2 trajectory controllers
- Dimensions 14-16 (base velocities) → `/cmd_vel` topic, after limit enforcement
- Dimension 17 (lift height) → lift controller action, after range check

The bridge enforces these limits:

- Base velocities: max 0.3 m/s linear, max 1.0 rad/s angular (configurable)
- Lift height: clipped to 0-575mm range
- Arm joint positions: clipped to URDF-declared limits

---

## Co-Training Strategy

With 18D action space, the co-training mask profiles look like:

| Source dataset | Mask vector (18D) | Comment |
|---|---|---|
| Your apartment 18D mobile data | `[1]*18` | Full signal, no masking |
| Your apartment 14D arms-only data | `[1]*12 + [1]*2 + [0]*4` | Mask base+lift (4 dims) |
| Public SO-100/101 stationary bimanual | `[1]*12 + [1]*2 + [0]*4` | Mask base+lift; head varies by source |
| ALOHA-style stationary, no head | `[1]*12 + [0]*2 + [0]*4` | Mask head and base+lift |
| Single-arm stationary | `[1]*6 + [0]*6 + [0]*2 + [0]*4` | Use only left arm dims |
| YAM, DROID, Open-X (incompatible joints) | `[0]*18` | Use for vision/language only |

The loss function multiplies the per-dimension loss by the mask before reducing:

```python
per_dim_loss = criterion(pred_action, target_action)  # shape (B, T, 18) with reduction='none'
masked_loss = per_dim_loss * action_mask              # broadcast mask to match
loss = masked_loss.sum() / action_mask.sum().clamp(min=1)  # divide by unmasked count
```

The key correction over earlier drafts is the division by `mask.sum()` rather than `.mean()` — averaging over all elements including masked ones drags loss artificially low.

For the all-zeros mask case (incompatible-embodiment sources), action loss contributes zero gradient. Vision/language losses still flow normally if the policy architecture computes those separately (MolmoAct2 and π0 do; ACT does not). Pure imitation policies like ACT can't usefully consume cross-embodiment data even with masking.

### Data Mix Recommendation

A reasonable starting mix:

- 60% your apartment data (mostly arms-only motion, some whole-body)
- 30% public SO-100/101 with action masking on base+lift
- 10% visual diversity sources (ALOHA, etc.) with appropriate masks

Tune by checking validation performance on a held-out set of your own data. If validation performance is bad, your data is being drowned out — reduce the public mix.

---

## Implications for Other Subsystems

### Skill Executor

Skills don't carry action_mode metadata because there is no mode. They carry zone metadata and policy paths as before. The skill executor invokes any policy via the same bridge interface regardless of whether the underlying policy uses 4 or all 18 dimensions actively.

The BT leaf node is `InvokePolicy` (not `InvokeArmPolicy`):

```xml
<InvokePolicy policy_path="{policy_path}"
              task_description="pick up the clothes"
              timeout_s="30.0" />
```

No action_mode parameter. The bridge handles all 18 dimensions uniformly.

### Robot Class in LeRobot

Single robot class: `xlerobot_full`. The earlier-proposed split into `xlerobot_arms` and `xlerobot_full` is not needed. Action space is consistent across all policies.

State and action shapes are 18D; the joint name order matches the canonical order above.

### Zone Server

Zones don't need action_mode metadata. They still carry:

- Parking pose
- Workspace volume (for manipulation reachability checks)
- Lift height suggestion (passed to policy as part of initial state setup, not as a hard constraint)
- Per-zone policy assignments
- Lighting/object metadata

The zone server gains a `charging` zone type for the charger, but otherwise unchanged.

### Verification

Tests no longer differentiate action modes. The key joint-order verification test is now: send a known 18D pose through the bridge, verify it returns unchanged.

Whole-body skill performance is its own gate: the first whole-body skill (clothes pickup recommended) achieves acceptable success rate. The threshold is lower than arms-only-style skills because whole-body tasks are inherently harder, even with the same training pipeline.

---


## Risks and Open Issues

A few things to watch as this architecture is implemented:

**Risk 1: Whole-body policies over-use the base**. If training data has the base moving for any reason, the policy may learn to move the base unnecessarily on arms-only-style tasks. Mitigation: majority of training data should be arms-only-style (mostly-stationary base); monitor for unnecessary base motion in eval.

**Risk 2: Joint order drift across components**. The 18D joint order must be identical in dataset metadata, ROS2 bridge serialization, LeRobot robot class, trajectory controller, and URDF. Any drift produces silent action mis-routing. Hardcode the order in one place, import everywhere. Add a startup check that fails loudly if orders disagree.

**Risk 3: Nav2 fights to resume during policy execution**. If Nav2 wasn't fully cancelled before policy starts, it may try to issue commands that compete with the policy. Mitigation: explicit `cancelAllGoals` before policy invocation; verify with `/cmd_vel` topic monitor that only one publisher is active.

**Risk 4: Bridge limit enforcement is the new safety floor**. With Nav2 bypassed, hardware velocity limits and bridge limits are the only protection from the policy commanding unsafe velocities. Mitigation: bench-test limit enforcement before deploying on real robot; consider a `safety_monitor` node as additional layer.

**Risk 5: Co-training mix tuning**. Getting the right mix of own-data vs public-data vs masking is empirical. Plan for multiple training runs with different mixes. Track validation performance on your apartment data, not on the public datasets.

---

## Confirmation of Decisions

For traceability, the decisions captured here:

1. **18D action space, always** — confirmed
2. **Masking-based co-training** with mix of mobile and stationary data — confirmed
3. **Single `xlerobot_full` robot class** — confirmed
4. **Bridge bypasses Nav2's planner/costmap during policy execution** — confirmed
5. **Routes through wheel controllers directly**, with bridge enforcing velocity limits — confirmed
6. **Optional `safety_monitor` node** as additional layer — recommended but not required for v1
7. **Charger as optional known zone**, robot can start from any pose — confirmed
8. **Charger BT primitives added** but not in mandatory startup sequence — confirmed

These decisions form the basis for the rewrites of the other documents.