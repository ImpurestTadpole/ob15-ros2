# Policy Training: MolmoAct2 Integration + Co-Training Pipeline

This document covers two related concerns: getting MolmoAct2 into the LeRobot fork, and the co-training script improvements needed to mix your apartment data with public datasets effectively.

> **Prerequisites**: LeRobot fork installed, conda env active. Read `architecture.md` first — the 18D action space drives the masking strategy here.

---

## Part 1: Integrate MolmoAct2 Into the Fork

MolmoAct2 lives in Ai2's branch of LeRobot. Minimum integration:

```bash
# 1. Get Ai2's branch as a remote
cd ~/lerobot
git clone -b molmoact2-hf-inference https://github.com/allenai/lerobot ai2-lerobot
git remote add ai2 ~/ai2-lerobot
git fetch ai2

# 2. Branch and pull in the policy module
git checkout -b feature/molmoact2
git checkout ai2/molmoact2-hf-inference -- src/lerobot/policies/molmoact2/

# 3. Register in factory + async_inference (diff first to see required changes)
git diff ai2/molmoact2-hf-inference main -- \
    src/lerobot/policies/factory.py \
    src/lerobot/async_inference/constants.py
# Manually copy the molmoact2 registration entries into your fork's versions

# 4. Add MolmoAct2 deps to pyproject.toml
diff <(git show ai2/molmoact2-hf-inference:pyproject.toml) pyproject.toml
# Manually copy the molmoact2 optional-dependencies block

# 5. Reinstall and smoke test
uv pip install -e ".[async,molmoact2]"
python -c "from lerobot.policies.molmoact2 import MolmoAct2Policy; print('OK')"
```

If the smoke test passes, commit.

### 18D Fine-Tuning Caveat

MolmoAct2's pretrained weights (`allenai/MolmoAct2-SO100_101`) are arms-only — 14D action space. Fine-tuning to the 18D space used in this project requires one of:

1. **Action head replacement**: keep MolmoAct2 as a visual encoder, replace the action head with one that outputs 18 dimensions. Train the new head from scratch on your 18D data. Loses some pretrained action knowledge but is the simplest path.

2. **Action expert expansion**: add additional dimensions to the existing action expert for base+lift (4 new dims), initialized to zero. Freeze the original 14D action expert initially, train only the new dimensions, then optionally unfreeze for fine-tuning. Preserves pretrained knowledge.

Option 1 is recommended for first attempt. Option 2 is research-grade and only worth attempting after a working baseline.

---

## Part 2: Co-Training Script — What It Does Now

The `co_training_utils.py` script aligns datasets from different sources into a common LeRobot dataset format. Current capabilities:

- Joint name remapping (best-effort: matches by substring)
- Camera key remapping (head/left_wrist/right_wrist conventions)
- Temporal resampling (index-based, e.g., 100Hz → 30Hz)
- Aggregation via `aggregate_datasets()` computes shared mean/std for normalization
- Schema validation

What it doesn't do: action validity per source, per-source sample weighting, action masking for cross-embodiment data.

---

## Part 3: The Required Improvements (Prioritized)

### Priority 1: Action Masking with Per-Source Profiles

The 18D action space requires per-source mask vectors. Without them, datasets with garbage actions (incompatible joint names) pollute the action loss.

```python
# In align_single_dataset, add a mask_profile parameter
def align_single_dataset(
    source_repo_id: str,
    target_repo_id: str,
    mask_profile: str = "full",  # NEW
    **kwargs
):
    # Per-source mask profiles, all 18 dimensions
    # Order: 12 arm + 2 head + 3 base + 1 lift = 18
    masks = {
        "full":             [1]*12 + [1]*2 + [1]*3 + [1]*1,   # your 18D data
        "stationary_bi":    [1]*12 + [1]*2 + [0]*3 + [0]*1,   # SO-100/101 stationary
        "stationary_no_head": [1]*12 + [0]*2 + [0]*3 + [0]*1, # ALOHA-style
        "left_only":        [1]*6 + [0]*6 + [0]*2 + [0]*3 + [0]*1,
        "vision_only":      [0]*18,  # YAM, DROID, Open-X
    }
    active_mask = masks.get(mask_profile, masks["full"])
    
    # Per-frame, add the mask to the saved dataset
    new_frame["action_mask"] = torch.tensor(active_mask, dtype=torch.float32)
```

### Priority 2: Mask-Aware Loss Function

In policy training code:

```python
# In your training step
criterion = nn.MSELoss(reduction='none')  # CRITICAL: 'none', not default 'mean'

per_dim_loss = criterion(pred_action, target_action)
# Shape: (B, T, 18) where mask is (B, T, 18) or broadcastable

action_mask = batch["action_mask"]  # loaded from dataset
masked_loss = per_dim_loss * action_mask

# Divide by unmasked count, NOT total elements
loss = masked_loss.sum() / action_mask.sum().clamp(min=1)
```

**Common mistake**: using `.mean()` after multiplication. That averages over all positions including masked-out ones, dragging the loss artificially low. Must divide by `mask.sum()`.

### Priority 3: Per-Source Sample Weighting

`aggregate_datasets()` treats every sample equally. If you mix 200 of your episodes with 30,000 public episodes, your data is 0.7% of training samples.

```python
# In co-training config
sample_weights = {
    "your_apartment_18d":      0.6,   # 60% probability of sampling here
    "public_so101_stationary": 0.3,   # 30%
    "visual_diversity":        0.1,   # 10% (cross-embodiment via masking)
}

# Implement via WeightedRandomSampler in the dataloader
from torch.utils.data import WeightedRandomSampler
sampler = WeightedRandomSampler(
    weights=[sample_weights[s["source"]] for s in dataset],
    num_samples=len(dataset),
    replacement=True,
)
```

### Priority 4: Action/State Statistics Validation

When aggregating across mixed-source data, normalization stats can be garbage if one source uses degrees and another uses radians.

```python
def validate_action_stats(source_id, action_data):
    """Sanity check that action distribution is sensible."""
    action_array = np.array(action_data)
    
    # Joint angles should be in [-π, π]; warn if any > 10 (probably degrees)
    arm_dims = action_array[:, :12]
    if np.abs(arm_dims).max() > 10:
        print(f"WARNING: {source_id} arm actions exceed 10. Probably degrees, not radians.")
    
    # Base velocities should be in [-1, 1] m/s typically
    base_dims = action_array[:, 14:17]
    if np.abs(base_dims).max() > 2.0:
        print(f"WARNING: {source_id} base velocities exceed 2 m/s. Check units.")
    
    # Lift in mm should be in [0, 575]
    lift_dim = action_array[:, 17]
    if lift_dim.min() < -50 or lift_dim.max() > 700:
        print(f"WARNING: {source_id} lift values out of range. Check units.")
```

Run this on every source during alignment. Fail loudly on units mismatches.

### Priority 5: Camera Auto-Detection and Remapping

Public datasets use varying camera key names. Without remapping, your policy expects `head` and sees `camera_0`.

```python
CAMERA_NAME_PATTERNS = {
    "head": ["head", "external", "front", "camera_0", "scene"],
    "left_wrist": ["left_wrist", "wrist_left", "hand_left", "camera_1"],
    "right_wrist": ["right_wrist", "wrist_right", "hand_right", "camera_2"],
}

def detect_camera_mapping(source_features: dict) -> dict:
    """Best-effort match from source camera names to canonical names."""
    mapping = {}
    for canonical, patterns in CAMERA_NAME_PATTERNS.items():
        for source_key in source_features:
            if any(p in source_key.lower() for p in patterns):
                mapping[source_key] = canonical
                break
    return mapping
```

Then warn or fail if a canonical camera (head, left_wrist, right_wrist) wasn't matched in the source.

---

## Part 4: The Mask Profile Table (Canonical)

This is the authoritative table for which mask to apply to each source. The 18D vector order matches the canonical joint order from `architecture.md`:

```
Indices 0-5:   left_arm (shoulder_pan, shoulder_lift, elbow_flex, wrist_flex, wrist_roll, gripper)
Indices 6-11:  right_arm (same six)
Indices 12-13: head_pan, head_tilt
Indices 14-16: base x.vel, y.vel, theta.vel
Index 17:      gantry.height_mm
```

| Source dataset | Mask profile name | Mask vector | Reason |
|---|---|---|---|
| Your apartment 18D mobile data | `full` | `[1]*18` | Matched embodiment |
| Your apartment 14D arms-only data | `stationary_bi` | `[1]*12 + [1]*2 + [0]*4` | Base+lift static |
| Public SO-100/101 stationary bimanual | `stationary_bi` | `[1]*12 + [1]*2 + [0]*4` | Arms match, no base+lift |
| ALOHA-style stationary, no head | `stationary_no_head` | `[1]*12 + [0]*2 + [0]*4` | Arms match, no head, no base+lift |
| Single-arm stationary (left only) | `left_only` | `[1]*6 + [0]*6 + [0]*2 + [0]*4` | Only left arm matches |
| YAM, DROID, Open-X | `vision_only` | `[0]*18` | Joint mismatch; use vision/language only |

For `vision_only` (all-zero action mask): action loss contributes zero gradient. Vision/language losses still flow normally if the policy architecture computes them separately (MolmoAct2, π0). Pure imitation policies (ACT) can't usefully consume vision-only data — there's nothing for them to learn except the value functions.

---

## Part 5: Recommended Co-Training Mix

Starting point that has worked in similar projects:

- **60%** your apartment data (mix of 18D mobile and 14D arms-only, with appropriate masking)
- **30%** public SO-100/101 stationary, mask `stationary_bi`
- **10%** visual diversity sources (ALOHA, etc.), mask `stationary_no_head`

Tune by validation performance on a held-out set of **your own** data. If validation is bad, your data is being drowned out — reduce the public mix. If validation is too good but real-robot performance is bad, you're overfitting your data — increase public mix.

---

## Part 6: What NOT to Build

A few co-training improvements that sound good but aren't worth the time:

**Format auto-detection across dataset versions** (LeRobot v1 vs v2 vs v3): just convert sources to v3 once and move on. Auto-detection logic is brittle.

**Streaming mode for very large datasets**: only matters if you can't fit on disk. You can — disk is cheap.

**Active curation via quality scoring**: research-grade. Try fixed sample weights first; only attempt quality scoring if those plateau.

**Cross-embodiment action translation via IK**: doesn't work at small data scales. Just mask the actions and use vision-only.

**Episode filtering by heuristics**: blunt instrument. Manual review of bad episodes is better quality control.

---

## Part 7: Implementation Order

Build these in order; each unlocks the next:

1. **Action masking + mask-aware loss** (Priorities 1-2): enables safe inclusion of cross-embodiment data
2. **Sample weighting** (Priority 3): prevents your data from being drowned out
3. **Stats validation** (Priority 4): catches unit mismatches before they corrupt training
4. **Camera remapping** (Priority 5): enables more sources to contribute

Stop after these four. The "wishlist" of Tier 2-5 improvements from earlier conversations are optional and most aren't worth the effort at this scale.

---

## Verification

After applying these changes, run a sanity check:

```python
# Load aligned dataset
ds = LeRobotDataset("YourUser/co_training_test")

# Verify mask presence and validity
for episode in ds:
    assert "action_mask" in episode, "Missing mask"
    assert episode["action_mask"].shape == (18,), f"Wrong mask shape"
    assert episode["action"].shape == (18,), f"Wrong action shape"

# Verify stats are sensible
stats = ds.stats
print("Action mean (per dim):", stats["action"]["mean"])
print("Action std (per dim):", stats["action"]["std"])
# Std should be non-zero for dimensions where any source had motion
# Std near zero for dims that all sources masked → expected
```

**Pass criterion**: every sample has an 18-element action mask, action stats look sensible, no NaN values.
