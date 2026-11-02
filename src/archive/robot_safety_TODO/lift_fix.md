# Lift Controller Fix

The lift servo (STS3215 + lead screw, ~575mm travel) drifts and stops short of commanded positions. Symptom: pure P controller stalls below a velocity floor near the target. This document captures the diagnosis and the three-zone controller fix.

> Apply this fix in Phase 2 (ROS2 Foundation). Until it works, lift positioning is unreliable and every downstream skill is shaky.

---

## The Four Issues

### 1. Stale Position in `apply_action()`

`_cached_height_mm` is set by `contribute_observation` and read by `apply_action`. Between calls, ~33ms passes during which the lift may have moved 10-15mm. The controller computes velocity from a stale position.

**Fix**: read fresh position via `_update_extended_ticks()` at the start of `apply_action`.

### 2. Velocity Deadband Near Target

Below roughly 150-250 raw ticks of commanded velocity, the STS3215 stalls (friction + gravity exceeds motor torque at low duty). A pure P controller produces tiny commands as it approaches target — and stalls.

**Fix**: enforce a minimum effective velocity (`v_min_effective`) when outside the position tolerance band. Below tolerance: zero. Within tolerance band but above target tolerance: floor at `v_min_effective`. Far from target: standard P term clamped.

### 3. Direction-Asymmetric Gravity

With `home_at_top=True`, gravity helps the lift descend but fights it ascending. The same velocity command produces different motion in each direction. The fix's `v_min_effective` may need direction-specific values.

### 4. Filter/Velocity Loop Mismatch

The position filter expects steady-state input but receives discrete velocity steps. Filter response creates apparent position lag that the controller misinterprets as position error.

**Fix**: handled implicitly by reading fresh position (Fix 1).

---

## The Three-Zone Controller

```python
def apply_action(self, target_height_mm: float) -> None:
    """Three-zone P controller for the lift axis.
    
    Zone A: Within tolerance      → command zero (already there)
    Zone B: Near target           → command v_min_effective (avoid stall)
    Zone C: Far from target       → command kp*err clamped to v_limit
    """
    # CRITICAL: fresh position read, not cached
    self._update_extended_ticks()
    current_mm = self._ticks_to_mm(self._extended_ticks)
    
    err_mm = target_height_mm - current_mm
    abs_err = abs(err_mm)
    direction = 1 if err_mm > 0 else -1  # +1 = up, -1 = down
    
    # Zone A: within tolerance, command zero
    if abs_err < self.tolerance_mm:
        self._command_velocity(0)
        return
    
    # Zone B: in deadband region, use velocity floor
    if abs_err < self.near_target_threshold_mm:
        # Direction-asymmetric v_min if configured
        if direction > 0:  # ascending (works against gravity with home_at_top=True)
            v_cmd = self.v_min_effective_up * direction
        else:  # descending
            v_cmd = self.v_min_effective_down * direction
    else:
        # Zone C: standard P term, clamped to velocity limit
        v_cmd = self.kp_vel * err_mm
        v_cmd = max(-self.v_limit, min(self.v_limit, v_cmd))
    
    # Apply direction sign correction for home_at_top configuration
    v_cmd = self.dir_sign * v_cmd
    
    self._command_velocity(int(v_cmd))
```

### Configuration

Add to `lift_params.yaml`:

```yaml
lift_axis:
  tolerance_mm: 2.0              # Zone A boundary
  near_target_threshold_mm: 15.0 # Zone B boundary
  v_min_effective_up: 250        # Raw ticks; calibrate per hardware
  v_min_effective_down: 200      # Lower because gravity helps
  kp_vel: 300                    # Don't increase this to fix stall — fix v_min instead
  v_limit: 800                   # Raw ticks max velocity
  dir_sign: -1                   # For home_at_top=True; +1 for home_at_bottom
  home_at_top: true
```

---

## Calibrating `v_min_effective`

This must be calibrated empirically on the actual hardware under actual load. Theoretical values do not work.

```python
# calibration script: deadband_calibration.py
# Run with the lift at midrange under typical load (both arms attached)

def find_v_min(direction: int) -> int:
    """Binary search for minimum velocity that produces consistent motion."""
    low, high = 50, 400
    while high - low > 5:
        mid = (low + high) // 2
        motion = test_velocity(direction * mid, duration_s=0.5)
        if motion < 1.0:  # mm threshold
            low = mid  # stalled, need more
        else:
            high = mid  # moved, try lower
    return high

v_min_up = find_v_min(direction=+1)
v_min_down = find_v_min(direction=-1)
print(f"v_min_effective_up: {v_min_up}, v_min_effective_down: {v_min_down}")
```

Calibration takes ~10 minutes. Re-run after major mechanical changes (different arm payload, lubrication).

---

## Why Not Increase `kp_vel`?

Tempting fix: increase the P gain so even small errors produce above-deadband commands. Two problems:
- Causes overshoot and oscillation on large errors
- Doesn't actually solve the deadband — it just masks it until friction changes

The three-zone controller addresses the real issue: a velocity command below stall threshold produces zero motion regardless of error magnitude.

## Why Not Add Integral Term?

PI control would integrate the position error and eventually overcome the deadband. Also tempting, also wrong:
- Integral wind-up during deadband stall causes large overshoot when motion finally starts
- Tuning PI is harder than the three-zone approach
- The three-zone controller is more deterministic and easier to debug

---

## Dual Command Sources

The lift controller receives commands from two sources after Phase 4:

1. **ROS2 action calls** during navigation/setup (e.g., `set_lift_height` action invoked by skill executor before policy starts)
2. **Bridge commands** during policy execution (policy outputs target lift height as dim 17 of its 18D action vector)

Both arrive at the same `apply_action()` method. The three-zone controller is mode-agnostic. The bridge enforces lift range clipping (0-575mm) before forwarding.

If the policy commands rapidly changing lift heights (jittery action chunks), the controller may oscillate between zones. Smooth action chunks before reaching the lift driver — either in the bridge (low-pass filter) or in LeRobot's trajectory replay. Test during Phase 4 deployment.

---

## Verification

After implementing the fix:

```python
# Test: command 5 different heights across the range
for target_mm in [100, 250, 400, 550, 50]:
    send_set_lift_height_action(target_mm)
    wait_for_completion()
    actual_mm = read_lift_height()
    error = abs(actual_mm - target_mm)
    print(f"Target {target_mm}: actual {actual_mm}, error {error}")
    assert error < 5, f"Lift error too high"
```

**Pass criterion**: every commanded height reached within 5mm. This is Verification Gate 2.4.

---

## Summary of Changes

Modified files in the LeRobot fork:

- `src/lerobot/robots/xlerobot_full/lift_axis.py` — three-zone controller, fresh position read
- `src/lerobot/robots/xlerobot_full/config_xlerobot_full.py` — new config fields (v_min_effective_up/down, near_target_threshold_mm, dir_sign)

ROS2 workspace additions:

- `robot_drivers/lift_driver/config/lift_params.yaml` — controller parameters
- `robot_drivers/lift_driver/scripts/deadband_calibration.py` — one-time calibration tool
