# Stage 3 Justification: GEM Integration → OB16

**Status**: NOT YET JUSTIFIED. This document exists as a placeholder.

Per the multi-stage plan, Stage 3 (GEM integration) must not start "speculatively." Before any hardware work or software integration, this document must record:

1. **The specific, measured SO-101 limitation** that GEM is meant to address
2. **Quantitative evidence** that SO-101 cannot meet the requirement
3. **Why GEM is expected to fix it** (reach, payload, DOF count)

**None of the above has been established yet.** The plan explicitly states this is a *targeted upgrade* once a concrete measured limitation is discovered in practice, not a default choice.

## When This Should Be Filled In

After Stage 1 real hardware testing is complete and at least one arm policy has been trained/deployed:

1. Attempt to execute tasks with the SO-101 arm (e.g., pick-and-place, manipulation)
2. Record any tasks that *reliably fail* due to SO-101's limitations (e.g. "task X fails when payload exceeds 400g", "task Y requires reach beyond SO-101's 800mm envelope")
3. Measure the SO-101's actual performance boundary
4. Fill in this document with quantitative data and the business case for GEM
5. Only then proceed to Stage 3 hardware/software work

## Template for Actual Justification (When Ready)

```
### Measured Limitation: [FILL IN]
- Task: [name]
- Failure mode: [what happened]
- Measurement: [quantitative limit, e.g. "payload > 400g", "reach > 800mm"]
- Evidence: [logs, video, or test results]

### Why GEM Addresses It
- GEM payload rating: [spec]
- GEM reach: [spec]
- Expected outcome: [how this fixes the measured failure]

### Risk / Trade-offs
- GEM field-readiness is less proven than SO-101 (per prior project analysis)
- Hardware changes required: [list from Step 3.1]
- Software complexity added: [estimate from Step 3.2]
- Mitigation: [how Stage 2's tactile sensing de-risks GEM arm manipulation]
```

## Current Status of GEM-Related Code

**Software already written** (in this codebase):
- `gem_follower/` and `bi_gem_follower/` robot classes (7-DOF arm config, mixed Feetech 2-7 + ODrive joint_1)
- `ODriveMotorsBus` driver implementation
- Tests pass (13/13 for both gem_follower and bi_gem_follower)

**Software NOT yet done**:
- VR teleop kinematics port (`make_gem_kinematics`, Step 3.2.2)
- 6→7 DOF schema audit and updates (Step 3.2.1)
- Platform renaming (Step 3.3)
- Cross-embodiment retargeting for SO-101 → GEM data (Step 3.2.7)

**Hardware NOT yet done**:
- 24V power architecture redesign (Step 3.1)
- ODrive / GDS68 bring-up and calibration testing (Step 3.1)
- Mechanical mount reinforcement for GEM's added weight (Step 3.1)
- eFlesh sensor retargeting for GEM gripper fingertip geometry (Step 3.2.6)

## Why This Placeholder Exists

This project has repeatedly concluded (per its own prior analysis) that GEM should be a *targeted* upgrade, not a default. The code exists because someone began implementation, but the decision framework (this justification) does not. This document ensures the decision is made based on measured data, not speculation, before committing resources to Stage 3's larger effort.

**Do not proceed to Stage 3 without filling this in.**
