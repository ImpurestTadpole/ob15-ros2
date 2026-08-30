# Mapping Stack Decision: Elevation/Voxel Obstacle Avoidance

Investigation for `PLAN_elevation_voxel_mapping.md`'s Step 1 (ROS2 Humble
compatibility check for `grid_map` + `elevation_mapping`), run 2026-07-19 in
a scratch workspace (`/tmp/.../mapping_ws`, not part of `ros2_ws`).

**Revision note**: an earlier version of this doc recommended Path C after a
*partial* investigation that stopped at a missing-apt-package error
(`ros-humble-filters` etc. needed sudo this session initially couldn't
provide). Once those packages were installed, the investigation was
completed for real and the conclusion changed. This version supersedes that
one — the full evidence below is what the decision is actually based on.

## Decision: Path A — full grid_map + elevation_mapping stack

## What was built, and how

All builds used `colcon build` against the real `/opt/ros/humble` install on
this machine, in a scratch workspace, not assumed or simulated.

### `grid_map` (ANYbotics)

- First attempt: `ros2` branch (HEAD `7ae24725`, 2025-09-14). **Failed** —
  `grid_map_cv` includes `cv_bridge/cv_bridge.hpp`, but Humble's `cv_bridge`
  (3.2.1) only ships the older `cv_bridge/cv_bridge.h`; the `.hpp` API is
  from a later ROS2 distro. This confirms the plan's warning that the `ros2`
  branch's Humble-compatibility couldn't be assumed — it currently isn't
  Humble-compatible.
- Second attempt: `humble` branch (HEAD `d9dbb58f`) — a distro-specific
  branch that exists upstream but the plan didn't know about. **Built clean
  end-to-end**: all 15 packages including `grid_map_costmap_2d` (the Nav2
  bridging piece needed for Step 2a.4), only after installing
  `ros-humble-filters`, `ros-humble-octomap-server`,
  `ros-humble-octomap-rviz-plugins` via apt (one-time, already done on the
  real machine as of this doc).

### `elevation_mapping` (community ROS2 fork, `Muhammad540/elevation_mapping`)

- Fork confirmed to still exist; last commit 2024-12-13 (~19 months stale as
  of this writing). Its README points at `grid_map`'s `humble` branch
  (consistent with the finding above) and at `kindr_ros` on the
  **`galactic`** branch of a personal fork (`SivertHavso/kindr_ros`) — that
  fork now also has a `ros2` branch that post-dates the README, so the
  instructions are slightly stale, but not wrong (galactic branch still
  works too; `ros2` branch was used here as the more appropriate choice for
  a Humble build over a Galactic one).
- Additional undocumented dependency discovered by trying to build: `kindr`
  itself (the ANYbotics math library `kindr_ros` wraps) has **no rosdep key
  and no apt package** — `rosdep resolve kindr` fails outright, and
  `elevation_mapping`'s own `package.xml` and the fork's README don't flag
  this as a manual step. Had to clone `ANYbotics/kindr` from source
  separately. Anyone following the plan/fork docs literally would hit this
  as an unexplained rosdep failure.
- Build order: `kindr` → `kindr_ros` → `elevation_mapping`, all from source
  in the same workspace as the `grid_map` (`humble` branch) build above.
  - `kindr`: built clean.
  - `kindr_ros`: **its own test suite fails to compile** (`test/*.cpp`
    can't find `kindr/Core` etc. — an include-path bug in its test
    CMakeLists, not related to grid_map/Humble compatibility). Building
    with `-DBUILD_TESTING=OFF` avoids this entirely; the actual library
    target builds and installs fine, and this is what downstream packages
    (`elevation_mapping`) actually link against. Flagging this as a known,
    working-around-it wrinkle, not a blocker.
  - `elevation_mapping`: **built clean** with `-DBUILD_TESTING=OFF` —
    produced the real node binary (`build/elevation_mapping/elevation_mapping`),
    plus `listener` and `get_grid_map_client` executables. Only warnings:
    a `CMP0074`/`PCL_ROOT` CMake dev-warning, and a deprecated
    `tf2_geometry_msgs/tf2_geometry_msgs.h` include (should eventually move
    to the `.hpp` header, same family of issue as the `grid_map_cv` one
    above, but this one is only a compiler `#warning`, not a hard failure).
  - **Packaging gap in the fork**: the built `elevation_mapping` node binary
    is not copied to `install/elevation_mapping/lib/` by its `CMakeLists.txt`
    (`install(TARGETS ...)` doesn't cover the main node target, only some
    others). It exists in `build/elevation_mapping/elevation_mapping` but
    `ros2 run elevation_mapping elevation_mapping` will not find it as
    installed. This needs a one-line `CMakeLists.txt` fix (add the main
    target to the `install(TARGETS ...)` call) before it's actually
    launchable — not attempted here since Step 1 is investigation-only, but
    flagging it precisely so Step 2a doesn't waste time rediscovering it.

## Why Path A, reversing the earlier Path C call

- The actual blocking factor in the original Path C write-up wasn't a real
  incompatibility — it was one apt-permission issue in this session. Once
  cleared, the full stack builds with no source changes to `grid_map` or
  `elevation_mapping` themselves (only a CMakeLists fix needed on the
  install-rule packaging gap noted above, and `-DBUILD_TESTING=OFF` to dodge
  the unrelated `kindr_ros` test-suite bug).
- `elevation_mapping`'s pose-uncertainty-aware fusion — the actual capability
  Path B/C give up — is available and working at the build level. Given it
  builds clean, there's no reason to accept Path C's reduced capability
  (single-layer voxel occupancy, no elevation-specific drift compensation)
  when the fuller capability compiles today with a maintained-enough
  dependency chain.
- Staleness risk still applies going forward (19-month-old fork, no CI, no
  upstream to pull fixes from) — this is a real, ongoing maintenance cost
  this project is choosing to accept, not a risk that's been eliminated. If
  a future OS/toolchain upgrade breaks it, there's no upstream fix path;
  whoever maintains this will need to patch the fork directly.

## What Path A still requires before Step 2a proceeds

1. Fix `elevation_mapping`'s `CMakeLists.txt` to install the main node
   executable (add it to an `install(TARGETS ...)` block) — currently only
   builds, doesn't install.
2. Vendor `kindr`, `kindr_ros` (ros2 branch), `elevation_mapping` (this
   fork) into `ros2_ws/src` (or a `.repos` file, matching whatever
   third-party dependency convention this project already uses — see
   `robot_ws/third_party/` for the existing pattern of vendoring forks as
   git submodules) alongside `grid_map`'s `humble` branch specifically —
   not `ros2`, which does not build on Humble as of this writing.
3. Everything else in Step 2a.2-2a.4 of the plan (point cloud topic name,
   TF tree wiring, resolution tuning, sensor extrinsics from URDF, the
   elevation_bridge_node.py conversion) — none of that was started here;
   this pass only established that the dependency chain compiles.

## What was explicitly NOT done in this pass

- No `rviz2` verification (Step 2a.3) — that needs the real robot's point
  cloud stream and TF tree, not just a clean build.
- No `elevation_bridge_node.py` — needs the real RTAB-Map topic name first
  (per the plan's own instruction not to assume `/rtabmap/cloud_map`).
- Scratch workspace was not merged into `ros2_ws` — this was a build-only
  investigation. Vendoring the three dependency repos into the real
  workspace is the next concrete step if Path A is confirmed as the
  direction to take.
