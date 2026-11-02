"""Closed-loop ready-pose pre-positioning for OB15. Runs under the LeRobot python env.

Invoked by skill_executor_node._set_ready_pose AFTER the nav nodes have released the
servo buses (bridge ~/lerobot_mode true) -- never run this while sts3215_node or
head_feedback_node still hold ttyACM0/ttyACM1.

    python ready_pose_runner.py '<action json>' <lift_mm> <timeout_s>

action json: {"head_tilt.pos": -15.0, "left_arm_gripper.pos": 50.0, ...}
  body joints in degrees (use_degrees=True below), grippers 0-100 (always RANGE_0_100).

Why a loop: LiftAxis.apply_action is a single P-controller step (one Goal_Velocity
write per call). Calling send_action once and sleeping leaves the lift running
open-loop at that velocity -- it overshoots or hits a stop, and the multi-turn
position tracking isn't updated while it moves. Arm/head Goal_Position writes are
idempotent, so resending them each tick is harmless.

Exit codes: 0 = done, 2 = lift did not reach target before timeout, 1 = error.
"""

import json
import sys
import time

from lerobot.robots.ob15.config_ob15 import OB15Config
from lerobot.robots.utils import make_robot_from_config

LOOP_HZ = 20.0
MIN_SETTLE_S = 1.5  # let arm/head servos physically reach their Goal_Position


def main() -> int:
    action = json.loads(sys.argv[1])
    lift_mm = float(sys.argv[2])
    timeout_s = float(sys.argv[3])

    cfg = OB15Config()
    cfg.use_degrees = True  # .pos values are degrees here, not the -100..100 default
    # No cameras: not needed to move joints, and nav's realsense2_camera_node holds
    # the head D435i -- opening it here would fail or steal it mid-navigation.
    cfg.cameras = {}
    cfg.lift_axis.home_on_connect = True
    robot = make_robot_from_config(cfg)
    robot.connect()
    try:
        lift = robot.lift_axis
        use_lift = bool(lift_mm) and lift.enabled
        if use_lift:
            action[f"{lift.cfg.name}.height_mm"] = lift_mm
        for k in ("x.vel", "y.vel", "theta.vel"):
            action[k] = 0.0  # never drive the base from here

        t0 = time.monotonic()
        while True:
            robot.send_action(action)
            elapsed = time.monotonic() - t0
            lift_done = (not use_lift) or abs(lift._cached_height_mm - lift_mm) <= lift.cfg.on_target_mm
            if lift_done and elapsed >= MIN_SETTLE_S:
                print(f"ready pose reached in {elapsed:.1f}s", flush=True)
                return 0
            if elapsed >= timeout_s:
                print(
                    f"timeout: lift at {lift._cached_height_mm:.1f}mm, target {lift_mm:.1f}mm",
                    flush=True,
                )
                return 2
            time.sleep(1.0 / LOOP_HZ)
    finally:
        if robot.lift_axis.enabled:
            robot.lift_axis.stop()
        robot.disconnect()


if __name__ == "__main__":
    try:
        sys.exit(main())
    except Exception as exc:  # surface to skill_executor's log via stdout
        print(f"ready_pose_runner error: {exc}", flush=True)
        sys.exit(1)
