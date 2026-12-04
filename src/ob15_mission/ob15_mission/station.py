"""Station docking without tags: the station file and the (pure) approach planner (no ROS).

A *station* is a table the policy was recorded at. ``teach_station`` saves, with the robot placed by hand at
the exact recording pose, a shape signature (see shape_match.py) and a second one at the predock pose
~0.7 m straight back. The ``station`` dock backend then drives predock -> target by shape matching alone:
no SLAM map, no tags.

~/ob15_missions/stations.yaml::

    stations:
      - name: packing
        region: packing_zone               # zone name (informational / for the nav stack)
        predock:                           # where nav2 should leave the robot: map pose 0.6-0.8 m out
          waypoint: packing_predock        # a name in waypoints.yaml, or x / y / yaw_deg below
          x: 1.25
          y: -0.40
          yaw_deg: 90.0
          frame_id: map
        predock_offset: {x: -0.70, y: 0.0, yaw_deg: 0.0}   # predock pose in the TARGET frame
        target: {x: 0.0, y: 0.0, yaw_deg: 0.0, taught: true}  # the taught pose is the origin of its own frame
        signature: stations/packing.npz
        predock_signature: stations/packing_predock.npz
        tolerance: {xy_m: 0.02, yaw_deg: 2.0}
        policy_profile: blockpass
        checks: {see_table_at_predock: true, table_z_m: 0.742}
        taught: {time: ..., frames: 30, ...}

Planner: ``StationPlanner.step(obs) -> Action`` is a pure state machine. The caller (mission_node.run_station)
feeds it odometry, localization fixes, sensor age and the stop-rule verdicts, and publishes its (v, w).
Rules (all enforced here): forward + turn-in-place only (no strafe); a lateral error is only corrected from
>= 0.5 m out (turn -> short drive -> turn back -> re-localise, at most 2 tries); the target is the FIXED taught
pose; the total distance driven never exceeds the first measured distance + 5 cm; speed <= 0.05 m/s dropping to
0.02 within 0.15 m; yaw rate <= 0.15 rad/s; a stale cloud pauses (fail after 3 s); localisation unreliable
for > 1 s fails; any stop rule fails; nothing is ever guessed.
"""

from __future__ import annotations

import math
import os
import tempfile
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Mapping

import yaml

import numpy as np

from ob15_mission.shape_match import (Fix, Pose, ShapeConfig, Signature, compose, consistent, inverse, localize,
                                      sweep_clearance, turn_clearance, unexpected_in_envelope, unexpected_lidar_ahead, wrap)

DEFAULT_FILE = os.path.expanduser("~/ob15_missions/stations.yaml")


# ── station file ──────────────────────────────────────────────────────────────
class StationError(ValueError):
    def __init__(self, reason: str, message: str):
        super().__init__(message)
        self.reason = reason


@dataclass
class Station:
    name: str
    region: str = ""
    predock: dict[str, Any] = field(default_factory=dict)          # waypoint name and/or map pose
    predock_offset: Pose = (-0.70, 0.0, 0.0)                       # predock pose in the target frame
    tol_xy_m: float = 0.02
    tol_yaw_deg: float = 2.0
    policy_profile: str = ""
    checks: dict[str, Any] = field(default_factory=dict)
    signature: str = ""
    predock_signature: str = ""
    taught: dict[str, Any] = field(default_factory=dict)
    predock_taught: dict[str, Any] = field(default_factory=dict)  # when the predock signature + offset were taught (compare with taught["time"])
    head: dict[str, Any] = field(default_factory=dict)             # head_pan/tilt_joint (rad) and gantry_axis when the target signature was taught
    predock_head: dict[str, Any] = field(default_factory=dict)     # the same for the predock signature
    target_map: dict[str, Any] = field(default_factory=dict)       # the target pose in the map (x, y, yaw_deg, map_id, source), written with the signature
    base_dir: Path = Path(".")

    def sig_path(self, predock: bool = False) -> Path:
        rel = self.predock_signature if predock else self.signature
        if not rel:
            raise StationError("no_signature", f"station {self.name!r} has no {'predock ' if predock else ''}signature; "
                               f"run teach_station {self.name}{' --predock' if predock else ''}")
        p = Path(rel).expanduser()
        return p if p.is_absolute() else self.base_dir / p

    def load_signature(self, predock: bool = False) -> Signature:
        p = self.sig_path(predock)
        if not p.exists():
            raise StationError("no_signature", f"signature file {p} is missing")
        return Signature.load(p)


def _pose_yaw(d: Mapping[str, Any]) -> float:
    if "yaw" in d:
        return float(d["yaw"])
    return math.radians(float(d.get("yaw_deg", 0.0)))


def parse_stations(data: Mapping[str, Any] | None, base_dir: Path = Path(".")) -> dict[str, Station]:
    out: dict[str, Station] = {}
    for e in (data or {}).get("stations") or []:
        name = str(e.get("name", "")).strip()
        if not name:
            continue
        off = e.get("predock_offset") or {}
        tol = e.get("tolerance") or {}
        pre = dict(e.get("predock") or {})
        offset = (float(off.get("x", -0.70)), float(off.get("y", 0.0)), _pose_yaw(off))
        if not all(math.isfinite(v) for v in offset):
            raise StationError("rejected", f"station {name!r}: predock_offset is not finite")
        out[name] = Station(
            name=name, region=str(e.get("region", "") or ""), predock=pre, predock_offset=offset,
            tol_xy_m=float(tol.get("xy_m", 0.02)), tol_yaw_deg=float(tol.get("yaw_deg", 2.0)),
            policy_profile=str(e.get("policy_profile", "") or ""), checks=dict(e.get("checks") or {}),
            signature=str(e.get("signature", "") or ""), predock_signature=str(e.get("predock_signature", "") or ""),
            taught=dict(e.get("taught") or {}), target_map=dict(e.get("target_map") or {}),
            head=dict(e.get("head") or {}), predock_head=dict(e.get("predock_head") or {}),
            predock_taught=dict(e.get("predock_taught") or {}), base_dir=base_dir)
    return out


def predock_older_than_target(st: "Station") -> tuple[bool, str]:
    """The predock offset (and signature) link the two signatures: when the target was re-taught AFTER them, the offset is stale by however
    much the hand placement differed. (stale, why). Stations taught before the times were recorded are not judged."""
    if not st.predock_signature:
        return False, ""
    fmt = "%Y-%m-%d %H:%M:%S"
    try:
        t_target = time.mktime(time.strptime(str(st.taught.get("time", "")), fmt))
    except (ValueError, OverflowError):
        return False, ""
    try:
        t_pre = time.mktime(time.strptime(str(st.predock_taught.get("time", "")), fmt))
    except (ValueError, OverflowError):
        return True, (f"the predock was taught before the target was re-taught ({st.taught.get('time')}); its offset to the target is stale: "
                      f"teach_station {st.name} --predock")
    if t_pre < t_target:
        return True, (f"the predock was taught {st.predock_taught.get('time')}, before the target ({st.taught.get('time')}): its offset "
                      f"to the target is stale: teach_station {st.name} --predock")
    return False, ""


def load_stations(path: str | Path = DEFAULT_FILE) -> dict[str, Station]:
    p = Path(path).expanduser()
    if not p.exists():
        return {}
    return parse_stations(yaml.safe_load(p.read_text(encoding="utf-8")), p.parent)


def resolve_station(name: str, path: str | Path = DEFAULT_FILE) -> Station:
    st = load_stations(path)
    if name not in st:
        raise StationError("rejected", f"unknown station {name!r}; known: {', '.join(sorted(st)) or '(none taught)'}")
    return st[name]


def upsert_station(path: str | Path, name: str, **fields: Any) -> dict[str, Any]:
    """Create the station entry, or merge `fields` (top-level keys of the YAML entry) into it, keeping everything else
    in the file. Atomic write. Returns the entry."""
    p = Path(path).expanduser()
    data: dict[str, Any] = {}
    if p.exists():
        data = yaml.safe_load(p.read_text(encoding="utf-8")) or {}
    entries = [dict(e) for e in (data.get("stations") or [])]
    cur = next((e for e in entries if str(e.get("name")) == name), None)
    if cur is None:
        cur = {"name": name}
        entries.append(cur)
    cur.update({k: v for k, v in fields.items() if v is not None})
    data["stations"] = entries
    p.parent.mkdir(parents=True, exist_ok=True)
    fd, tmp = tempfile.mkstemp(dir=str(p.parent), suffix=".yaml")
    with os.fdopen(fd, "w") as fh:
        yaml.safe_dump(data, fh, sort_keys=False)
    os.replace(tmp, p)
    return cur


# ── planner ───────────────────────────────────────────────────────────────────
@dataclass(frozen=True)
class StationConfig:
    # motion limits (spec)
    speed: float = 0.05
    min_speed: float = 0.02
    slow_zone_m: float = 0.15
    max_yaw_rate: float = 0.15
    min_turn_rate: float = 0.06
    heading_gain: float = 1.5
    turn_tol_deg: float = 1.0
    turn_big_deg: float = 3.0           # (legacy) turns larger than this need the whole 0.46 m circle empty
    turn_exact_deg: float = 10.0        # turns up to this are checked against the swept footprint area only (sweep_clearance)
    turn_sweep_margin_deg: float = 1.0  # ... and need this much clear beyond the turn
    # heading hold while driving (leg, approach): the kiwi base couples vy into yaw, and tiny wz commands sit below the wheel deadband,
    # so a plain P loop lets the heading drift to 5 deg. A stronger P plus an integral term pushes through the deadband.
    hold_kp: float = 3.0
    hold_ki: float = 0.6                # 1/s^2
    hold_i_max: float = 0.06            # rad/s, the integral's authority
    strafe_yaw_ff: float = 0.0          # rad/s of wz added per m/s of vy (measure the coupling on the robot; 0 = off)
    # target
    tol_xy_m: float = 0.02
    tol_yaw_deg: float = 2.0
    stop_margin_m: float = 0.004        # stop this short of the target (command latency)
    lat_ok_m: float = 0.015             # start the straight drive only inside this lateral error ...
    yaw_ok_deg: float = 1.5             # ... and this heading error
    lat_abort_m: float = 0.035          # during the straight drive: more than this off the line -> stop, re-decide
    drive_yaw_abort_deg: float = 4.0
    # lateral correction: turn -> short drive -> turn back
    min_out_for_lateral_m: float = 0.40     # was 0.5: the predock pose is 0.7 m out but Nav2 may stop 0.35-0.5 m out
    leg_max_deg: float = 25.0               # was 15: a steeper leg fixes the same lateral error in a shorter drive
    leg_min_m: float = 0.12
    rem_after_leg_min_m: float = 0.15       # was 0.25: still >= 0.15 m of straight line after turning back (edge is ~0.4 m further)
    # small strafing while driving forward (replaces the turn/leg/turn for errors up to strafe_cap_m): a gentle diagonal, never a sideways slide
    strafe_gain: float = 0.8                # 1/s: vy = -gain * y  (target frame), clamped to strafe_max_mps
    strafe_max_mps: float = 0.02
    strafe_cap_m: float = 0.10              # total lateral strafe allowed per dock (commanded, summed over re-approaches)
    strafe_min_rem_m: float = 0.10          # no strafing closer than this to the target: only yaw and forward there
    strafe_deadband_m: float = 0.004
    strafe_widen_m: float = 0.05            # lidar corridor widening on the strafe side (the node uses it)
    strafe_reserve_factor: float = 1.3      # forward distance needed to converge is padded by this
    # close to the table the fit slides (the edge leaves the camera's view and goes under the arms): on the robot, 3.7 cm of real advance read as
    # x stuck at -0.13 m and +4 deg of yaw while the odometry yaw was flat, which aborted the approach and ordered a turn in place against the
    # table. Inside freeze_m the target is FROZEN in odom (from the last consistent fix) and the rest is dead-reckoned; fixes there are advisory.
    freeze_m: float = 0.18
    freeze_turn_deg: float = 2.0            # inside the freeze distance, a turn in place only for an odom-propagated heading error above this
    closeup_hard_xy_m: float = 0.06         # an advisory fix this far from the odom prediction is a localisation failure ...
    closeup_hard_yaw_deg: float = 8.0       # ... (the soft 3 cm / 3 deg disagreements are only logged)
    # close-up evidence (2026-12-04, a dock reported "docked within (-1,-1) mm" by odometry 10 cm short of the table): the odometry over-counts when a wheel
    # slips or the mains cable pulls, and the fit inside freeze_m is only advisory. Consistent evidence is no longer ignored:
    #  * CORRECTION: closeup_corr_n consecutive reliable matches that all read the robot SHORT of where odometry says (same sign, median >= closeup_corr_min_m, spread
    #    <= closeup_corr_spread_m) move the frozen target by that median, i.e. drive that much further. Only in that direction: a match that says "already
    #    past it" is the known sliding-fit artefact (test_closeup_fixes_that_slide...). Bounded by the travel cap and by closeup_hard_xy_m in total.
    #  * STALL: odometry advanced stall_advance_m while stall_n+ matches moved less than stall_match_move_m -> stop, "wheel_slip" (never retried).
    #  * VERDICT: "docked" needs the median of the last final_verify_n matches (propagated by odometry, at most final_verify_age_s old) within
    #    tol_xy_m + final_verify_extra_m; otherwise the base re-approaches once on the match position, then fails.
    closeup_corr_min_m: float = 0.015
    closeup_corr_n: int = 3
    closeup_corr_spread_m: float = 0.010
    stall_advance_m: float = 0.02
    stall_match_move_m: float = 0.005
    stall_n: int = 3
    final_verify_n: int = 3
    final_verify_extra_m: float = 0.010
    final_verify_age_s: float = 4.0
    # signature handover: the predock signature localises from far_m out, the target signature closer in. The offset that links the two is
    # taught by hand and can be stale by a few cm: the robot STOPS at the handover, settles, and re-anchors the target from a stationary
    # consensus with the target signature (no jump rule against the predock prediction). A re-anchor bigger than this fails.
    far_m: float = 0.40
    handover_max_xy_m: float = 0.06
    handover_max_yaw_deg: float = 4.0
    # seed fallback: when the seeded first fixes are refused ONLY for the gate and agree with each other, the map seed is wrong (the saved map
    # may hardly contain the table): re-acquire unseeded (wide search, the acquisition gate), once per attempt, with every reliability rule kept
    max_seed_fallbacks: int = 1
    # first fix seeded from the map pose (AMCL): search only a tight window around where the map says the robot is
    seed_gate_along_m: float = 0.10
    seed_gate_across_m: float = 0.10
    seed_gate_yaw_deg: float = 8.0
    max_corrections: int = 2            # lateral turn/drive/turn tries
    max_turn_fixes: int = 2             # heading-only turns in place
    lat_tolerable_m: float = 0.016      # when a lateral error can no longer be corrected, this much is still driven
    yaw_tolerable_deg: float = 1.8
    max_reapproach: int = 1
    # start / caps
    # first acquisition (robot stopped by Nav2, not by hand): a wider capture along the approach and in heading than the
    # +-25 cm circle / +-15 deg of moving fixes. NOT wider across: on synthetic data a fit 26 cm off sideways scored as well
    # as the true one (see test_lateral_position_is_not_observable_far_out)
    acq_gate_along_m: float = 0.50          # the distance to the table is well observed (edge, legs): accept 0.5 m error
    acq_gate_across_m: float = 0.25         # the lateral position is NOT (a fit slides along a flat edge): keep the tight gate
    acq_gate_yaw_deg: float = 30.0          # heading is well observed
    start_min_m: float = 0.25
    start_max_m: float = 1.2
    cap_extra_m: float = 0.05
    timeout_s: float = 120.0
    # sensing
    max_cloud_age_s: float = 0.8
    no_sensor_fail_s: float = 3.0
    bad_fix_fail_s: float = 1.0
    settle_s: float = 1.0
    acq_n: int = 3                      # stationary phases: this many mutually consistent fixes are averaged (median)
    acq_window_s: float = 4.0           # ... within this long, else fail
    shape: ShapeConfig = field(default_factory=ShapeConfig)


def approach_speed(rem: float, cfg: StationConfig) -> float:
    if rem <= 0.0:
        return 0.0
    if rem >= cfg.slow_zone_m:
        return cfg.speed
    return max(cfg.min_speed, cfg.speed * rem / cfg.slow_zone_m)


@dataclass
class FixObs:
    """A localisation result with the odometry pose at the moment of the sensor data."""
    fix: Fix
    odom: Pose
    t: float                        # monotonic time it was received
    view: dict | None = None        # table-height check made with the same cloud (view_check.table_view_check)


@dataclass
class Obs:
    t: float                        # monotonic now
    odom: Pose                      # base_link in the odom frame now
    fix: FixObs | None = None       # a NEW fix since the last step, else None
    cloud_age_s: float = 0.0
    lidar_stop: str = ""            # non-empty: a lidar return not in the signature is in the base corridor
    camera_stop: str = ""           # non-empty: a depth point not in the expected occupancy is in the envelope
    turn_clear_strict: bool = True      # the 0.46 m circle is empty
    turn_clear_expected: bool = True    # ... or holds only things in the signature
    sweep_ccw_deg: float = 180.0        # how far the footprint can turn counter-clockwise / clockwise before it sweeps an obstacle
    sweep_cw_deg: float = 180.0


@dataclass
class Action:
    v: float = 0.0
    w: float = 0.0
    phase: str = ""
    done: bool = False
    ok: bool = False
    reason: str = ""
    message: str = ""
    data: dict[str, Any] = field(default_factory=dict)
    vy: float = 0.0                 # body-frame sideways speed: nonzero only together with v > 0 (small strafe while approaching)


class StationPlanner:
    """Pure state machine: feed `step` the latest observation, publish the (v, w) it returns until `done`."""

    def __init__(self, cfg: StationConfig = StationConfig(), now: float = 0.0) -> None:
        self.cfg = cfg
        self.t0 = now
        self.phase = "acquire"
        self.target_in_odom: Pose | None = None      # the FIXED taught pose in the odom frame (refreshed by fixes only)
        self.rel: Pose | None = None                 # robot in the target frame now (odom-propagated)
        self.d0: float | None = None                 # first measured distance to the target
        self.cap: float | None = None                # hard cap on the distance driven
        self.path = 0.0
        self.start_odom: Pose | None = None          # odom pose when d0 was measured
        self.axis: float | None = None               # docking-line heading (target x axis) in odom at that moment
        self.legs_total = 0.0                        # planned lateral-correction leg lengths
        self.corrections = 0
        self.turn_fixes = 0
        self.reapproach = 0
        self.bad_since: float | None = None
        self.bad_reason = ""
        self.stale_since: float | None = None
        self.last_odom: Pose | None = None
        self.last_fix_t: float | None = None
        self.fresh_after = 0.0
        self.goal_heading: float | None = None       # odom-frame heading goal while turning / driving
        self.turn_size = 0.0
        self.leg_len = 0.0
        self.leg_start: Pose | None = None
        self.after_turn = "wait_fix"
        self.final = False
        self.fixes_used = 0
        self.fixes_rejected = 0
        self.plan_note = ""
        self.buf: list[tuple[Pose, Pose, float]] = []     # (target-in-odom, robot-in-target, t) of recent fixes
        self.stat_start = now
        self.fix_log: list[dict[str, Any]] = []       # every localisation result with the verdict (for the post-mortem)
        self.strafe_used = 0.0                       # lateral distance commanded so far (summed |vy| dt)
        self.strafe_on = False
        self.strafe_y0 = 0.0
        self.strafe_side = 0                         # sign of the last vy command (+1 left): the node widens the lidar corridor there
        self._t_prev: float | None = None
        self.seed_rel: Pose | None = None            # the map seed the first fixes were taken around (set by the node; for the log)
        self.seed_distrusted = False                 # the fallback fired: first fixes are unseeded from now on
        self.seed_fallbacks = 0
        self.seed_fallback: dict[str, Any] | None = None
        self._gate_buf: list[tuple[Pose, Pose]] = []     # (target-in-odom, pose) of consecutive gate-only refusals of seeded fixes
        self._gate_consensus: Pose | None = None
        self.handover_done = False                   # the target signature has anchored the target (or the dock started inside far_m)
        self.handover: dict[str, Any] | None = None  # the re-anchor: rem before/after, jump (target frame) -> data + fix_log
        self._rel_before_handover: Pose | None = None
        self.frozen = False                          # inside freeze_m: target fixed in odom, fixes advisory only
        self.closeup: dict[str, Any] = {"n": 0, "max_xy_m": 0.0, "max_yaw_deg": 0.0}
        self.closeup_fail = ""
        self.matches: list[tuple[float, Pose, Pose]] = []       # (t, odom at the fix, match pose in the target frame) of the last reliable matches
        self.gaps: list[float] = []                              # close-up matches minus the odometry prediction along x (consecutive reliable ones)
        self.corrected_m = 0.0                                   # total close-up correction applied (signed: negative = drove further)
        self.closeup_events: list[dict[str, Any]] = []
        self.slip_win: list[tuple[float, float]] = []            # (odometry advance, match x) of the matches while approaching
        self.stall_fail = ""
        self.verdict: dict[str, Any] | None = None
        self.hold_i = 0.0                            # integral of the heading hold (reset when a driving phase starts)
        self.psi_max = 0.0                           # largest |heading error| seen while driving (deg), for the post-mortem
        self.dt = 0.05

    # -- helpers ---------------------------------------------------------------
    @property
    def use_target(self) -> bool:
        """True from the signature handover on: localise against the TARGET signature whatever the distance says."""
        return self.handover_done or self.phase == "handover"

    def _fail(self, reason: str, message: str, **data: Any) -> Action:
        self.phase = "failed"
        return Action(phase="failed", done=True, ok=False, reason=reason, message=message, data=self._data(data))

    def _data(self, extra: Mapping[str, Any] | None = None) -> dict[str, Any]:
        d: dict[str, Any] = {"d0_m": self.d0, "cap_m": self.cap, "path_m": round(self.path, 4),
                             "advance_m": round(self.advance(), 4),
                             "corrections": self.corrections, "turn_fixes": self.turn_fixes, "reapproach": self.reapproach,
                             "strafe_m": round(self.strafe_used, 4), "psi_max_deg": round(self.psi_max, 2),
                             "frozen": self.frozen, "closeup": {k: (round(v, 4) if isinstance(v, float) else v) for k, v in self.closeup.items()},
                             "handover": self.handover, "handover_done": self.handover_done,
                             "closeup_correction": {"total_m": round(self.corrected_m, 4), "events": self.closeup_events}, "verdict": self.verdict,
                             "seed_fallback": self.seed_fallback, "seed_fallbacks": self.seed_fallbacks,
                             "fixes_used": self.fixes_used, "fixes_rejected": self.fixes_rejected,
                             "rel": None if self.rel is None else tuple(round(v, 4) for v in self.rel),
                             "plan": self.plan_note}
        d.update(extra or {})
        return d

    def _hold(self, phase: str | None = None) -> Action:
        return Action(0.0, 0.0, phase or self.phase, data=self._data())

    def _turn_cmd(self, odom: Pose) -> tuple[float, float]:
        err = wrap(self.goal_heading - odom[2])
        if abs(err) < math.radians(self.cfg.turn_tol_deg):
            return 0.0, 0.0
        w = math.copysign(max(self.cfg.min_turn_rate, min(self.cfg.max_yaw_rate, abs(err) * self.cfg.heading_gain)), err)
        return 0.0, w

    def _hold_heading(self, odom: Pose, vy: float = 0.0) -> float:
        """wz that holds goal_heading while driving: P + a small integral (breaks through the wheel deadband) + feed-forward for vy."""
        cfg = self.cfg
        err = wrap(self.goal_heading - odom[2])
        self.psi_max = max(self.psi_max, abs(math.degrees(err)))
        self.hold_i = max(-cfg.hold_i_max, min(cfg.hold_i_max, self.hold_i + cfg.hold_ki * err * self.dt))
        w = cfg.hold_kp * err + self.hold_i + cfg.strafe_yaw_ff * vy
        return max(-cfg.max_yaw_rate, min(cfg.max_yaw_rate, w))

    def advance(self) -> float:
        """Distance moved along the docking line since d0 was measured (odometry)."""
        if self.start_odom is None or self.axis is None or self.last_odom is None:
            return self.path
        dx, dy = self.last_odom[0] - self.start_odom[0], self.last_odom[1] - self.start_odom[1]
        return dx * math.cos(self.axis) + dy * math.sin(self.axis)

    # -- main ----------------------------------------------------------------------
    def step(self, o: Obs) -> Action:
        cfg = self.cfg
        if self.phase in ("done", "failed"):
            return Action(phase=self.phase, done=True, ok=self.phase == "done", data=self._data())
        if o.t - self.t0 > cfg.timeout_s:
            return self._fail("timeout", f"station docking took longer than {cfg.timeout_s:.0f} s")
        # odometry path length (driving phases only)
        if self.last_odom is not None and self.phase in ("leg", "approach"):
            self.path += math.hypot(o.odom[0] - self.last_odom[0], o.odom[1] - self.last_odom[1])
        self.last_odom = o.odom
        self.dt = 0.05 if self._t_prev is None else min(0.25, max(0.0, o.t - self._t_prev))
        self._t_prev = o.t
        self.strafe_side = 0

        # sensor staleness: pause, fail after no_sensor_fail_s
        if o.cloud_age_s > cfg.max_cloud_age_s:
            if self.stale_since is None:
                self.stale_since = o.t
            if o.t - self.stale_since > cfg.no_sensor_fail_s:
                return self._fail("no_sensor", f"depth cloud older than {cfg.max_cloud_age_s} s for "
                                  f"{o.t - self.stale_since:.1f} s")
            return self._hold("paused_stale_cloud")
        self.stale_since = None

        # close to the table the fits slide: freeze the target in odom and dead-reckon the rest (fixes become advisory)
        if (not self.frozen and cfg.freeze_m > 0 and self.rel is not None and self.phase == "approach" and -self.rel[0] < cfg.freeze_m):
            self.frozen = True
            self.bad_since = None
            self.plan_note += f" | target frozen at {-self.rel[0]*1000:.0f} mm: dead-reckoning the rest"
        # signature handover: stop at far_m, settle, re-anchor the target with the target signature (see StationConfig.far_m)
        if (not self.handover_done and cfg.far_m > 0 and self.d0 is not None and self.rel is not None and not self.frozen
                and self.phase in ("approach", "wait_fix") and -self.rel[0] <= cfg.far_m):
            self._begin_handover(o)
            return self._hold()
        # localisation fix
        stationary = self.phase in ("acquire", "wait_fix", "settle", "handover")
        ready = False
        if o.fix is not None:
            if self.frozen:
                self._advisory_fix(o.fix)
                if self.closeup_fail:
                    return self._fail("localization", self.closeup_fail)
                if self.stall_fail:
                    return self._fail("wheel_slip", self.stall_fail)
                ready = stationary and o.t >= self.fresh_after            # settled: decide on the odometry-propagated pose
            elif stationary:
                ready = self._take_stationary(o.fix, o.t)
            else:
                self._take_fix(o.fix)
                if self.stall_fail:
                    return self._fail("wheel_slip", self.stall_fail)
        elif self.frozen and stationary:
            ready = o.t >= self.fresh_after
        if stationary and self.frozen:
            pass                                                         # no fix is required any more
        elif stationary:
            if not ready and o.t - self.stat_start > cfg.acq_window_s:
                where = " at the signature handover" if self.phase == "handover" else ""
                return self._fail("localization", f"no {cfg.acq_n} mutually consistent reliable fixes within "
                                  f"{cfg.acq_window_s:.0f} s{where}: {self.bad_reason or 'no fix'}")
        elif self.bad_since is not None and o.t - self.bad_since > cfg.bad_fix_fail_s:
            return self._fail("localization", f"localization unreliable for {o.t - self.bad_since:.1f} s: {self.bad_reason}")
        if self.target_in_odom is not None:
            self.rel = compose(inverse(self.target_in_odom), o.odom)

        # stop rules (they apply in every phase, before any motion is commanded)
        if o.lidar_stop:
            return self._fail("lidar_stop", f"lidar: {o.lidar_stop}")
        if o.camera_stop:
            return self._fail("camera_stop", f"camera: {o.camera_stop}")

        if self.phase == "handover":
            return self._finish_handover(o) if ready else self._hold()
        if stationary:
            return self._decide(o) if ready else self._hold()
        if self.bad_since is not None:        # a fix was rejected: hold still until a good one arrives
            return self._hold()

        # cap: the robot may never ADVANCE along the docking line more than the first measured distance + extra
        # (odometry, independent of the fixes; the target never grows). Lateral-correction legs and turn drift
        # add path but not advance (2026-12-04 on the robot: a correction leg used up a path-length cap and the
        # dock stopped 4.5 cm short). Path length stays as a looser backstop.
        if self.phase in ("leg", "approach") and self.cap is not None:
            adv = self.advance()
            if adv > self.cap + 1e-9:
                return self._fail("travel_cap", f"advanced {adv:.3f} m along the docking line, more than the cap "
                                  f"{self.cap:.3f} m (first distance {self.d0:.3f} m + {cfg.cap_extra_m:.2f} m)")
            if -self.rel[0] > (self.cap - adv) + 0.005:
                return self._fail("travel_cap", f"{-self.rel[0]:.3f} m still to go but only {self.cap - adv:.3f} m left of "
                                  f"the travel cap: the target would have to move away")
            if self.path > self.cap + self.legs_total + 0.20:
                return self._fail("travel_cap", f"drove {self.path:.3f} m in total (cap {self.cap:.3f} m + legs "
                                  f"{self.legs_total:.2f} m + 0.20 m)")

        if self.phase in ("turn1", "turn2", "turn_fix"):
            return self._turning(o)
        if self.phase == "leg":
            return self._leg(o)
        if self.phase == "approach":
            return self._approach(o)
        return self._hold()

    def _log_fix(self, fo: FixObs, mode: str, accepted: bool, state: str = "") -> None:
        f = fo.fix
        why = "" if accepted and f.reliable else ("; ".join(f.reasons) if not f.reliable else self.bad_reason)
        self.fix_log.append({
            "t": round(fo.t - self.t0, 2), "phase": self.phase, "mode": mode, "sig": f.sig or None, "reliable": bool(f.reliable), "accepted": bool(accepted),
            "state": state or ("accepted" if accepted else "rejected"), "why": why[:200],
            "pose": [round(f.pose[0], 4), round(f.pose[1], 4), round(math.degrees(f.pose[2]), 2)],
            "inliers": f"{f.n_inliers}/{f.n_live}", "rms_mm": round(f.rms_m * 1000, 1) if math.isfinite(f.rms_m) else None,
            "inl_lidar": f"{f.n_in_lidar}/{f.n_live_lidar}", "inl_depth": f"{f.n_in_depth}/{f.n_live_depth}",
            "table_z": None if fo.view is None else fo.view.get("z"), "table_z_exp": None if fo.view is None else fo.view.get("expected"),
            "odom": [round(fo.odom[0], 4), round(fo.odom[1], 4), round(math.degrees(fo.odom[2]), 2)]})
        del self.fix_log[:-80]

    def _take_fix(self, fo: FixObs) -> bool:
        ok = self._take_fix_inner(fo)
        self._log_fix(fo, "moving", ok)
        return ok

    def _take_fix_inner(self, fo: FixObs) -> bool:
        """Moving phases: every reliable fix must agree with the pose predicted from the previous one + odometry
        (jump rule); an accepted fix refreshes the fixed target pose in the odom frame."""
        f = fo.fix
        if not f.reliable:
            self.fixes_rejected += 1
            if self.bad_since is None:
                self.bad_since = fo.t
            self.bad_reason = "; ".join(f.reasons)[:300]
            return False
        pred = compose(inverse(self.target_in_odom), fo.odom)
        ok, why = consistent(pred, f.pose, self.cfg.shape)
        if not ok:
            self.fixes_rejected += 1
            if self.bad_since is None:
                self.bad_since = fo.t
            self.bad_reason = why
            return False
        self._note_match(fo)
        self.target_in_odom = compose(fo.odom, inverse(f.pose))
        self.fixes_used += 1
        self.bad_since = None
        self.last_fix_t = fo.t
        return True

    def _advisory_fix(self, fo: FixObs) -> None:
        """Inside the freeze distance: compare the fix with the odometry prediction, log it, never steer on it."""
        f = fo.fix
        pred = compose(inverse(self.target_in_odom), fo.odom)
        if not f.reliable:
            self.gaps.clear()                                       # "consecutive reliable matches"
            self._log_fix(fo, "closeup", False, "advisory: unreliable fix ignored")
            return
        self._note_match(fo)
        dxy = math.hypot(f.pose[0] - pred[0], f.pose[1] - pred[1])
        dyaw = abs(math.degrees(wrap(f.pose[2] - pred[2])))
        c = self.closeup
        c["n"] += 1
        c["max_xy_m"], c["max_yaw_deg"] = max(c["max_xy_m"], dxy), max(c["max_yaw_deg"], dyaw)
        soft = dxy > 0.03 or dyaw > 3.0
        self._log_fix(fo, "closeup", True, f"advisory: {dxy*1000:.0f} mm / {dyaw:.1f} deg from the odometry prediction" + (" (ignored)" if soft else ""))
        if dxy > self.cfg.closeup_hard_xy_m or dyaw > self.cfg.closeup_hard_yaw_deg:
            self.closeup_fail = (f"a close-up fix disagrees with the odometry prediction by {dxy*100:.1f} cm / {dyaw:.1f} deg "
                                 f"(limit {self.cfg.closeup_hard_xy_m*100:.0f} cm / {self.cfg.closeup_hard_yaw_deg:.0f} deg)")
            return
        self._maybe_correct(fo, pred, f.pose[0] - pred[0])

    # -- close-up evidence: correction, stall, verdict -----------------------------
    def _advance_at(self, odom: Pose) -> float | None:
        if self.start_odom is None or self.axis is None:
            return None
        return (odom[0] - self.start_odom[0]) * math.cos(self.axis) + (odom[1] - self.start_odom[1]) * math.sin(self.axis)

    def _note_match(self, fo: FixObs) -> None:
        """Remember a reliable match (for the verdict) and watch for a stall: odometry moving while the matches are not."""
        cfg = self.cfg
        self.matches.append((fo.t, fo.odom, fo.fix.pose))
        del self.matches[:-12]
        adv = self._advance_at(fo.odom)
        if self.phase != "approach" or adv is None or self.d0 is None:
            return
        self.slip_win.append((adv, float(fo.fix.pose[0])))
        del self.slip_win[:-60]
        j = None
        for i in range(len(self.slip_win) - 1, -1, -1):
            if adv - self.slip_win[i][0] >= cfg.stall_advance_m:
                j = i
                break
        if j is None:
            return
        span = self.slip_win[j:]
        if len(span) < cfg.stall_n:
            return
        # least-squares line through (odometry advance, match x): the displacement the matches show over the span (an honest base shows ~ the odometry's)
        advs = np.array([q[0] for q in span])
        xs = np.array([q[1] for q in span])
        span_adv = float(advs[-1] - advs[0])
        slope = float(np.polyfit(advs, xs, 1)[0]) if span_adv > 1e-6 else 0.0
        moved = slope * span_adv
        if abs(moved) < cfg.stall_match_move_m:
            self.stall_fail = (f"wheel slip or blocked: odometry advanced {span_adv*100:.1f} cm while the last {len(span)} shape matches "
                               f"moved only {abs(moved)*1000:.0f} mm (limit {cfg.stall_match_move_m*1000:.0f} mm). Stopped; check for a cable, a snagged "
                               f"wheel or something in the way")

    def _maybe_correct(self, fo: FixObs, pred: Pose, gap: float) -> None:
        """Consistent close-up matches that read the robot short of where odometry says: drive that much further (see StationConfig)."""
        cfg = self.cfg
        self.gaps.append(gap)
        del self.gaps[:-cfg.closeup_corr_n]
        if len(self.gaps) < cfg.closeup_corr_n:
            return
        med = float(np.median(self.gaps))
        if not (all(g < 0 for g in self.gaps) and -med >= cfg.closeup_corr_min_m and max(self.gaps) - min(self.gaps) <= cfg.closeup_corr_spread_m):
            return
        self.gaps.clear()
        budget = cfg.closeup_hard_xy_m - abs(self.corrected_m)
        delta = max(med, -budget)
        why = "" if delta == med else f" (limited to {abs(delta)*1000:.0f} mm by the {cfg.closeup_hard_xy_m*1000:.0f} mm close-up limit)"
        if self.cap is not None:
            room = (self.cap - (self.advance() or 0.0)) - (-pred[0])
            if room < abs(delta):
                delta = -max(0.0, room)
                why = f" (limited to {abs(delta)*1000:.0f} mm by the travel cap)"
        if abs(delta) < 0.005:
            self.closeup_events.append({"t": round(fo.t - self.t0, 2), "gap_mm": round(med * 1000, 1), "applied_mm": 0.0, "why": "no room: travel cap or close-up limit"})
            return
        new_rel = (pred[0] + delta, pred[1], pred[2])
        self.target_in_odom = compose(fo.odom, inverse(new_rel))
        self.corrected_m += delta
        self.closeup_events.append({"t": round(fo.t - self.t0, 2), "gap_mm": round(med * 1000, 1), "applied_mm": round(delta * 1000, 1)})
        self.plan_note += f" | close-up matches read {abs(med)*1000:.0f} mm short of the odometry: drive {abs(delta)*1000:.0f} mm further{why}"

    def _match_verdict(self, o: Obs) -> dict[str, Any] | None:
        """The last final_verify_n reliable matches, moved to the robot's pose now by odometry: their median against the taught pose. None = too few."""
        cfg = self.cfg
        recent = [m for m in self.matches if o.t - m[0] <= cfg.final_verify_age_s][-cfg.final_verify_n:]
        if len(recent) < cfg.final_verify_n:
            return None
        now = [compose(p, compose(inverse(od), o.odom)) for _t, od, p in recent]
        mx, my = float(np.median([n[0] for n in now])), float(np.median([n[1] for n in now]))
        lim = cfg.tol_xy_m + cfg.final_verify_extra_m
        return {"n": len(recent), "match_x_mm": round(mx * 1000, 1), "match_y_mm": round(my * 1000, 1), "limit_mm": round(lim * 1000, 1),
                "ok": abs(mx) <= lim and abs(my) <= lim}

    def _take_stationary(self, fo: FixObs, t: float) -> bool:
        n0 = len(self.buf)
        stale = fo.t < self.fresh_after
        if self.seed_distrusted and fo.fix.seeded and self.d0 is None:
            self._log_fix(fo, "stationary", False, "ignored: seeded fix taken before the seed was dropped")
            return False
        handover = self.phase == "handover"
        if handover and fo.fix.sig == "predock":
            self._log_fix(fo, "handover", False, "ignored: still a predock-signature fix")
            return False
        ready = self._take_stationary_inner(fo, t, check_prior=not handover)
        state = "waiting for the robot to settle" if stale else "consensus" if ready else "buffered" if len(self.buf) > n0 else "rejected"
        self._log_fix(fo, "handover" if handover else "stationary", ready or state == "buffered", state)
        return ready

    def _take_stationary_inner(self, fo: FixObs, t: float, check_prior: bool = True) -> bool:
        """Standing still (start, after a turn, final check): average cfg.acq_n mutually consistent reliable fixes taken
        after the robot settled (the lateral position from the predock is only weakly observed, so one fix is not
        trusted); the median becomes the fixed target pose. True once that has happened."""
        cfg = self.cfg
        f = fo.fix
        if fo.t < self.fresh_after:
            return False
        if not f.reliable:
            self.fixes_rejected += 1
            self.bad_reason = "; ".join(f.reasons)[:300]
            if self.phase == "acquire" and f.seeded and f.gate_only and not self.seed_distrusted:
                self._note_gate_refused(fo)
            else:
                self._gate_buf.clear()
            return False
        self._gate_buf.clear()
        self._note_match(fo)
        tin = compose(fo.odom, inverse(f.pose))                     # target pose in the odom frame, from this fix
        self.buf.append((tin, f.pose, fo.t))
        self.buf = self.buf[-cfg.acq_n:]
        if len(self.buf) < cfg.acq_n:
            return False
        xs = np.array([b[0][0] for b in self.buf])
        ys = np.array([b[0][1] for b in self.buf])
        th = np.array([wrap(b[0][2] - self.buf[-1][0][2]) for b in self.buf])
        if (np.ptp(xs) > cfg.shape.jump_xy_m or np.ptp(ys) > cfg.shape.jump_xy_m
                or np.ptp(th) > math.radians(cfg.shape.jump_yaw_deg)):
            self.fixes_rejected += 1
            self.bad_reason = (f"the last {cfg.acq_n} fixes disagree by {max(np.ptp(xs), np.ptp(ys))*100:.1f} cm / "
                               f"{math.degrees(np.ptp(th)):.1f} deg")
            return False
        med = (float(np.median(xs)), float(np.median(ys)), wrap(float(np.median(th)) + self.buf[-1][0][2]))
        if self.target_in_odom is not None and check_prior:
            pred = compose(inverse(self.target_in_odom), fo.odom)
            ok, why = consistent(pred, compose(inverse(med), fo.odom), cfg.shape)
            if not ok:
                self.fixes_rejected += 1
                self.bad_reason = why
                self.buf.clear()
                return False
        self.target_in_odom = med
        self.fixes_used += 1
        self.bad_reason = ""
        self.buf.clear()
        return True

    # -- seed fallback -----------------------------------------------------------
    def _note_gate_refused(self, fo: FixObs) -> None:
        """A seeded first fix was refused only for the gate. acq_n of them in a row that agree with each other (the usual consensus spread)
        mean the map seed is wrong, not the fixes: drop the seed once (see StationConfig.max_seed_fallbacks)."""
        cfg = self.cfg
        if self.seed_fallbacks >= cfg.max_seed_fallbacks or self.seed_rel is None:
            return
        f = fo.fix
        self._gate_buf.append((compose(fo.odom, inverse(f.pose)), f.pose))
        self._gate_buf = self._gate_buf[-cfg.acq_n:]
        if len(self._gate_buf) < cfg.acq_n:
            return
        xs = np.array([b[0][0] for b in self._gate_buf])
        ys = np.array([b[0][1] for b in self._gate_buf])
        th = np.array([wrap(b[0][2] - self._gate_buf[-1][0][2]) for b in self._gate_buf])
        if (np.ptp(xs) > cfg.shape.jump_xy_m or np.ptp(ys) > cfg.shape.jump_xy_m or np.ptp(th) > math.radians(cfg.shape.jump_yaw_deg)):
            return                                                      # they do not agree: nothing to trust either, keep waiting
        px = np.array([b[1][0] for b in self._gate_buf])
        py = np.array([b[1][1] for b in self._gate_buf])
        pth = np.array([wrap(b[1][2] - self._gate_buf[-1][1][2]) for b in self._gate_buf])
        self._gate_consensus = (float(np.median(px)), float(np.median(py)), wrap(float(np.median(pth)) + self._gate_buf[-1][1][2]))
        self.seed_distrusted = True
        self.seed_fallbacks += 1
        self._gate_buf.clear()
        self.buf.clear()
        self.stat_start = fo.t                                          # a fresh acquisition window for the unseeded fixes
        g = self._gate_consensus
        self.plan_note += (f" | map seed dropped: {cfg.acq_n} seeded fixes agree on ({g[0]:+.3f}, {g[1]:+.3f}, {math.degrees(g[2]):+.1f} deg) "
                           f"outside the seed gate; re-acquiring unseeded")

    def _record_seed_fallback(self) -> None:
        """At the first decision after a fallback: seed vs the unseeded consensus, for the post-mortem."""
        if not self.seed_distrusted or self.seed_fallback is not None or self.rel is None or self.seed_rel is None:
            return
        s, c, g = self.seed_rel, self.rel, self._gate_consensus
        self.seed_fallback = {
            "seed": [round(s[0], 4), round(s[1], 4), round(math.degrees(s[2]), 2)],
            "gate_consensus": None if g is None else [round(g[0], 4), round(g[1], 4), round(math.degrees(g[2]), 2)],
            "consensus": [round(c[0], 4), round(c[1], 4), round(math.degrees(c[2]), 2)],
            "diff_xy_m": round(math.hypot(c[0] - s[0], c[1] - s[1]), 4), "diff_yaw_deg": round(math.degrees(wrap(c[2] - s[2])), 2)}
        self.plan_note += (f" | unseeded consensus is {self.seed_fallback['diff_xy_m']*100:.1f} cm / "
                           f"{self.seed_fallback['diff_yaw_deg']:+.1f} deg from the seed")

    # -- signature handover ------------------------------------------------------
    def _begin_handover(self, o: Obs) -> None:
        self._rel_before_handover = self.rel
        self.hold_i = 0.0
        self.phase = "handover"
        self.fresh_after = o.t + self.cfg.settle_s
        self.buf.clear()
        self.stat_start = o.t
        self.bad_since = None
        self.plan_note += f" | handover to the target signature at {-self.rel[0]*1000:.0f} mm: stop, settle, re-anchor"

    def _finish_handover(self, o: Obs) -> Action:
        """The stationary consensus with the target signature is in (target_in_odom was re-anchored): measure the jump, check it, go on."""
        cfg = self.cfg
        before, after = self._rel_before_handover, self.rel
        dx, dy, dyaw = after[0] - before[0], after[1] - before[1], wrap(after[2] - before[2])
        jump = math.hypot(dx, dy)
        self.handover = {"rem_before_m": round(-before[0], 4), "rem_after_m": round(-after[0], 4),
                         "jump_x_m": round(dx, 4), "jump_y_m": round(dy, 4), "jump_xy_m": round(jump, 4),
                         "jump_yaw_deg": round(math.degrees(dyaw), 2), "t": round(o.t - self.t0, 2)}
        self.plan_note += f" | re-anchored by {jump*100:.1f} cm / {math.degrees(dyaw):+.1f} deg"
        if self.fix_log:
            self.fix_log[-1]["handover_jump"] = [round(dx, 4), round(dy, 4), round(math.degrees(dyaw), 2)]
        teach = "teach_station NAME --predock --back 0.70 (after the target was taught)"
        if jump > cfg.handover_max_xy_m or abs(dyaw) > math.radians(cfg.handover_max_yaw_deg):
            return self._fail("signature_offset_stale",
                              f"the target signature puts the robot {jump*100:.1f} cm / {math.degrees(dyaw):+.1f} deg from where the predock signature "
                              f"and predock_offset said (limit {cfg.handover_max_xy_m*100:.0f} cm / {cfg.handover_max_yaw_deg:.0f} deg): the predock "
                              f"offset is stale (target re-taught from a new placement?). Re-teach the predock: {teach}")
        if self.cap is not None and -after[0] > (self.cap - self.advance()) + 0.005:
            return self._fail("signature_offset_stale",
                              f"re-anchored to the target signature the table is {-after[0]:.3f} m ahead but only {self.cap - self.advance():.3f} m of "
                              f"the travel cap is left (the predock offset is {jump*100:.1f} cm stale; the cap stays anchored to the first distance). "
                              f"Re-teach the predock: {teach}")
        self.handover_done = True
        return self._decide(o)

    # -- phases ------------------------------------------------------------------
    def _decide(self, o: Obs) -> Action:
        """Stationary, with a fresh good fix: finish, correct, or drive."""
        cfg = self.cfg
        x, y, psi = self.rel
        rem = -x
        if self.d0 is None:
            self._record_seed_fallback()
            self.d0 = rem
            if not (cfg.start_min_m <= rem <= cfg.start_max_m):
                return self._fail("bad_start", f"the target is {rem:.2f} m away; docking starts "
                                  f"{cfg.start_min_m}-{cfg.start_max_m} m out")
            self.cap = rem + cfg.cap_extra_m
            if rem <= cfg.far_m:
                self.handover_done = True            # started inside the handover distance: the target signature anchored it from the start
            self.start_odom = self.last_odom
            self.axis = self.target_in_odom[2] if self.target_in_odom is not None else None
        in_tol = (abs(x) <= cfg.tol_xy_m and abs(y) <= cfg.tol_xy_m and abs(psi) <= math.radians(cfg.tol_yaw_deg))
        if self.phase in ("settle", "wait_fix", "acquire") and self.final and in_tol:
            v = self._match_verdict(o)
            self.verdict = None if v is None else {**v, "odom_x_mm": round(x * 1000, 1), "odom_y_mm": round(y * 1000, 1)}
            if v is None or v["ok"]:
                self.phase = "done"
                seen = ("; no close-up matches to verify it" if v is None else
                        f"; the last {v['n']} shape matches say ({v['match_x_mm']:+.0f}, {v['match_y_mm']:+.0f}) mm")
                return Action(phase="done", done=True, ok=True, reason="docked",
                              message=f"at the taught pose by odometry within ({x*1000:+.0f}, {y*1000:+.0f}) mm, {math.degrees(psi):+.1f} deg{seen}",
                              data=self._data())
            # odometry says docked, the shape matches do not: do not claim it. One re-approach on the match position, then fail.
            what = (f"by odometry ({x*1000:+.0f}, {y*1000:+.0f}) mm but the last {v['n']} shape matches say ({v['match_x_mm']:+.0f}, {v['match_y_mm']:+.0f}) mm "
                    f"(limit {v['limit_mm']:.0f} mm)")
            if abs(v["match_y_mm"]) > v["limit_mm"] or self.reapproach >= cfg.max_reapproach:
                return self._fail("final_error", f"not docked: at the taught pose {what}" + (" after a re-approach" if self.reapproach else ""))
            mx = v["match_x_mm"] / 1000.0
            room = (self.cap - (self.advance() or 0.0)) if self.cap is not None else 1.0
            if abs(mx - x) > cfg.closeup_hard_xy_m - abs(self.corrected_m) + 1e-9 or -mx > room + 0.005:
                return self._fail("final_error", f"not docked: at the taught pose {what}; the correction would exceed the close-up limit or the travel cap")
            self.corrected_m += mx - x
            self.closeup_events.append({"t": round(o.t - self.t0, 2), "gap_mm": round((mx - x) * 1000, 1), "applied_mm": round((mx - x) * 1000, 1), "why": "final verdict"})
            self.target_in_odom = compose(o.odom, inverse((mx, y, psi)))
            self.rel = (mx, y, psi)
            self.plan_note += f" | final verdict: {what}: re-approach"
            x, y, psi = self.rel
            rem = -x
            in_tol = False
        if self.final:
            # the approach ended and the final check missed: one re-approach, else fail
            if self.reapproach >= cfg.max_reapproach:
                return self._fail("final_error", f"final pose ({x*1000:+.0f}, {y*1000:+.0f}) mm {math.degrees(psi):+.1f} deg "
                                  f"is outside {cfg.tol_xy_m*1000:.0f} mm / {cfg.tol_yaw_deg} deg after a re-approach")
            self.reapproach += 1
            self.final = False
        if x > cfg.tol_xy_m:
            return self._fail("overshoot", f"{x*1000:.0f} mm past the target; the base never reverses here (undock instead)")
        lat_bad = abs(y) > cfg.lat_ok_m
        yaw_bad = abs(psi) > math.radians(cfg.freeze_turn_deg if self.frozen else cfg.yaw_ok_deg)
        self.strafe_on, self.strafe_y0 = False, abs(y)
        if lat_bad:
            can, sw = self._can_strafe(y, rem)
            if can:
                self.strafe_on = True                   # fixed on the way in by a gentle diagonal (see _approach)
                self.plan_note = f"lateral {y*1000:+.0f} mm: strafe {abs(y)*1000:.0f} mm while driving in"
                lat_bad = False
            elif sw:
                self.plan_note = f"lateral {y*1000:+.0f} mm: no strafe ({sw}), turn/leg/turn"
        if lat_bad:
            why = ""
            if self.corrections >= cfg.max_corrections:
                why = f"still {y*1000:+.0f} mm off the line after {self.corrections} corrections"
            elif rem < cfg.min_out_for_lateral_m:
                why = (f"{y*1000:+.0f} mm off the line with {rem:.2f} m to go: lateral errors are only corrected from "
                       f"{cfg.min_out_for_lateral_m} m out (and too close to strafe it out)")
            else:
                d = max(cfg.leg_min_m, abs(y) / math.sin(math.radians(cfg.leg_max_deg)))
                phi = -math.copysign(math.asin(min(1.0, abs(y) / d)), y)        # leg heading in the target frame
                if rem - d * math.cos(phi) < cfg.rem_after_leg_min_m:
                    why = (f"fixing {y*1000:+.0f} mm needs a {d:.2f} m leg, leaving {rem - d * math.cos(phi):.2f} m "
                           f"< {cfg.rem_after_leg_min_m} m to the target")
            if why:
                if abs(y) > cfg.lat_tolerable_m:
                    return self._fail("lateral_error", why)
                lat_bad = False                     # small enough to drive on; the final check has the last word
            else:
                self.corrections += 1
                self.leg_len = d
                self.legs_total += d
                self.turn_size = abs(wrap(phi - psi))
                self.goal_heading = wrap(self.target_in_odom[2] + phi)
                self.after_turn = "leg"
                self.plan_note = f"lateral {y*1000:+.0f} mm: turn {math.degrees(wrap(phi - psi)):+.1f}, drive {d:.2f}, turn back"
                self.phase = "turn1"
                return self._hold()
        if yaw_bad:
            if self.turn_fixes >= cfg.max_turn_fixes:
                if abs(psi) > math.radians(cfg.yaw_tolerable_deg):
                    return self._fail("heading_not_fixed", f"still {math.degrees(psi):+.1f} deg off after {self.turn_fixes} turns")
            else:
                self.turn_fixes += 1
                self.turn_size = abs(psi)
                self.goal_heading = self.target_in_odom[2]
                self.after_turn = "wait_fix"
                self.plan_note = f"heading {math.degrees(psi):+.1f} deg: turn in place"
                self.phase = "turn_fix"
                return self._hold()
        if rem <= cfg.stop_margin_m:
            # already there (within the margin): the final check decides
            self.final = True
            self.fresh_after = o.t
            self.phase = "settle"
            return self._decide(o) if in_tol else self._fail("final_error", "stopped short of tolerance with nothing left to drive")
        self.goal_heading = self.target_in_odom[2]
        self.slip_win.clear()
        if not self.strafe_on and rem > cfg.strafe_min_rem_m + 0.05 and self.strafe_used < cfg.strafe_cap_m:
            self.strafe_on, self.strafe_y0 = True, abs(y)           # small errors (and later drift) are trimmed the same way
        if not self.plan_note.startswith("lateral"):
            self.plan_note = f"straight drive {rem:.3f} m"
        self.phase = "approach"
        return self._approach(o)

    def _can_strafe(self, y: float, rem: float) -> tuple[bool, str]:
        """Can a lateral error y be removed by a gentle diagonal on the way in? (ok, why not). Needs the error inside what is
        left of the per-dock strafe budget and enough forward distance for the P loop to converge before the last strafe_min_rem_m."""
        cfg = self.cfg
        left = cfg.strafe_cap_m - self.strafe_used
        if abs(y) > left + 1e-9:
            return False, f"{abs(y)*1000:.0f} mm is more than the {left*1000:.0f} mm strafe budget left"
        y_sat = cfg.strafe_max_mps / cfg.strafe_gain
        t = ((abs(y) - y_sat) / cfg.strafe_max_mps if abs(y) > y_sat else 0.0) \
            + math.log(max(min(abs(y), y_sat), cfg.strafe_deadband_m * 2) / (cfg.strafe_deadband_m * 2)) / cfg.strafe_gain
        need = cfg.strafe_min_rem_m + cfg.speed * t * cfg.strafe_reserve_factor
        if rem < need:
            return False, f"it needs {need:.2f} m of forward drive to converge, {rem:.2f} m left"
        return True, ""

    def _clear_for_turn(self, o: Obs) -> tuple[bool, str]:
        """Is the turn still to be made clear? Small turns (<= turn_exact_deg) only need the footprint's swept area clear; larger ones
        keep the old rule (the whole 0.46 m circle, which also covers the part the sensors cannot see)."""
        err = wrap(self.goal_heading - o.odom[2])
        if abs(err) <= math.radians(self.cfg.turn_exact_deg):
            need = abs(math.degrees(err)) + self.cfg.turn_sweep_margin_deg
            have = o.sweep_ccw_deg if err > 0 else o.sweep_cw_deg
            if need <= have:
                return True, ""
            return False, (f"the footprint would hit something within a {abs(math.degrees(err)):.1f} deg turn "
                           f"({'left' if err > 0 else 'right'} sweep is clear to {have:.1f} deg, {need:.1f} needed)")
        if o.turn_clear_strict:
            return True, ""
        return False, "the 0.46 m corner-sweep circle is not clear"

    def _turning(self, o: Obs) -> Action:
        clear, why = self._clear_for_turn(o)
        if not clear:
            return self._fail("turn_blocked", why)
        v, w = self._turn_cmd(o.odom)
        if w != 0.0:
            return Action(0.0, w, self.phase, data=self._data())
        # turn finished
        if self.phase == "turn1":
            self.phase, self.leg_start, self.hold_i = "leg", o.odom, 0.0
            return self._hold()
        if self.phase == "turn2":
            self._begin_wait(o)
            return self._hold()
        self._begin_wait(o)         # turn_fix
        return self._hold()

    def _begin_wait(self, o: Obs, final: bool = False) -> None:
        self.hold_i = 0.0
        self.phase = "settle" if final else "wait_fix"
        self.fresh_after = o.t + self.cfg.settle_s
        self.buf.clear()
        self.stat_start = o.t

    def _leg(self, o: Obs) -> Action:
        driven = math.hypot(o.odom[0] - self.leg_start[0], o.odom[1] - self.leg_start[1])
        if driven >= self.leg_len:
            self.goal_heading = self.target_in_odom[2]
            self.turn_size = abs(wrap(self.goal_heading - o.odom[2]))
            self.phase = "turn2"
            return self._hold()
        return Action(min(self.cfg.speed, 0.05), self._hold_heading(o.odom), "leg", data=self._data())

    def _approach(self, o: Obs) -> Action:
        cfg = self.cfg
        x, y, psi = self.rel
        rem = -x
        lat_lim = max(cfg.lat_abort_m, self.strafe_y0 + 0.02) if self.strafe_on else cfg.lat_abort_m
        if abs(y) > lat_lim or abs(psi) > math.radians(cfg.drive_yaw_abort_deg):
            self._begin_wait(o)               # stop, then re-decide (correct if far enough out, else fail)
            return self._hold()
        if rem <= cfg.stop_margin_m:
            self.final = True
            self._begin_wait(o, final=True)
            return self._hold()
        v = min(cfg.speed, approach_speed(rem, cfg))
        vy = 0.0
        if (self.strafe_on and v > 0.0 and rem > cfg.strafe_min_rem_m and abs(y) > cfg.strafe_deadband_m
                and self.strafe_used < cfg.strafe_cap_m):
            vy = max(-cfg.strafe_max_mps, min(cfg.strafe_max_mps, -cfg.strafe_gain * y))      # toward the line, never beyond the cap
            vy = math.copysign(min(abs(vy), (cfg.strafe_cap_m - self.strafe_used) / max(self.dt, 1e-3)), vy)
            self.strafe_used += abs(vy) * self.dt
            self.strafe_side = 1 if vy > 0 else -1
        return Action(v, self._hold_heading(o.odom, vy), "approach", vy=vy, data=self._data({"rem_m": round(rem, 4)}))


@dataclass(frozen=True)
class FixJob:
    """How to take the next localisation fix: where to start, whether to search / go wide, which gate, which signature."""
    guess: Pose
    search: bool
    wide: bool
    gate: tuple[float, float, float] | None
    seeded: bool
    force_target: bool


def make_fix_job(planner: "StationPlanner", cfg: StationConfig, seed: Pose | None, last_good: Pose | None, predock_offset: Pose) -> FixJob:
    """The first fixes (no consensus yet) search: seeded from the map pose with the tight seed gate, else (no seed, or the seed was dropped by
    the fallback) unseeded with the WIDE search and the acquisition gate. Later fixes track from the previous pose without a search."""
    first = planner.target_in_odom is None and last_good is None
    use_seed = bool(seed) and first and not planner.seed_distrusted
    guess = planner.rel or last_good or (seed if use_seed else None) or predock_offset
    gate = None
    if first:
        gate = ((cfg.seed_gate_along_m, cfg.seed_gate_across_m, cfg.seed_gate_yaw_deg) if use_seed
                else (cfg.acq_gate_along_m, cfg.acq_gate_across_m, cfg.acq_gate_yaw_deg))
    return FixJob(guess, first, first and not use_seed, gate, use_seed, planner.use_target)


def seed_rel(predock: Mapping[str, Any], offset: Pose, robot_map: Pose | None, map_verdict: str, amcl_poor: bool,
             amcl_why: str = "") -> tuple[Pose | None, str]:
    """The robot's pose in the TARGET frame as the map says (AMCL), to seed the first station fix: offset o inverse(predock) o robot.
    (None, why) when the map pose cannot be trusted: no robot pose, no predock pose on the map, the predock was taught on another
    map, or AMCL is unsure."""
    if robot_map is None:
        return None, "no map->base_link pose"
    try:
        p = (float(predock["x"]), float(predock["y"]),
             math.radians(float(predock["yaw_deg"])) if "yaw_deg" in predock else float(predock["yaw"]))
    except (KeyError, TypeError, ValueError):
        return None, "the station has no predock pose on the map"
    if map_verdict != "ok":
        return None, f"the predock pose is not usable on this map ({map_verdict})"
    if amcl_poor:
        return None, f"the AMCL pose is not trusted ({amcl_why})"
    return compose(offset, compose(inverse(p), robot_map)), ""


# reasons a failed dock may be tried once more from the predock pose: localisation / geometry problems the retreat has fixed.
# Never: stop rules (lidar/camera: something is in the way), the e-stop reasons (the caller's list), no sensor / no signature.
RETRYABLE = frozenset({"localization", "lateral_error", "final_error", "heading_not_fixed", "bad_start", "timeout", "turn_blocked"})


def should_retry(reason: str, data: Mapping[str, Any], attempt: int, retries: int, estop_reasons=()) -> tuple[bool, str]:
    """After attempt number `attempt` (1-based) failed with `reason`: try the dock again? Only if the retreat left the robot
    where it started (it confirmed ok, or the robot had not moved), the reason is retryable and not an e-stop reason."""
    if attempt > retries:
        return False, "no retries left"
    if reason in estop_reasons or data.get("estop_latched"):
        return False, f"{reason} latches the e-stop"
    if reason not in RETRYABLE:
        return False, f"{reason} is not retried"
    retreat = data.get("retreat")
    if retreat is not None and not retreat.get("ok"):
        return False, f"the retreat did not confirm ({retreat.get('reason')}): the robot is not back at the predock pose"
    return True, ""


# ── localiser + stop rules (pure, used by the node and the tests) ─────────────────
class StationLocalizer:
    """Robot pose in the TARGET frame from live points. Far from the target (> far_m) the predock signature is used
    (what the scene looked like from the predock pose), near it the target signature; the predock pose's offset in the
    target frame joins them. Falls back to the target signature when there is no predock one."""

    def __init__(self, target: Signature, predock: Signature | None, offset: Pose, cfg: ShapeConfig = ShapeConfig(),
                 far_m: float = 0.40) -> None:                                  # far_m: StationConfig.far_m
        self.target, self.predock, self.offset, self.cfg, self.far_m = target, predock, offset, cfg, far_m

    def fix(self, lidar_xy: np.ndarray, depth3d: np.ndarray, init_rel: Pose, search: bool = False,
            wide: bool = False, gate: tuple[float, float, float] | None = None, force_target: bool = False) -> Fix:
        """wide: wider multi-start grid for the very first fix; gate = (along_m, across_m, yaw_deg) replaces the gate around init_rel."""
        kw: dict[str, Any] = {"wide": wide}
        if gate is not None:
            kw["gate_axes_m"], kw["gate_yaw_deg"] = (gate[0], gate[1]), gate[2]
        if self.predock is not None and not force_target and -init_rel[0] > self.far_m:
            init_p = compose(inverse(self.offset), init_rel)
            f = localize(lidar_xy, depth3d, self.predock, init_p, self.cfg, search=search, **kw)
            f.pose = compose(self.offset, f.pose)
            f.sig = "predock"
            return f
        # close to the target the tabletop is hidden by the arms: the height check (identity) is then only logged
        close_up = -init_rel[0] <= self.cfg.height_enforce_beyond_m
        f = localize(lidar_xy, depth3d, self.target, init_rel, self.cfg, search=search, close_up=close_up, **kw)
        f.sig = "target"
        return f


class LidarDebounce:
    """The lidar stop rule for the station dock: a stop needs >= min_points unexpected returns in the corridor in >= min_scans
    CONSECUTIVE scans. The LD06 (10 Hz) gives stray single near-range returns (one at x = 0.16 m tripped a drive script; two at x = 0.20 m
    stopped a dock with nothing there), and the control loop runs 20 Hz on 10 Hz scans, so the same scan must be counted once. The decision
    comes with the second scan: <= 0.1-0.2 s after the first return. `info` keeps what triggered (or what was ignored) for the post-mortem."""

    def __init__(self, min_points: int = 2, min_scans: int = 2, keep: int = 12) -> None:
        self.min_points, self.min_scans, self.keep = min_points, min_scans, keep
        self.last_id: Any = None
        self.streak = 0
        self.recent: list[dict[str, Any]] = []          # the scans of the current streak
        self.ignored: list[dict[str, Any]] = []         # single returns / one-scan blips that did not stop the robot
        self.msg = ""
        self.info: dict[str, Any] | None = None         # set when it stopped the robot

    @staticmethod
    def _entry(scan_id: Any, pts: np.ndarray) -> dict[str, Any]:
        p = np.asarray(pts, float).reshape(-1, 2)
        return {"scan": list(scan_id) if isinstance(scan_id, tuple) else scan_id, "n": int(len(p)),
                "points": [[round(float(x), 3), round(float(y), 3)] for x, y in p[:8]]}

    def update(self, scan_id: Any, pts: np.ndarray) -> str:
        """Feed the unexpected corridor returns of the latest scan (call as often as you like). Returns the stop message or ""."""
        if scan_id == self.last_id:
            return self.msg
        self.last_id = scan_id
        e = self._entry(scan_id, pts)
        if e["n"] >= self.min_points:
            self.streak += 1
            self.recent.append(e)
            del self.recent[:-self.keep]
        else:
            if self.streak or e["n"]:
                self.ignored.append(e if e["n"] else {"scan": e["scan"], "n": 0, "note": f"streak of {self.streak} ended"})
                del self.ignored[:-self.keep]
            self.streak, self.recent = 0, []
        if self.streak >= self.min_scans:
            nearest = min((q[0] for r in self.recent for q in r["points"]), default=float("nan"))
            self.msg = (f"{e['n']} unexpected lidar return(s) in the base corridor in {self.streak} consecutive scans, "
                        f"nearest x={nearest:.2f} m")
            self.info = {"streak": self.streak, "scans": list(self.recent), "message": self.msg}
        else:
            self.msg = ""
        return self.msg


@dataclass
class StopCheck:
    lidar_pts: np.ndarray = field(default_factory=lambda: np.zeros((0, 2)))      # the unexpected lidar returns of THIS scan (base frame)
    lidar: str = ""
    camera: str = ""
    turn_strict: bool = True
    turn_expected: bool = True
    sweep_ccw_deg: float = 180.0
    sweep_cw_deg: float = 180.0


def check_stops(lidar_xy: np.ndarray, depth3d: np.ndarray, rel: Pose, sig: Signature, cfg: ShapeConfig = ShapeConfig(),
                camera_min_points: int = 3, ahead_m: float = 0.03, strafe_side: int = 0, strafe_widen_m: float = 0.05) -> StopCheck:
    """The stop rules against the signature, with the current pose estimate `rel` (robot in the target frame):
    lidar base corridor (+-0.20 m, base front 0.15 m + 0.05 m gap) for anything NOT in the signature; any depth point
    inside the footprint extended `ahead_m` ahead that is NOT in the expected occupancy; the 0.46 m turning circle."""
    out = StopCheck()
    lp = unexpected_lidar_ahead(lidar_xy, rel, sig, left_extra_m=strafe_widen_m if strafe_side > 0 else 0.0,
                                right_extra_m=strafe_widen_m if strafe_side < 0 else 0.0)
    out.lidar_pts = lp
    if len(lp):
        out.lidar = f"{len(lp)} unexpected lidar return(s) in the base corridor, nearest x={lp[:, 0].min():.2f} m"
    cp = unexpected_in_envelope(depth3d, rel, sig, cfg, ahead_m=ahead_m)
    if len(cp) >= camera_min_points:
        i = int(np.argmin(cp[:, 0]))
        out.camera = (f"{len(cp)} unexpected depth point(s) inside the footprint envelope, nearest at "
                      f"({cp[i, 0]:.2f}, {cp[i, 1]:+.2f}, {cp[i, 2]:.2f}) m")
    out.turn_strict, out.turn_expected = turn_clearance(lidar_xy, depth3d, rel, sig, cfg)
    out.sweep_ccw_deg, out.sweep_cw_deg = sweep_clearance(lidar_xy, depth3d, rel, sig, cfg)
    return out
