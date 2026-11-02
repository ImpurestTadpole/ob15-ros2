# LeRobot ↔ ROS2 Bridge Rundown

How `robot_lerobot_bridge` and `skill_executor` work today, what each side
actually needs to run, and two bugs found while writing this up — both now
**fixed and verified** (Bug 2 with a live `ros2 service call` round-trip;
Bug 1 by static comparison against `lerobot-rollout`'s actual CLI, not yet
exercised against a live `ob15_host`/robot since that needs the real Jetson
hardware). Kept the original write-ups below so the reasoning and evidence
trail are preserved, with a fix summary prepended to each.

## Chain of custody for one skill invocation

```
external caller (BT leaf / CLI / future task-sequencer)
        │  ExecuteSkill goal (zone_name, policy_key) — reuses RunPolicy.action, see note below
        ▼
skill_executor  (skill_executor_node.py)
        │  1. looks up zone (local YAML cache, or zone_server — see Bug 2)
        │  2. NavigateToPose (Nav2) → zone.parking_pose
        │  3. one-shot subprocess: lerobot CLI sets lift to zone.lift_height_mm
        │  4. RunPolicy goal → bridge node
        ▼
robot_lerobot_bridge  (bridge_node.py, action server "/lerobot_bridge_node/run_policy")
        │  1. cancel Nav2 goal
        │  2. lifecycle-deactivate sts3215_node (releases bus1 — wheels)
        │  3. spawn `ob15_host` subprocess (ZMQ host, binds bus1+bus2)
        │  4. spawn inference subprocess ("the eval client")  ← Bug 1 is here
        │  5. wait for inference to finish/timeout/cancel
        │  6. kill both subprocesses
        │  7. lifecycle-activate sts3215_node (returns bus1 to Nav2)
        ▼
result bubbles back up through skill_executor to the caller
```

## What each side actually needs

**Robot machine (Jetson, owns the USB buses):**
- `ob15_host` module: `lerobot.robots.ob15.ob15_host` — binds ZMQ ports
  5555 (cmd) / 5556 (obs), owns the physical Feetech buses. Started as a
  subprocess by `bridge_node.py`, not as a long-running ROS2 node.
- `sts3215_node` running as a **lifecycle node** (bridge_node depends on
  `change_state`/`get_state` services existing under whatever
  `sts3215_node_name` param points to — default `/sts3215_node`).
- A Python interpreter with `lerobot` installed — path given by the
  `lerobot_python` parameter (`bridge_params.yaml` default:
  `/home/jetson/miniconda3/envs/lerobot/bin/python`; not this machine's
  path, check what's actually on the robot).

**Inference side (could be the same Jetson, or a separate GPU PC — this is
what `OB15ClientConfig.remote_ip` is for):**
- Needs to run as an `ob15_client` robot type (ZMQ client), pointed at
  whichever host is running `ob15_host` — **not** as a direct `ob15` robot
  type, since that would try to open the same serial ports `ob15_host`
  already holds. See Bug 1 — this isn't actually wired correctly yet.
- Needs the policy checkpoint (HF repo ID or local path) and enough GPU/CPU
  to run inference at the strategy's control rate.

## Bug 1 — `bridge_node._run_inference` targets a script/CLI that doesn't match this codebase

**Fixed.** `_run_inference` now builds a `lerobot.scripts.lerobot_rollout`
command with `--policy.path`, `--strategy.type` (new `strategy_type` param,
default `"base"`), `--robot.type` (new default `"ob15_client"`, was
`"ob15"`), and — only when `robot_type == "ob15_client"` —
`--robot.remote_ip` (new `robot_remote_ip` param, default `"127.0.0.1"`)
plus `--robot.port_zmq_cmd`/`--robot.port_zmq_observations` reusing the
existing `zmq_cmd_port`/`zmq_obs_port` params (so the client always targets
the same ports `ob15_host` was told to bind). `robot_config_path` now maps
to draccus's generic `--config_path` instead of the nonexistent
`--robot-config`. `max_steps` has no equivalent in `lerobot-rollout` (no
step-count flag exists, only `--duration` seconds and the policy's own
episode-end) — left unmapped, with a comment explaining that the bridge's
existing `timeout_s`-based subprocess-kill loop is what actually bounds run
length. The dead `eval_module`/`_DEFAULT_EVAL_MODULE` parameter (declared,
never read, pointed at the same wrong module) was removed.

Verified: `python3 -m py_compile` and a full `colcon build` of
`robot_lerobot_bridge` both pass. **Not** verified against a live
`ob15_host` + real policy checkpoint — that needs the actual robot hardware,
which this environment doesn't have. Original finding kept below.

`bridge_node.py` (`_run_inference`, around line 312) used to do:

```python
cmd = [
    python, "-m", "lerobot.scripts.eval",
    "--pretrained-policy-name-or-path", policy_path,
    "--robot.type", robot_type,          # defaults to "ob15"
]
if task_description:
    cmd += ["--task", task_description]
if max_steps > 0:
    cmd += ["--n-episodes", "1", "--n-steps", str(max_steps)]
```

Checked against this lerobot checkout (`/home/owen/lerobot`):

1. **`lerobot.scripts.eval` doesn't exist.** The module is
   `lerobot.scripts.lerobot_eval` — and that script is for **gym
   environment** evaluation (`EvalPipelineConfig`, `--env.type=...`), not
   real-robot rollout. Running it against a real robot config isn't its
   purpose.
2. **The real-hardware entry point is `lerobot.scripts.lerobot_rollout`**
   (`lerobot-rollout` console script) — its own docstring says outright:
   *"the single CLI for running trained policies on real robots."* It uses
   draccus-style nested flags, not the argparse-style ones `bridge_node.py`
   passes:
   - `--policy.path=...` (not `--pretrained-policy-name-or-path`)
   - `--robot.type=...`, `--robot.<field>=...` (not a bare `--robot.type`
     with no other robot fields)
   - `--task="..."` (this one matches)
   - `--duration=<seconds>` (not `--n-episodes`/`--n-steps`)
   - `--strategy.type=base` (or `sentry`/`highlight`/`dagger`/`episodic` —
     required, no default shown in the examples)
3. **`robot_type` defaults to `"ob15"`, not `"ob15_client"`.** `OB15Config`
   (registered as `"ob15"`) opens the physical Feetech buses directly — the
   same buses `ob15_host` (spawned one step earlier, same function) already
   holds. Launching this alongside `ob15_host` would contend for the same
   serial ports rather than talking to `ob15_host` over ZMQ, defeating the
   entire host/client split this handoff sequence exists to use. The
   inference process needs `--robot.type=ob15_client` with
   `--robot.remote_ip=127.0.0.1` (or wherever `ob15_host` actually runs)
   and matching `--robot.port_zmq_cmd`/`--robot.port_zmq_observations`
   values — currently nothing in `bridge_node.py` passes these at all.

None of this has been exercised end-to-end yet (no ROS2 log evidence of a
successful `RunPolicy` goal was found while writing this up) — this is a
static-analysis finding, not something observed failing at runtime, but the
mismatch is unambiguous from reading both sides.

## Bug 2 — `zone_server`'s cross-node parameter query doesn't actually work

**Fixed.** Added a `robot_zones_msgs` package (`ament_cmake` +
`rosidl_generate_interfaces`, same pattern as `skill_msgs`) with
`GetZone.srv` (`string name` request → `bool success`, `string zone_yaml`
response). `zone_server._get_zone_cb` now reads `request.name` directly
instead of a parameter nothing ever sets; `skill_executor_node._get_zone`
now builds a real `GetZone.Request()` instead of calling
`self.set_parameters()` on itself. Both packages' `package.xml` gained a
`<depend>robot_zones_msgs</depend>`.

While verifying this live, also found and fixed a second, unrelated
pre-existing bug in the same file: `zone_server`'s default `zones_file`
parameter computed a path relative to the installed Python module's own
location (`Path(__file__).resolve().parent.parent.parent / "config" /
...`), which resolves under `install/robot_zones/lib/python3.10/` after a
real `colcon build` — not where `setup.py`'s `data_files` actually installs
the config (`install/robot_zones/share/robot_zones/config/`). Replaced with
`ament_index_python.packages.get_package_share_directory("robot_zones")`.
Caught this because the *first* live test of the `GetZone` fix loaded 0
zones despite a valid `apartment_zones.yaml` existing in the source tree.

Verified live: built `robot_zones_msgs`/`robot_zones`/`skill_executor` via
`colcon build`, ran `ros2 run robot_zones zone_server`, and called
`ros2 service call /zone_server/get_zone robot_zones_msgs/srv/GetZone
"{name: 'packing_station'}"` — returned `success=True` with the zone's full
YAML (parking pose, lift height, policy path, workspace volume). A
nonexistent-zone call correctly returned `success=False`.

Original finding kept below for the reasoning trail.

`skill_executor_node._get_zone` (when a zone isn't in its local cache) does:

```python
self.set_parameters([rclpy.Parameter("query_name", value=name)])
if self._zone_get_cli.wait_for_service(timeout_sec=3.0):
    fut = self._zone_get_cli.call_async(Trigger.Request())
```

`self` here is the **`skill_executor` node itself**. `set_parameters()`
only ever sets a parameter on the node you call it on — there is no
mechanism in ROS2 by which setting a local parameter becomes visible to a
different node (`zone_server`) just because both belong to the same
process tree. `zone_server._get_zone_cb` then reads
`self.get_parameter_or("query_name", None)` — `self` there is the
`zone_server` node, reading its **own** `query_name` parameter, which
nothing ever sets. This is a same-name-different-node parameter that never
gets connected.

Practical effect: `_get_zone_cb` will always see `query_name` as unset
(`None`), and `_get_zone` will always get back
`"Zone '<name>' not found. Available: ..."`, unless the zone happened to
already be in `skill_executor`'s **local** YAML cache
(`zones_file` param) — meaning `zone_server` as a remote lookup path is, as
currently wired, dead code that always fails, silently falling through to
"zone not found" rather than raising a clear error about the broken
mechanism.

The code comments in `zone_server.py` already flag this as a known
workaround ("A cleaner approach would be custom srv, but that needs a msgs
pkg... Simplest correct approach without extra msgs pkg: two services") —
but the two-services approach as implemented doesn't achieve what the
comment describes, because it still requires setting a parameter on a
*different* node, which needs a real parameter client
(`rclpy.parameter_client.AsyncParameterClient` targeting
`/zone_server/set_parameters`), not `self.set_parameters()`. The
lowest-effort real fix is what the comment already gestures at: a small
custom `.srv` (e.g. `GetZone.srv` with `string name` request / `bool
success`, `string zone_yaml` response) in a `robot_zones_msgs` package —
same pattern `skill_msgs` already established for `RunPolicy.action`.

This is exactly the fix applied above — `robot_zones_msgs/srv/GetZone.srv`,
used by both `zone_server.py` and `skill_executor_node.py`.

## What's confirmed working today (not new findings, just re-verified while writing this)

- Nav2 cancel-goal call in `bridge_node._cancel_nav2` — fire-and-forget,
  matches the documented "best effort" comment, no bug found here.
- `sts3215_node` lifecycle transition calls — correct service names and
  transition IDs (`Transition.TRANSITION_DEACTIVATE` /
  `TRANSITION_ACTIVATE`), with reasonable timeout/warn-and-continue
  behavior on failure.
- `RunPolicy.action`'s 15D action-space framing matches `ARCHITECTURE.md`
  §3's description (12 arm joints + 3 base velocity, lift excluded/
  pre-positioned) — consistent across both docs.
