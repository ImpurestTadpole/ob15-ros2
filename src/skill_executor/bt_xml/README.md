# ExecuteSkill behavior tree

`execute_skill.xml` is a BehaviorTree.CPP v3 design for the sequence
`skill_executor_node.py::_execute_cb` currently runs as hardcoded Python
(nav → optional lift → policy). It is not wired up yet — the node's module
docstring defers the BT.CPP migration until there are 3+ skills needing
different tree shapes. This file is the target shape for that migration.

## Tree structure

```
ReactiveFallback (EstopWatchdog)
├── EstopTripped                     [Condition]  /e_stop == true -> SUCCESS
└── Sequence (MainSequence)
    ├── GetZone                      [SyncActionNode]  robot_zones_msgs/GetZone
    ├── NavigateToPose                [nav2_behavior_tree builtin]
    ├── Fallback (OptionalLift)
    │   ├── Inverter(ZoneHasLift)     [Condition]  skip if zone has no lift_height_mm
    │   └── SetLiftHeight             [AsyncActionNode]  lerobot CLI subprocess
    ├── SelectPolicy                  [SyncActionNode]  policy_key -> policy_path
    └── RunPolicy                     [AsyncActionNode]  skill_msgs/RunPolicy action
```

`ReactiveFallback` re-ticks `EstopTripped` on every tick of the whole tree
(not just once at the start), so an E-stop raised mid-navigation or
mid-policy halts `MainSequence` immediately — BT.CPP's fallback semantics
halt any running child when an earlier sibling switches to SUCCESS. This is
the BT equivalent of subscribing `/e_stop` and calling `goal_handle.abort()`
from a callback, but expressed declaratively instead of as ad hoc
cancellation logic sprinkled through `_execute_cb`.

## Custom node plugins to write

Each maps to an existing method in `skill_executor_node.py` / `bridge_node.py`:

| BT node        | Backing code                                              | Type              |
|----------------|------------------------------------------------------------|-------------------|
| `GetZone`      | `SkillExecutorNode._get_zone()`                             | SyncActionNode    |
| `ZoneHasLift`  | `zone.get("lift_height_mm", 0)` truthiness                  | ConditionNode     |
| `SetLiftHeight`| `SkillExecutorNode._set_lift_height()`                       | AsyncActionNode   |
| `SelectPolicy` | policy_key lookup / first-policy fallback in `_execute_cb`   | SyncActionNode    |
| `RunPolicy`    | `SkillExecutorNode._run_policy()` (skill_msgs/RunPolicy)     | AsyncActionNode   |
| `EstopTripped` | subscribe `/e_stop` (std_msgs/Bool), published by `robot_safety::safety_monitor` | ConditionNode |

`NavigateToPose` reuses the stock `nav2_behavior_tree` plugin already
registered by Nav2's own BT navigator — no new node needed, same action
(`/navigate_to_pose`) skill_executor already calls.

Two implementation notes carried over from the current Python code:

- **`SetLiftHeight` must become async.** Today `_set_lift_height()` runs a
  blocking `subprocess.run(..., timeout=30.0)` inside an `async def`
  callback, so it blocks the executor for up to 30s regardless of cancel
  requests. As a BT node, implement it as an `AsyncActionNode` (or a
  `CoroActionNode`) so a tick-time `halt()` — triggered by the
  `EstopWatchdog` fallback — can actually kill the subprocess instead of
  waiting it out.
- **`RunPolicy` cancellation must reach the bridge.** `halt()` on the
  `RunPolicy` BT node should call the underlying rclpy action client's
  `cancel_goal_async()`, not just stop ticking — otherwise an E-stop mid-BT
  would stop the tree's bookkeeping but leave the bridge's policy subprocess
  running.

## Not yet modeled

Per the "3+ skills" threshold in the deferral note, this tree does not yet
need: per-zone approach strategies, nav retry/backoff, or multiple policies
chained within one zone visit. Add branches for those only once a real
second/third skill needs them — don't build in unused generality now.
