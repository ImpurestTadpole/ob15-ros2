# Zones, Skill Executor, and Behavior Trees

This document covers the orchestration layer that sits between navigation and policy execution: zone definitions, the zone server, the behavior tree skill executor.

> **Prerequisites**: Stage 1 mapping complete, Stage 2 zone definitions started. Read `architecture.md` for the action authority model. Phase 3 (navigation) must be working before this layer adds value.

---

## What This Layer Does

Three connected systems working together:

1. **2D map**: what Nav2 consumes for path planning (mandatory for navigation)
2. **3D awareness**: workspace queries and 3D-derived costmap layer (mandatory for manipulation)
3. **Semantic zones**: labeled regions with task metadata, parking poses, policies (mandatory for task-aware behavior)

Don't try to encode zones in the map itself — keep them in a separate YAML file consumed by a dedicated zone server.

---

## Costmap Architecture

Nav2 plans on 2D occupancy; the D435i contributes a 3D voxel layer for tabletop obstacles the lidar misses. Already covered in `navigation.md`. Key takeaway for this document: the **voxel layer** (`min_obstacle_height: 0.05`, `max_obstacle_height: 1.8`) prevents the robot from trying to drive under tables.

For manipulation, query the 3D point cloud directly via a separate node — Nav2's costmap is too coarse for "is something on the counter?"

---

## Zone Definitions

Zones live in `apartment_zones.yaml` at the root of the maps directory. The zone server loads this on startup.

### Full Schema

```yaml
zones:
  # Manipulation zone (most common type)
  - name: kitchen_counter
    type: manipulation
    parking_pose:
      x: 2.34
      y: 1.10
      yaw: 0.0           # facing the counter
    workspace_volume:
      min: [2.10, 0.85, 0.85]   # xyz in map frame
      max: [2.80, 1.45, 1.10]
    lift_height_mm: 850
    head_pan_deg: 0
    head_tilt_deg: -25
    lighting:
      typical_lux: 300
      direction: overhead
    policies:
      pick: "YourUser/molmoact2_kitchen_counter_v3"
      place: "YourUser/act_kitchen_place_v2"
    expected_objects: ["mug", "plate", "bowl", "utensil"]
  
  # Navigation-only zone (no manipulation here)
  - name: living_room_floor
    type: navigation_only
    bounds_2d: [[5.0, 0.0], [8.0, 0.0], [8.0, 3.0], [5.0, 3.0]]
  
  # Passage zone (constrained motion through a doorway)
  - name: doorway_kitchen
    type: passage
    bounds_2d: [[1.8, 1.5], [2.2, 1.5], [2.2, 2.0], [1.8, 2.0]]
    constraints:
      max_speed: 0.2
      no_arm_extension: true
  
  # Charging zone (NEW in architecture v2)
  - name: charging_station
    type: charging
    parking_pose: { x: 0.0, y: 0.0, yaw: 0.0 }
    docking_pose: { x: 0.05, y: 0.0, yaw: 0.0 }
    charging_behavior:
      approach_speed: 0.05
      contact_detection: current_draw    # or 'limit_switch'
      timeout_s: 30
```

### Why Per-Zone Policies Matter

At your 150-300 episode budget per task per zone, you can't train a generalist. You can train specialists. Each zone has its own lighting, surface heights, expected objects. A policy trained on kitchen-counter data will fail on the dining table, and vice versa.

The behavior tree routes each task to the appropriate zone-specialist policy.

---

## Zone Server Node

ROS2 node that owns the YAML and exposes services. Skeleton:

```python
# robot_zones/robot_zones/zone_server_node.py
import rclpy
from rclpy.node import Node
import yaml

from robot_zones_msgs.srv import (
    GetZoneByName, GetZoneAtPose, ListZones, GetPolicyForZone
)

class ZoneServer(Node):
    def __init__(self):
        super().__init__('zone_server')
        self.declare_parameter('zones_file', '')
        zones_path = self.get_parameter('zones_file').value
        
        with open(zones_path) as f:
            self.config = yaml.safe_load(f)
        self.zones_by_name = {z['name']: z for z in self.config['zones']}
        
        self.create_service(GetZoneByName, 'zones/get_by_name', self._on_get_by_name)
        self.create_service(GetZoneAtPose, 'zones/get_at_pose', self._on_get_at_pose)
        self.create_service(ListZones, 'zones/list', self._on_list)
        self.create_service(GetPolicyForZone, 'zones/get_policy', self._on_get_policy)
    
    def _on_get_by_name(self, request, response):
        zone = self.zones_by_name.get(request.zone_name)
        if zone is None:
            response.found = False
            return response
        response.found = True
        response.zone = self._zone_to_msg(zone)
        return response
    
    def _on_get_at_pose(self, request, response):
        """Find which zone contains a given 3D point."""
        p = request.point
        for zone in self.config['zones']:
            if zone['type'] == 'manipulation':
                vol = zone['workspace_volume']
                if (vol['min'][0] <= p.x <= vol['max'][0] and
                    vol['min'][1] <= p.y <= vol['max'][1] and
                    vol['min'][2] <= p.z <= vol['max'][2]):
                    response.found = True
                    response.zone = self._zone_to_msg(zone)
                    return response
            elif zone['type'] == 'navigation_only' and 'bounds_2d' in zone:
                if self._point_in_polygon((p.x, p.y), zone['bounds_2d']):
                    response.found = True
                    response.zone = self._zone_to_msg(zone)
                    return response
        response.found = False
        return response
    
    def _on_get_policy(self, request, response):
        zone = self.zones_by_name.get(request.zone_name)
        if zone is None or 'policies' not in zone:
            response.found = False
            return response
        policy_id = zone['policies'].get(request.skill_type)
        if policy_id is None:
            response.found = False
            return response
        response.found = True
        response.policy_path = policy_id
        return response
    
    def _point_in_polygon(self, point, polygon) -> bool:
        """Standard ray-casting algorithm."""
        x, y = point
        inside = False
        n = len(polygon)
        for i in range(n):
            x1, y1 = polygon[i]
            x2, y2 = polygon[(i + 1) % n]
            if ((y1 > y) != (y2 > y)) and \
               (x < (x2 - x1) * (y - y1) / (y2 - y1) + x1):
                inside = not inside
        return inside
```

Approximately 300 lines for the full node.

---

## Workspace Check Node

For "is the workspace clear?" or "is the target object present?" queries:

```python
# robot_zones/robot_zones/workspace_check_node.py
class WorkspaceCheckNode(Node):
    """Verifies a zone's workspace volume is occupied or unoccupied as expected."""
    
    def __init__(self):
        super().__init__('workspace_check')
        self.create_subscription(
            PointCloud2, '/rtabmap/cloud_map',
            self._on_cloud, 1
        )
        self.latest_cloud = None
        self.create_service(CheckWorkspace, 'workspace/check', self._on_check)
    
    def _on_check(self, request, response):
        if self.latest_cloud is None:
            response.ok = False
            response.reason = "no point cloud yet"
            return response
        
        points = self._count_points_in_box(
            self.latest_cloud, request.workspace_min, request.workspace_max
        )
        if points > request.expected_baseline + request.threshold:
            response.ok = True
            response.has_object = True
        else:
            response.ok = True
            response.has_object = False
        return response
```

Use case: "place the mug on the counter" → after execution, verify a new object was added to the workspace.

---

## Behavior Tree Architecture

Two BT choices:

**Nav2's internal BT**: extend it to include manipulation. Don't do this — couples concerns and breaks modularity.

**Dedicated skill executor BT**: separate node, calls Nav2 via action client, calls bridge for policy, calls zone server. Do this.

### Why BehaviorTree.CPP

- ROS2 integration (BehaviorTree.ROS2 package)
- XML tree structure, viewable in Groot2
- Tick-based execution model
- Same library Nav2 uses internally
- Custom leaves in C++ or Python

### Directory Structure

```
robot_ws/src/
├── skill_executor/
│   ├── skill_executor/
│   │   ├── skill_executor_node.py
│   │   ├── bt_loader.py
│   │   └── bt_nodes/
│   │       ├── navigate_to_zone.py
│   │       ├── set_lift_height.py
│   │       ├── set_pan_tilt.py
│   │       ├── verify_workspace_clear.py
│   │       ├── verify_workspace_has_object.py
│   │       ├── invoke_policy.py         # NOT invoke_arm_policy
│   │       ├── return_to_travel_pose.py
│   │       ├── dock_to_charger.py       # NEW
│   │       └── undock_from_charger.py   # NEW
│   ├── behavior_trees/
│   │   ├── primitives/
│   │   ├── skills/
│   │   │   ├── pick_object.xml
│   │   │   ├── place_object.xml
│   │   │   ├── pickup_clothes.xml      # whole-body skill
│   │   │   └── reach_high_shelf.xml    # whole-body skill
│   │   └── tasks/
│   │       ├── fetch_object.xml
│   │       └── return_to_charger.xml   # NEW
│   ├── config/
│   │   └── skill_library.yaml
│   └── package.xml
```

### Example Skill BT: pick_object.xml

```xml
<root BTCPP_format="4">
  <BehaviorTree ID="PickObject">
    <Sequence>
      <GetZoneByName zone_name="{target_zone}" zone_info="{zone}" />
      
      <NavigateToZone zone="{zone}" timeout_s="60.0" />
      <CheckPoseTolerance target_pose="{zone.parking_pose}" 
                          tolerance_m="0.10" tolerance_rad="0.15" />
      
      <SetLiftHeight height_mm="{zone.lift_height_mm}" timeout_s="5.0" />
      <SetPanTilt pan_deg="{zone.head_pan_deg}" tilt_deg="{zone.head_tilt_deg}" />
      
      <VerifyWorkspaceHasObject zone="{zone}"
                                 expected_object="{target_object}"
                                 timeout_s="2.0" />
      
      <GetPolicyForZone zone_name="{target_zone}"
                        skill_type="pick"
                        policy_path="{policy_path}" />
      
      <InvokePolicy policy_path="{policy_path}"
                    task_description="pick up the {target_object}"
                    timeout_s="20.0" />
      
      <VerifyWorkspaceClear zone="{zone}" tolerance="2.0" timeout_s="2.0" />
      <ReturnToTravelPose />
    </Sequence>
  </BehaviorTree>
</root>
```

Notice: `InvokePolicy` (not `InvokeArmPolicy`). Action space is uniformly 18D per architecture v2.

### Example Composed Task: fetch_object.xml

```xml
<root BTCPP_format="4">
  <BehaviorTree ID="FetchObject">
    <Sequence>
      <SubTree ID="PickObject" 
               target_zone="{source_zone}"
               target_object="{target_object}" />
      
      <NavigateToZone zone_name="{destination_zone}" timeout_s="60.0" />
      
      <SubTree ID="PlaceObject"
               target_zone="{destination_zone}"
               target_object="{target_object}" />
    </Sequence>
  </BehaviorTree>
</root>
```

Reuse primitives. Keep the tree library small.

### Custom BT Leaf: NavigateToZone

```python
# skill_executor/bt_nodes/navigate_to_zone.py
import py_trees
import py_trees_ros
from rclpy.action import ActionClient
from nav2_msgs.action import NavigateToPose
from robot_zones_msgs.srv import GetZoneByName

class NavigateToZone(py_trees.behaviour.Behaviour):
    """BT leaf navigating to a zone's parking pose."""
    
    def __init__(self, name='NavigateToZone'):
        super().__init__(name)
        self.zone_name_key = 'target_zone'
        self.action_client = None
        self.zone_client = None
        self.goal_handle = None
    
    def setup(self, **kwargs):
        node = kwargs['node']
        self.action_client = ActionClient(node, NavigateToPose, 'navigate_to_pose')
        self.zone_client = node.create_client(GetZoneByName, 'zones/get_by_name')
    
    def initialise(self):
        zone_name = self.blackboard.get(self.zone_name_key)
        request = GetZoneByName.Request()
        request.zone_name = zone_name
        # ... handle async, send Nav2 goal ...
        self.goal_sent = False
    
    def update(self):
        if not self.goal_sent:
            return py_trees.common.Status.RUNNING
        if self._is_nav_complete():
            return (py_trees.common.Status.SUCCESS if self._nav_succeeded()
                    else py_trees.common.Status.FAILURE)
        return py_trees.common.Status.RUNNING
    
    def terminate(self, new_status):
        if self.goal_handle is not None and \
           new_status != py_trees.common.Status.SUCCESS:
            self.goal_handle.cancel_goal_async()
```

### Custom BT Leaf: InvokePolicy

```python
# skill_executor/bt_nodes/invoke_policy.py
class InvokePolicy(py_trees.behaviour.Behaviour):
    """BT leaf calling the lerobot_bridge action server.
    
    Action space is 18D per architecture v2. This single leaf handles
    all policies regardless of how many dimensions they actively use.
    """
    
    def setup(self, **kwargs):
        node = kwargs['node']
        self.action_client = ActionClient(node, RunArmPolicy, 'run_arm_policy')
    
    def initialise(self):
        policy_path = self.blackboard.get('policy_path')
        task = self.blackboard.get('task_description')
        timeout = self.blackboard.get('timeout_s', 30.0)
        
        goal = RunArmPolicy.Goal()
        goal.policy_name = self._policy_name_from_path(policy_path)
        goal.pretrained_path = policy_path
        goal.task_description = task
        goal.timeout_s = timeout
        
        self.goal_future = self.action_client.send_goal_async(goal)
        self.result_future = None
    
    def update(self):
        if self.result_future is None:
            if self.goal_future.done():
                handle = self.goal_future.result()
                if not handle.accepted:
                    return py_trees.common.Status.FAILURE
                self.result_future = handle.get_result_async()
            return py_trees.common.Status.RUNNING
        if self.result_future.done():
            result = self.result_future.result().result
            return (py_trees.common.Status.SUCCESS if result.success
                    else py_trees.common.Status.FAILURE)
        return py_trees.common.Status.RUNNING
```

### Custom BT Leaves: Charger (Optional)

```python
# skill_executor/bt_nodes/dock_to_charger.py
# Uses AprilTag servoing for precision alignment with the wireless charger.
# Wireless charging requires sub-cm alignment which odometry alone cannot deliver.

class DockToCharger(py_trees.behaviour.Behaviour):
    """Servos onto charging pad using AprilTag detection from head camera.
    
    Flow:
    1. Robot has already navigated to the charging zone parking pose via Nav2.
    2. Head camera should see the charging station's AprilTag.
    3. Servo base velocity to align tag at target offset.
    4. Stop when charge current rises (wireless coupling engaged).
    """
    
    def setup(self, **kwargs):
        node = kwargs['node']
        self.cmd_vel_pub = node.create_publisher(Twist, '/cmd_vel', 10)
        self.tag_sub = node.create_subscription(
            AprilTagDetectionArray, '/apriltag_detections',
            self._on_tags, 10
        )
        self.battery_sub = node.create_subscription(
            BatteryState, '/battery/state', self._on_battery, 10
        )
        self.charge_current = 0.0
        self.latest_tag_pose = None  # geometry_msgs/Pose in camera frame
        # Target tag pose in camera frame at "fully docked" position.
        # Calibrate this once: drive to known good dock, record tag pose.
        self.target_tag_pose = self._load_target_pose()
        self.start_time = None
    
    def _on_tags(self, msg):
        # Find charging station's tag (id from zone config)
        for det in msg.detections:
            if det.id == self.charging_tag_id:  # e.g. 0 from apartment_zones.yaml
                self.latest_tag_pose = det.pose.pose.pose
                return
        self.latest_tag_pose = None
    
    def _on_battery(self, msg):
        self.charge_current = msg.current
    
    def initialise(self):
        self.start_time = time.time()
    
    def update(self):
        # Check timeout
        if time.time() - self.start_time > self.timeout_s:  # e.g. 30s
            self._stop()
            return py_trees.common.Status.FAILURE
        
        # Need tag visible
        if self.latest_tag_pose is None:
            # Lost the tag — try slow back-up search? Or fail.
            self._stop()
            return py_trees.common.Status.FAILURE
        
        # Compute error: where is the tag vs. where we want it?
        dx = self.latest_tag_pose.position.x - self.target_tag_pose.position.x
        dy = self.latest_tag_pose.position.y - self.target_tag_pose.position.y
        dz = self.latest_tag_pose.position.z - self.target_tag_pose.position.z
        
        # Servo (camera frame: z forward, x right, y down per REP 103)
        twist = Twist()
        twist.linear.x = self._clip(-0.3 * dz, -0.05, 0.05)   # forward = reduce dz
        twist.linear.y = self._clip(-0.3 * dx, -0.05, 0.05)   # sideways
        # Optionally angular.z from tag orientation; small contribution
        
        self.cmd_vel_pub.publish(twist)
        
        # Check engagement: charge current rising above threshold
        # Wireless coupling produces measurable current within ~10-20mm of alignment
        if self.charge_current > self.charge_threshold_a:  # e.g. 0.3A
            self._stop()
            return py_trees.common.Status.SUCCESS
        
        return py_trees.common.Status.RUNNING
    
    def _stop(self):
        self.cmd_vel_pub.publish(Twist())
    
    def _clip(self, val, lo, hi):
        return max(lo, min(hi, val))
```

**Why AprilTag and not odometry**: odometry has cumulative drift over a day of operation; wireless charging needs sub-cm alignment for reasonable efficiency. A single AprilTag observation gives absolute pose to sub-cm precision. See `hardware_decisions.md` for the full reasoning.

**Configuration in zones**:

```yaml
# In apartment_zones.yaml
zones:
  - name: charging_station
    type: charging
    parking_pose: { x: 0.0, y: 0.0, yaw: 0.0 }
    apriltag_id: 0
    apriltag_size_m: 0.10              # 10cm printed tag
    target_tag_pose_in_camera:           # captured during initial calibration
      position: { x: 0.0, y: -0.02, z: 0.35 }
      orientation: { x: 0, y: 0, z: 0, w: 1 }
    charge_threshold_a: 0.3              # amps; calibrate per receiver hardware
```

Similar pattern for `UndockFromCharger` — drive backward 30cm before any other motion. AprilTag not needed for undock (direction is unambiguous).

---

## Skill Executor Node

Top-level node owning the BT runtime:

```python
# skill_executor/skill_executor_node.py
class SkillExecutorNode(Node):
    def __init__(self):
        super().__init__('skill_executor')
        self.declare_parameter('bt_directory', '')
        self.declare_parameter('skill_library_yaml', '')
        
        self.bt_dir = self.get_parameter('bt_directory').value
        self.skill_library = self._load_skill_library()
        
        self.skill_server = ActionServer(
            self, ExecuteSkill, 'execute_skill',
            execute_callback=self._execute_skill,
        )
        self.task_server = ActionServer(
            self, ExecuteTask, 'execute_task',
            execute_callback=self._execute_task,
        )
        
        self.active_tree = None
    
    async def _execute_skill(self, goal_handle):
        request = goal_handle.request
        bt_path = self.skill_library.get(request.skill_name)
        if bt_path is None:
            goal_handle.abort()
            return ExecuteSkill.Result(
                success=False,
                failure_reason=f'Unknown skill: {request.skill_name}',
            )
        
        tree = load_tree_from_xml(self.bt_dir, bt_path)
        tree.blackboard.set('target_zone', request.target_location)
        tree.blackboard.set('target_object', request.target_object)
        tree.blackboard.set('destination_zone', request.destination)
        
        tree.setup(node=self, timeout=10.0)
        self.active_tree = tree
        
        while rclpy.ok():
            if goal_handle.is_cancel_requested:
                tree.shutdown()
                goal_handle.canceled()
                return ExecuteSkill.Result(success=False, failure_reason='canceled')
            
            tree.tick()
            status = tree.root.status
            
            if status == py_trees.common.Status.SUCCESS:
                goal_handle.succeed()
                return ExecuteSkill.Result(success=True)
            if status == py_trees.common.Status.FAILURE:
                goal_handle.abort()
                return ExecuteSkill.Result(
                    success=False,
                    failure_reason=self._collect_failure_info(tree),
                )
            
            await self._sleep(0.05)  # 20Hz tick rate
```

20Hz tick rate is plenty — BT decisions are higher-level than control loops.

### Skill Library YAML

```yaml
skills:
  pick_from_counter:
    behavior_tree: skills/pick_object.xml
    policy_type: act
    # No action_mode field — 18D uniformly
    
  pickup_clothes:
    behavior_tree: skills/pickup_clothes.xml
    policy_type: act_or_molmoact2
    # Whole-body coordinated; policy uses all 18 dims actively
    
  return_to_charger:
    behavior_tree: tasks/return_to_charger.xml
    # No policy — pure ROS2 sequence (navigate + dock)
```

---

## Operational Flow Example

End-to-end for "Hey robot, grab the mug from the kitchen counter":

```
Voice intent → ExecuteTask: skill=fetch, source_zone=kitchen_counter, target_object=mug
  ↓
Skill executor loads fetch_object.xml
  ↓
First sub-tree: PickObject(target_zone=kitchen_counter)
  ↓
GetZoneByName → returns zone with policies['pick']='YourUser/policy_v3'
  ↓
NavigateToZone uses zone.parking_pose → Nav2 → robot drives to (2.34, 1.10, 0.0)
  ↓
SetLiftHeight uses zone.lift_height_mm=850 → ROS2 action → lift reaches 850mm
  ↓
SetPanTilt → head looks at counter
  ↓
GetPolicyForZone → resolves zone-specific policy path
  ↓
InvokePolicy (18D action space) → bridge → policy runs
  ↓
(Per architecture v2: Nav2 dormant; bridge publishes /cmd_vel directly)
  ↓
Policy completes → VerifyWorkspaceClear (object successfully picked up?)
  ↓
ReturnToTravelPose → arms tucked
```

---

## What NOT to Put in the BT

- **Low-level control loops**: BTs call services/actions, not PID loops
- **Long-horizon planning**: if your task needs >10 BT steps, the BT is too low-level
- **Persistent memory**: BTs are stateless between executions; use a separate world-state node
- **Inference logic**: the BT calls policies, doesn't decide what objects are present

The BT is a coordinator, not a brain. Keep it thin.

---

## Testing Strategy

Three layers:

**Unit tests for BT leaves**: mock the ROS2 actions/services, verify RUNNING/SUCCESS/FAILURE transitions

**Integration tests with mock subsystems**: mock Nav2, mock bridge, mock zone server, run real BTs against mocks. Catches the majority of orchestration bugs without hardware.

**Hardware integration tests**: real robot, real sensors, scripted scenarios. Expensive, run sparingly.

Don't skip integration tests with mocks. They're cheap and catch most BT bugs.

---

## What Has to Be Built

| Package | Lines | Purpose |
|---|---|---|
| `robot_zones` | ~400 | Zone server + workspace check |
| `robot_zones_msgs` | ~50 | Services and ZoneInfo message |
| `skill_executor` | ~300 (node) + ~1000 (BT leaves) | BT runtime |
| `skill_msgs` | ~30 | ExecuteSkill/ExecuteTask actions |

Plus 4-6 BT XML files (~250 lines total) and configurations.

**Total: ~2000 lines of new code**, plus configs. 4-6 weeks focused work.

---

## Build Order

1. Zone server with minimal `apartment_zones.yaml` (one or two zones)
2. NavigateToZone BT leaf, integrated with Nav2
3. Test that basic flow before adding manipulation
4. Add SetLiftHeight, SetPanTilt leaves
5. Add InvokePolicy leaf with stub bridge
6. Wire in real bridge
7. Build out additional skills and tasks
8. Optional: add charger BT primitives

Each step is independently testable.

---

## Verification Gates

Phase 5 Definition of Done:

- [ ] 3-5 arms-style skills working with >70% success rate (Gate 5.3)
- [ ] At least 1 whole-body skill (clothes pickup) with >50% success (Gate 5.5)
- [ ] Multi-skill composition (fetch task) works (Gate 5.4)
- [ ] (Optional) Charger zone working (Gate 5.6)

See `verification_gates.md` for full test procedures.