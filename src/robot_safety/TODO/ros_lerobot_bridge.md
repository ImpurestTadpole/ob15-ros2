# ROS2 ↔ LeRobot Bridge

The single most architecturally significant component: how 18-dimensional policy actions get from a Python 3.12 LeRobot environment, over the network, into Python 3.10 ROS2 control loops. This is also where the Nav2-bypass safety model lives.

> **Prerequisites**: ROS2 workspace working (Phase 2). LeRobot conda env installed. Read `architecture.md` for the action authority model and canonical 18D joint order.

---

## Three Processes, Two Machines

```
┌─────────── Jetson ────────────┐
│ Process 1: ROS2 bridge node    │
│   Python 3.10, system ROS2     │
│   Reads sensors, publishes     │
│   /cmd_vel + JointTrajectory   │
│   Action server: run_arm_policy│
│              ▲                  │
│              │ localhost gRPC :9090
│              ▼                  │
│ Process 2: LeRobot wrapper      │
│   Python 3.12 conda            │
│   Translates obs/action formats │
│   Network gRPC client → 3090 Ti │
└──────────────│──────────────────┘
               │ network gRPC :8080
               ▼
┌──── 3090 Ti machine ────────┐
│ Process 3: policy_server     │
│   lerobot.async_inference    │
│   (already in fork)          │
└──────────────────────────────┘
```

**You build Processes 1 and 2.** Process 3 already exists in the fork. The protocol between 2 and 3 also exists (LeRobot's own gRPC).

Real work: the localhost protocol between Processes 1 and 2, plus implementations on each side.

---

## The Localhost Protocol

Single source of truth: `proto/local_bridge.proto`. Generate stubs for both Python versions.

```protobuf
// robot_ws/src/robot_lerobot_bridge/proto/local_bridge.proto

syntax = "proto3";
package robot_bridge;

import "google/protobuf/empty.proto";

service LocalBridge {
  rpc StartPolicy(StartPolicyRequest) returns (StartPolicyResponse);
  rpc StopPolicy(google.protobuf.Empty) returns (StopPolicyResponse);
  rpc GetStatus(google.protobuf.Empty) returns (StatusResponse);
  rpc Inference(stream Observation) returns (stream ActionChunk);
}

message StartPolicyRequest {
  string policy_name = 1;
  string task_description = 2;
  string pretrained_path = 3;
  int32 chunk_size = 4;        // actions per chunk
  int32 chunk_threshold = 5;   // when to request next chunk
}

message StartPolicyResponse {
  bool ok = 1;
  string error_message = 2;
}

message StatusResponse {
  enum State { IDLE = 0; LOADING = 1; READY = 2; RUNNING = 3; ERROR = 4; }
  State state = 1;
  string policy_name = 2;
  string error_message = 3;
}

message Observation {
  map<string, bytes> images_jpeg = 1;  // Encoded JPEGs by camera name
  repeated float state = 2;            // 18 floats in canonical order
  map<string, FloatArray> auxiliary = 3;  // Tactile, force, etc.
  double timestamp = 4;
}

message FloatArray {
  repeated float values = 1;
  repeated int32 shape = 2;
}

message ActionChunk {
  repeated FloatArray actions = 1;  // Each action: 18 floats
  float dt = 2;                     // Time between actions (s)
  uint64 chunk_id = 3;
}
```

No `ActionMode` field — action space is uniformly 18D per architecture v2.

Generate stubs:

```bash
# In Python 3.10 (system, ROS2-compatible)
python -m grpc_tools.protoc \
    --proto_path=./proto \
    --python_out=./robot_lerobot_bridge \
    --grpc_python_out=./robot_lerobot_bridge \
    ./proto/local_bridge.proto

# In Python 3.12 (conda activate lerobot)
python -m grpc_tools.protoc \
    --proto_path=./proto \
    --python_out=../lerobot_wrapper \
    --grpc_python_out=../lerobot_wrapper \
    ./proto/local_bridge.proto
```

Two stub sets from one proto file.

---

## The 18D Canonical Joint Order

The state vector indices are **invariant across the system**:

```
0-5:   left_arm (shoulder_pan, shoulder_lift, elbow_flex, wrist_flex, wrist_roll, gripper)
6-11:  right_arm (shoulder_pan, shoulder_lift, elbow_flex, wrist_flex, wrist_roll, gripper)
12:    head_pan
13:    head_tilt
14:    base x.vel (m/s)
15:    base y.vel (m/s)
16:    base theta.vel (rad/s)
17:    gantry.height_mm (absolute mm)
```

**Hardcode this order in one place, import everywhere it's needed.** A swap of any two indices causes silent action mis-routing.

Bridge routes by index range:
- Indices 0-13 → ROS2 trajectory controllers
- Indices 14-16 → `/cmd_vel` topic
- Index 17 → lift action server

---

## Process 1: ROS2 Bridge Node

Responsibilities:

- Subscribe to synchronized camera + joint state messages
- Provide ROS2 action server (`RunArmPolicy`)
- Cancel Nav2 goals at policy start; route base commands directly
- gRPC client to Process 2 over localhost
- Publish `JointTrajectory` + `/cmd_vel` + lift commands

```python
# robot_ws/src/robot_lerobot_bridge/robot_lerobot_bridge/bridge_node.py

import threading, queue
from collections import deque
from typing import Optional

import grpc
import rclpy
from rclpy.node import Node
from rclpy.action import ActionServer
from rclpy.callback_groups import ReentrantCallbackGroup, MutuallyExclusiveCallbackGroup

import message_filters
from sensor_msgs.msg import Image, JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from geometry_msgs.msg import Twist
from cv_bridge import CvBridge
import cv2

from action_msgs.srv import CancelGoal
from . import local_bridge_pb2 as bridge_pb2
from . import local_bridge_pb2_grpc as bridge_pb2_grpc
from skill_msgs.action import RunArmPolicy


class LeRobotBridgeNode(Node):
    """ROS2 ↔ LeRobot bridge with 18D action space and Nav2 bypass."""
    
    def __init__(self):
        super().__init__('lerobot_bridge_node')
        
        # Configuration
        self.declare_parameter('lerobot_endpoint', 'localhost:9090')
        self.declare_parameter('camera_topics', [
            '/camera_head/color/image_raw',
            '/camera_left_wrist/image_raw',
            '/camera_right_wrist/image_raw',
        ])
        self.declare_parameter('joint_state_topic', '/joint_states')
        self.declare_parameter('arm_command_topic', '/arms/joint_trajectory')
        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        self.declare_parameter('lift_action_server', '/lift/set_height')
        
        # Safety limits enforced by the bridge (Nav2 bypass means these matter)
        self.declare_parameter('max_base_linear_vel', 0.3)   # m/s
        self.declare_parameter('max_base_angular_vel', 1.0)  # rad/s
        self.declare_parameter('lift_range_mm', [0, 575])
        
        # Canonical joint order (14 elements; base+lift routed separately)
        self.declare_parameter('expected_joint_order', [
            'left_arm_shoulder_pan', 'left_arm_shoulder_lift',
            'left_arm_elbow_flex', 'left_arm_wrist_flex',
            'left_arm_wrist_roll', 'left_arm_gripper',
            'right_arm_shoulder_pan', 'right_arm_shoulder_lift',
            'right_arm_elbow_flex', 'right_arm_wrist_flex',
            'right_arm_wrist_roll', 'right_arm_gripper',
            'head_pan', 'head_tilt',
        ])
        
        self.declare_parameter('sync_slop_ms', 33)
        self.declare_parameter('jpeg_quality', 85)
        
        # State
        self.policy_active = False
        self.state_lock = threading.Lock()
        self.cv_bridge = CvBridge()
        self.action_queue = deque(maxlen=2)
        self.action_lock = threading.Lock()
        
        # gRPC client
        endpoint = self.get_parameter('lerobot_endpoint').value
        self.grpc_channel = grpc.insecure_channel(endpoint)
        self.grpc_stub = bridge_pb2_grpc.LocalBridgeStub(self.grpc_channel)
        
        # Nav2 cancel client (for bypass)
        self.nav2_cancel_client = self.create_client(
            CancelGoal, '/navigate_to_pose/_action/cancel_goal'
        )
        
        # Callback groups
        self.obs_cb_group = ReentrantCallbackGroup()
        self.action_cb_group = MutuallyExclusiveCallbackGroup()
        
        # Setup
        self._setup_synchronizers()
        
        self.arm_pub = self.create_publisher(
            JointTrajectory, self.get_parameter('arm_command_topic').value, 10
        )
        self.cmd_vel_pub = self.create_publisher(
            Twist, self.get_parameter('cmd_vel_topic').value, 10
        )
        
        self.action_server = ActionServer(
            self, RunArmPolicy, 'run_arm_policy',
            execute_callback=self._execute_policy_callback,
            callback_group=self.action_cb_group,
        )
        
        # Action publishing timer (30Hz regardless of incoming chunks)
        self.create_timer(0.033, self._publish_next_action,
                          callback_group=self.action_cb_group)
        
        self.get_logger().info('LeRobot bridge node ready (18D action space)')
    
    def _setup_synchronizers(self):
        """ApproximateTimeSynchronizer on cameras + joint state."""
        camera_topics = self.get_parameter('camera_topics').value
        slop_s = self.get_parameter('sync_slop_ms').value / 1000.0
        
        camera_subs = [
            message_filters.Subscriber(self, Image, topic)
            for topic in camera_topics
        ]
        joint_sub = message_filters.Subscriber(
            self, JointState, self.get_parameter('joint_state_topic').value
        )
        
        self.sync = message_filters.ApproximateTimeSynchronizer(
            camera_subs + [joint_sub], queue_size=10, slop=slop_s
        )
        self.sync.registerCallback(self._synchronized_observation_callback)
    
    def _synchronized_observation_callback(self, *msgs):
        """All sensor messages synchronized → build 18D observation, send."""
        with self.state_lock:
            if not self.policy_active:
                return
        
        camera_topics = self.get_parameter('camera_topics').value
        camera_msgs = msgs[:len(camera_topics)]
        joint_msg = msgs[-1]
        
        try:
            obs = self._build_observation_proto(camera_msgs, camera_topics, joint_msg)
            self._send_observation(obs)
        except Exception as e:
            self.get_logger().error(f'Observation error: {e}')
    
    def _build_observation_proto(self, camera_msgs, camera_topics, joint_msg):
        """Build 18D observation. Note: indices 14-17 (base vel, lift) come
        from elsewhere — base velocities from /odom, lift from /lift/state."""
        obs = bridge_pb2.Observation()
        obs.timestamp = self.get_clock().now().nanoseconds / 1e9
        
        # JPEG-encode cameras
        quality = self.get_parameter('jpeg_quality').value
        for topic, msg in zip(camera_topics, camera_msgs):
            cam_name = self._topic_to_camera_name(topic)
            cv_img = self.cv_bridge.imgmsg_to_cv2(msg, desired_encoding='rgb8')
            success, encoded = cv2.imencode(
                '.jpg', cv2.cvtColor(cv_img, cv2.COLOR_RGB2BGR),
                [cv2.IMWRITE_JPEG_QUALITY, quality]
            )
            obs.images_jpeg[cam_name] = encoded.tobytes()
        
        # Build 18D state vector
        expected_order = self.get_parameter('expected_joint_order').value
        joint_dict = dict(zip(joint_msg.name, joint_msg.position))
        joint_array = [joint_dict.get(name, 0.0) for name in expected_order]
        
        # Append base velocities (cached from /odom subscriber)
        joint_array.extend([self._base_vx, self._base_vy, self._base_wz])
        # Append lift height (cached from /lift/state subscriber)
        joint_array.append(self._lift_mm)
        
        assert len(joint_array) == 18, f"State must be 18D, got {len(joint_array)}"
        obs.state.extend(joint_array)
        
        return obs
    
    def _topic_to_camera_name(self, topic: str) -> str:
        """Canonical camera key from ROS2 topic name."""
        if 'head' in topic: return 'head'
        if 'left_wrist' in topic: return 'left_wrist'
        if 'right_wrist' in topic: return 'right_wrist'
        return topic.split('/')[1]
    
    async def _execute_policy_callback(self, goal_handle):
        """ROS2 action callback when skill executor invokes a policy."""
        request = goal_handle.request
        
        # PHASE 1: Cancel Nav2 goals before policy starts
        await self._cancel_nav2_goals()
        # Wait briefly for /cmd_vel to settle
        stop_msg = Twist()
        self.cmd_vel_pub.publish(stop_msg)
        await self._sleep(0.5)
        
        # PHASE 2: Start the policy on the LeRobot side
        try:
            response = self.grpc_stub.StartPolicy(
                bridge_pb2.StartPolicyRequest(
                    policy_name=request.policy_name,
                    task_description=request.task_description,
                    pretrained_path=request.pretrained_path,
                    chunk_size=request.chunk_size or 30,
                    chunk_threshold=request.chunk_threshold or 8,
                ),
                timeout=30.0,
            )
            if not response.ok:
                goal_handle.abort()
                return RunArmPolicy.Result(success=False)
        except grpc.RpcError as e:
            self.get_logger().error(f'StartPolicy error: {e}')
            goal_handle.abort()
            return RunArmPolicy.Result(success=False)
        
        # PHASE 3: Open inference stream, run policy
        with self.state_lock:
            self.policy_active = True
        self._start_inference_stream()
        
        # PHASE 4: Wait for completion or timeout
        success = self._wait_for_completion(goal_handle, request.timeout_s or 30.0)
        
        # PHASE 5: Shutdown, send final stop
        with self.state_lock:
            self.policy_active = False
        self._stop_inference_stream()
        
        # Final stop for safety
        self.cmd_vel_pub.publish(Twist())
        
        try:
            self.grpc_stub.StopPolicy(bridge_pb2.Empty(), timeout=5.0)
        except grpc.RpcError:
            pass
        
        if success:
            goal_handle.succeed()
        else:
            goal_handle.abort()
        return RunArmPolicy.Result(success=success)
    
    async def _cancel_nav2_goals(self):
        """Critical: bypass Nav2 by cancelling any active goals."""
        if self.nav2_cancel_client.wait_for_service(timeout_sec=2.0):
            req = CancelGoal.Request()
            self.nav2_cancel_client.call_async(req)
            self.get_logger().info('Nav2 goals cancelled for policy execution')
    
    def _start_inference_stream(self):
        """Worker thread runs the bidirectional streaming RPC."""
        self._obs_queue = queue.Queue(maxsize=5)
        self._stream_stop = threading.Event()
        self._stream_thread = threading.Thread(target=self._stream_worker, daemon=True)
        self._stream_thread.start()
    
    def _stream_worker(self):
        def obs_iterator():
            while not self._stream_stop.is_set():
                try:
                    obs = self._obs_queue.get(timeout=0.1)
                    yield obs
                except queue.Empty:
                    continue
        
        try:
            action_iter = self.grpc_stub.Inference(obs_iterator())
            for action_chunk in action_iter:
                if self._stream_stop.is_set():
                    break
                self._enqueue_action_chunk(action_chunk)
        except grpc.RpcError as e:
            self.get_logger().error(f'Inference stream error: {e}')
    
    def _enqueue_action_chunk(self, chunk):
        """Push chunk into the publish queue (called from worker thread)."""
        with self.action_lock:
            new_queue = deque()
            for action_proto in chunk.actions:
                new_queue.append(list(action_proto.values))
            self.action_queue.clear()
            self.action_queue.append(new_queue)
    
    def _publish_next_action(self):
        """30Hz timer: route 18D action to appropriate subsystems."""
        with self.action_lock:
            if not self.action_queue or not self.action_queue[0]:
                return
            action = self.action_queue[0].popleft()
        
        if len(action) != 18:
            self.get_logger().error(f"Bad action dim: {len(action)} (expected 18)")
            return
        
        # Indices 0-13: arm + head joints
        self._publish_joint_trajectory(action[:14])
        
        # Indices 14-16: base velocities (with safety clipping)
        max_lin = self.get_parameter('max_base_linear_vel').value
        max_ang = self.get_parameter('max_base_angular_vel').value
        
        twist = Twist()
        twist.linear.x = max(-max_lin, min(max_lin, action[14]))
        twist.linear.y = max(-max_lin, min(max_lin, action[15]))
        twist.angular.z = max(-max_ang, min(max_ang, action[16]))
        self.cmd_vel_pub.publish(twist)
        
        # Index 17: lift height (clipped to range)
        lift_range = self.get_parameter('lift_range_mm').value
        target_mm = max(lift_range[0], min(lift_range[1], action[17]))
        self._send_lift_goal(target_mm)
    
    def _publish_joint_trajectory(self, joint_targets):
        """Publish 14 arm+head joints."""
        traj = JointTrajectory()
        traj.header.stamp = self.get_clock().now().to_msg()
        traj.joint_names = self.get_parameter('expected_joint_order').value
        point = JointTrajectoryPoint()
        point.positions = list(joint_targets)
        point.time_from_start.sec = 0
        point.time_from_start.nanosec = 33_000_000
        traj.points = [point]
        self.arm_pub.publish(traj)
    
    def _send_lift_goal(self, target_mm: float):
        """Send to lift action server (non-blocking)."""
        # Implementation: ActionClient call to /lift/set_height
        # ...
```

### Streaming RPC From ROS2 — Use Worker Thread + Queue

ROS2 callbacks are synchronous; gRPC streams are async. Two options to bridge:

**Option A: Worker thread + thread-safe queue.** ROS2 callbacks push to queue, worker thread runs streaming RPC. Action chunks come back, worker pushes to publish queue, timer callback consumes.

**Option B: `grpc.aio` with rclpy executor.** Cleaner in principle, fragile in practice.

**Use Option A.** Pattern shown above. Don't try Option B — `rclpy`'s async support has quirks.

---

## Process 2: LeRobot Wrapper

Runs in conda Python 3.12. Wraps `lerobot.async_inference.RobotClient`.

```python
# inference_runtime/lerobot_wrapper/wrapper_server.py
# Run: conda activate lerobot && python wrapper_server.py --policy-server <3090_ti>:8080

import logging, threading, queue
from concurrent import futures
from typing import Optional

import grpc
import numpy as np
import torch
from PIL import Image
import io

import local_bridge_pb2 as bridge_pb2
import local_bridge_pb2_grpc as bridge_pb2_grpc

from lerobot.async_inference.robot_client import RobotClient
from lerobot.async_inference.configs import RobotClientConfig

logger = logging.getLogger(__name__)


class LeRobotWrapperServicer(bridge_pb2_grpc.LocalBridgeServicer):
    """Bridges localhost gRPC (from ROS2) to LeRobot's RobotClient.
    
    LeRobot's RobotClient handles network gRPC to the policy_server,
    policy loading, action chunk receiving. Our job: translate observation
    formats and action formats between the bridge protocol and LeRobot's.
    """
    
    def __init__(self, policy_server_address: str):
        self.policy_server_address = policy_server_address
        self.robot_client: Optional[RobotClient] = None
        self.state = bridge_pb2.StatusResponse.IDLE
        self.lock = threading.Lock()
    
    def StartPolicy(self, request, context):
        with self.lock:
            try:
                self.state = bridge_pb2.StatusResponse.LOADING
                logger.info(f'Loading policy: {request.policy_name}')
                
                config = RobotClientConfig(
                    server_address=self.policy_server_address,
                    pretrained_name_or_path=request.pretrained_path,
                    task=request.task_description,
                    actions_per_chunk=request.chunk_size,
                    chunk_size_threshold=request.chunk_threshold,
                    robot=None,  # We feed observations manually
                )
                
                self.robot_client = RobotClient(config)
                self.robot_client.start()
                
                self.state = bridge_pb2.StatusResponse.READY
                return bridge_pb2.StartPolicyResponse(ok=True)
            except Exception as e:
                logger.exception('StartPolicy failed')
                self.state = bridge_pb2.StatusResponse.ERROR
                return bridge_pb2.StartPolicyResponse(ok=False, error_message=str(e))
    
    def StopPolicy(self, request, context):
        with self.lock:
            try:
                if self.robot_client is not None:
                    self.robot_client.stop()
                    self.robot_client = None
                self.state = bridge_pb2.StatusResponse.IDLE
                return bridge_pb2.StopPolicyResponse(ok=True)
            except Exception as e:
                return bridge_pb2.StopPolicyResponse(ok=False, error_message=str(e))
    
    def GetStatus(self, request, context):
        return bridge_pb2.StatusResponse(state=self.state)
    
    def Inference(self, observation_iterator, context):
        """Bidirectional streaming. Translates obs in / actions out."""
        if self.robot_client is None:
            context.abort(grpc.StatusCode.FAILED_PRECONDITION,
                         'No policy active. Call StartPolicy first.')
            return
        
        self.state = bridge_pb2.StatusResponse.RUNNING
        chunk_queue = queue.Queue(maxsize=4)
        stop_event = threading.Event()
        
        def receive_chunks():
            for chunk in self.robot_client.receive_action_chunks():
                if stop_event.is_set():
                    break
                chunk_queue.put(chunk)
        
        receiver = threading.Thread(target=receive_chunks, daemon=True)
        receiver.start()
        
        try:
            for obs_proto in observation_iterator:
                lerobot_obs = self._proto_to_lerobot_obs(obs_proto)
                self.robot_client.send_observation(lerobot_obs)
                
                while not chunk_queue.empty():
                    chunk = chunk_queue.get_nowait()
                    yield self._lerobot_chunk_to_proto(chunk)
        finally:
            stop_event.set()
            self.state = bridge_pb2.StatusResponse.READY
    
    def _proto_to_lerobot_obs(self, obs_proto) -> dict:
        """gRPC Observation → LeRobot observation dict."""
        observation = {}
        
        for cam_name, jpeg_bytes in obs_proto.images_jpeg.items():
            img = Image.open(io.BytesIO(jpeg_bytes))
            tensor = torch.from_numpy(np.array(img))
            observation[f'observation.images.{cam_name}'] = tensor
        
        state = torch.tensor(list(obs_proto.state), dtype=torch.float32)
        assert state.shape[0] == 18, f"State must be 18D, got {state.shape[0]}"
        observation['observation.state'] = state
        
        for key, fa in obs_proto.auxiliary.items():
            arr = np.array(list(fa.values), dtype=np.float32)
            if fa.shape:
                arr = arr.reshape(list(fa.shape))
            observation[f'observation.{key}'] = torch.from_numpy(arr)
        
        return observation
    
    def _lerobot_chunk_to_proto(self, chunk) -> bridge_pb2.ActionChunk:
        """LeRobot action chunk (tensor) → gRPC ActionChunk."""
        proto = bridge_pb2.ActionChunk()
        actions_np = chunk.cpu().numpy() if torch.is_tensor(chunk) else chunk
        for action_row in actions_np:
            assert len(action_row) == 18, f"Action must be 18D, got {len(action_row)}"
            fa = bridge_pb2.FloatArray()
            fa.values.extend(action_row.tolist())
            proto.actions.append(fa)
        proto.dt = 1.0 / 30.0
        return proto


def serve(policy_server_address: str, port: int = 9090):
    server = grpc.server(futures.ThreadPoolExecutor(max_workers=4))
    servicer = LeRobotWrapperServicer(policy_server_address)
    bridge_pb2_grpc.add_LocalBridgeServicer_to_server(servicer, server)
    server.add_insecure_port(f'[::]:{port}')
    server.start()
    logger.info(f'Wrapper listening on port {port}, policy server: {policy_server_address}')
    server.wait_for_termination()


if __name__ == '__main__':
    import argparse
    parser = argparse.ArgumentParser()
    parser.add_argument('--port', type=int, default=9090)
    parser.add_argument('--policy-server', type=str, required=True,
                        help='3090 Ti address, e.g., 192.168.1.10:8080')
    args = parser.parse_args()
    
    logging.basicConfig(level=logging.INFO,
                        format='%(asctime)s [%(levelname)s] %(message)s')
    serve(args.policy_server, args.port)
```

### Important Caveat

The code above assumes `RobotClient.send_observation()` and `receive_action_chunks()` methods. **Verify these names in your fork's actual `RobotClient`** before coding. The pattern is right; exact method names depend on the LeRobot version.

Two options if `RobotClient` requires a robot interface:

1. Pass a mock robot reading from your incoming observation queue
2. Bypass `RobotClient`, use the lower-level gRPC client directly

Decide based on the source you're looking at.

---

## ROS2 Action Definition

```
# skill_msgs/action/RunArmPolicy.action
# Note: kept the name RunArmPolicy for API compatibility, but this invokes
# the 18D policy uniformly regardless of which dimensions it actively uses.

# Goal
string policy_name              # e.g. "pickup_clothes_v3"
string task_description         # e.g. "pick up the clothes from the floor"
string pretrained_path          # e.g. "YourUser/policy_v3"
int32 chunk_size 30
int32 chunk_threshold 8
float32 timeout_s 30.0
---
# Result
bool success
string failure_reason
---
# Feedback
float32 progress
string status_message
```

---

## Launch File

```python
# robot_lerobot_bridge/launch/bridge.launch.py
import os
from launch import LaunchDescription
from launch.actions import ExecuteProcess
from launch_ros.actions import Node

def generate_launch_description():
    # LeRobot wrapper runs in its own Python environment
    lerobot_wrapper = ExecuteProcess(
        cmd=[
            os.path.expanduser('~/miniconda3/envs/lerobot/bin/python'),
            os.path.expanduser('~/code/inference_runtime/wrapper_server.py'),
            '--port', '9090',
            '--policy-server', '192.168.1.10:8080',  # 3090 Ti
        ],
        name='lerobot_wrapper',
        output='screen',
    )
    
    bridge_node = Node(
        package='robot_lerobot_bridge',
        executable='bridge_node',
        name='lerobot_bridge_node',
        parameters=[{
            'lerobot_endpoint': 'localhost:9090',
            'camera_topics': [
                '/camera_head/color/image_raw',
                '/camera_left_wrist/image_raw',
                '/camera_right_wrist/image_raw',
            ],
            'joint_state_topic': '/joint_states',
            'arm_command_topic': '/arms/joint_trajectory',
        }],
        output='screen',
    )
    
    return LaunchDescription([lerobot_wrapper, bridge_node])
```

Order matters: ROS2 launches the wrapper subprocess first, then the bridge node connects to it. For production, run wrapper under systemd as a separate service.

---

## The Silent Contract: What MUST Match

Three things must be exactly aligned across the bridge or you get silent action mis-routing:

### 1. Joint Order (18D)

The dataset, training, bridge, and trajectory controller must all use the same 18-element joint order. Hardcode in one place, import everywhere. A swap of two indices = silent mis-routing.

### 2. Camera Key Names

The policy was trained expecting `head`, `left_wrist`, `right_wrist`. Match exactly. `head_camera` vs `head` breaks things.

### 3. Action Units and Conventions

- Joint positions in **radians**
- Base velocities in **m/s** and **rad/s**
- Lift height in **mm absolute** (not delta)

Confirm the policy was trained with these conventions. A factor-of-π error here is silent and catastrophic.

---

## Testing Strategy

Before connecting to real hardware:

### Test 1: Mock LeRobot

```python
# robot_ws/src/robot_lerobot_bridge/test/test_bridge_mock_lerobot.py
class MockLeRobotWrapper(bridge_pb2_grpc.LocalBridgeServicer):
    def StartPolicy(self, request, context):
        return bridge_pb2.StartPolicyResponse(ok=True)
    
    def Inference(self, obs_iter, context):
        """Echo first 18 values of state as a single-step action."""
        for obs in obs_iter:
            chunk = bridge_pb2.ActionChunk()
            fa = bridge_pb2.FloatArray()
            fa.values.extend(obs.state[:18])
            chunk.actions.append(fa)
            yield chunk
```

Validates the ROS2 side end-to-end without needing real policy.

### Test 2: Mock ROS2

```python
# inference_runtime/lerobot_wrapper/test_wrapper_with_fake_obs.py
# Run the wrapper, send synthetic observations, verify forwarding to a
# real or mock policy server.
```

Validates Process 2 + 3 without ROS2.

These catch protocol mismatches before real-robot testing.

---

## Code Scope

| Component | Lines |
|---|---|
| `local_bridge.proto` | ~50 |
| `bridge_node.py` (Process 1) | ~500 (incl. Nav2 bypass and 18D routing) |
| `wrapper_server.py` (Process 2) | ~250 |
| Action definitions | ~10 |
| Launch + config | ~50 |
| Mock tests | ~150 |

**Total: ~1000 lines.** 2-3 week focused effort.

---

## Verification Before Trusting It

A few specific things to verify in your fork:

**RobotClient API**: confirm `send_observation()` and `receive_action_chunks()` exist with those names. If not, adapt the wrapper.

**Can RobotClient run without a real Robot?**: confirm `robot=None` works, or build a mock robot class. Highest-risk piece of the wrapper.

**Sync timing**: 33ms slop assumes camera publish rates are fast enough. If cameras run at 15Hz, increase slop.

**JPEG bandwidth**: three 480p images at 30Hz × 85% quality is ~3-5 MB/s. Comfortable on localhost; verify on your hardware.

---

## Verification Gates

Phase 4 Definition of Done (excerpt):

- [ ] Round-trip preserves 18D joint order exactly (Gate 4.2)
- [ ] Nav2 properly dormant during policy, resumes after (Gate 4.6)
- [ ] First policy >60% success on trained task (Gate 4.3)
- [ ] Inference latency <250ms round-trip (Gate 4.4)
- [ ] No memory leaks across 1+ hour (Gate 4.5)

See `verification_gates.md` for full procedures.
