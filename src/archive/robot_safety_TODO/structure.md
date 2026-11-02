# Directory Structure

The complete directory layout across two machines (Jetson + 3090 Ti) and three Python environments (ROS2 3.10, LeRobot conda 3.12, server conda 3.12).

> Updated per architecture v2: single `xlerobot_full` robot class with 18D action space; charger components added as optional.

---

## On the Jetson (Robot Onboard)

```
/home/robot/
│
├── robot_ws/                                    # ROS2 workspace (Python 3.10)
│   ├── src/
│   │   ├── robot_description/                   # URDF, meshes
│   │   │   ├── urdf/
│   │   │   │   ├── robot.urdf.xacro             # Top-level composition
│   │   │   │   ├── arms/so101_arm.urdf.xacro
│   │   │   │   ├── grippers/
│   │   │   │   │   ├── gripper_interface.xacro
│   │   │   │   │   ├── so101_default_gripper.urdf.xacro
│   │   │   │   │   ├── pinc_open_adapter.urdf.xacro
│   │   │   │   │   └── parallel_gripper.urdf.xacro
│   │   │   │   ├── cameras/
│   │   │   │   │   ├── realsense_d435i.urdf.xacro
│   │   │   │   │   ├── realsense_d405.urdf.xacro
│   │   │   │   │   └── opencv_camera.urdf.xacro
│   │   │   │   ├── base/
│   │   │   │   │   ├── holonomic_base.urdf.xacro
│   │   │   │   │   └── lift_gantry.urdf.xacro
│   │   │   │   ├── sensors/
│   │   │   │   │   ├── ld06_lidar.urdf.xacro
│   │   │   │   │   └── icm20948_imu.urdf.xacro
│   │   │   │   └── common/                      # Macro helpers
│   │   │   │       ├── inertia_macros.xacro
│   │   │   │       ├── frame_macros.xacro
│   │   │   │       └── materials.xacro
│   │   │   ├── meshes/{arms,grippers,cameras,base,sensors}/
│   │   │   ├── config/{joint_limits.yaml, ros2_control.yaml}
│   │   │   └── launch/description.launch.py
│   │   │
│   │   ├── robot_bringup/                       # Master launch + config
│   │   │   ├── launch/
│   │   │   │   ├── full_system.launch.py        # Everything for daily op
│   │   │   │   ├── mapping.launch.py            # Mapping mode (Stage 1)
│   │   │   │   ├── navigation.launch.py         # Localization + Nav2
│   │   │   │   ├── drivers.launch.py
│   │   │   │   ├── teleop.launch.py
│   │   │   │   └── data_collection.launch.py
│   │   │   ├── config/
│   │   │   │   ├── ekf.yaml                     # robot_localization
│   │   │   │   ├── nav2_params.yaml
│   │   │   │   ├── rtabmap_mapping.yaml
│   │   │   │   ├── rtabmap_localization.yaml
│   │   │   │   ├── d435i_params.yaml
│   │   │   │   ├── ld06_params.yaml
│   │   │   │   ├── icm20948_params.yaml
│   │   │   │   ├── apartment_zones.yaml         # Zone definitions
│   │   │   │   └── udev/                        # Stable device names
│   │   │   └── package.xml
│   │   │
│   │   ├── robot_drivers/
│   │   │   ├── base_driver/                     # Holonomic base
│   │   │   ├── lift_driver/                     # Lift with three-zone controller
│   │   │   │   ├── lift_driver/
│   │   │   │   │   ├── lift_driver_node.py
│   │   │   │   │   └── lift_axis.py             # The fix
│   │   │   │   ├── scripts/deadband_calibration.py
│   │   │   │   ├── action/SetLiftHeight.action
│   │   │   │   └── config/lift_params.yaml
│   │   │   ├── pan_tilt_driver/
│   │   │   ├── feetech_bus_driver/
│   │   │   ├── icm20948_driver/
│   │   │   └── charger_driver/                  # OPTIONAL (architecture v2)
│   │   │       ├── charger_driver/
│   │   │       │   ├── charger_node.py
│   │   │       │   └── contact_detector.py
│   │   │       ├── action/{DockToCharger,UndockFromCharger}.action
│   │   │       └── config/charger_params.yaml
│   │   │
│   │   ├── robot_perception/
│   │   │   ├── pointcloud_processor/            # Voxel filter
│   │   │   └── workspace_check/                 # 3D queries for manipulation
│   │   │
│   │   ├── robot_navigation/
│   │   │   ├── nav2_config/
│   │   │   │   ├── nav2_params.yaml
│   │   │   │   └── behavior_trees/              # Nav2's internal BTs
│   │   │   └── named_location_server/
│   │   │
│   │   ├── robot_zones/                         # Zone management
│   │   │   ├── robot_zones/
│   │   │   │   ├── zone_server_node.py
│   │   │   │   └── workspace_check_node.py
│   │   │   └── config/zones_template.yaml
│   │   │
│   │   ├── robot_zones_msgs/
│   │   │   ├── srv/{GetZoneByName,GetZoneAtPose,ListZones,GetPolicyForZone,CheckWorkspace}.srv
│   │   │   └── msg/ZoneInfo.msg
│   │   │
│   │   ├── skill_executor/                      # Behavior tree runner
│   │   │   ├── skill_executor/
│   │   │   │   ├── skill_executor_node.py
│   │   │   │   ├── bt_loader.py
│   │   │   │   └── bt_nodes/
│   │   │   │       ├── navigate_to_zone.py
│   │   │   │       ├── set_lift_height.py
│   │   │   │       ├── set_pan_tilt.py
│   │   │   │       ├── verify_workspace_clear.py
│   │   │   │       ├── verify_workspace_has_object.py
│   │   │   │       ├── invoke_policy.py         # NOT invoke_arm_policy (v2)
│   │   │   │       ├── return_to_travel_pose.py
│   │   │   │       ├── dock_to_charger.py       # OPTIONAL
│   │   │   │       └── undock_from_charger.py   # OPTIONAL
│   │   │   ├── behavior_trees/
│   │   │   │   ├── primitives/
│   │   │   │   ├── skills/
│   │   │   │   │   ├── pick_object.xml
│   │   │   │   │   ├── place_object.xml
│   │   │   │   │   ├── pickup_clothes.xml       # whole-body skill
│   │   │   │   │   └── reach_high_shelf.xml     # whole-body skill
│   │   │   │   └── tasks/
│   │   │   │       ├── fetch_object.xml
│   │   │   │       └── return_to_charger.xml    # OPTIONAL
│   │   │   └── config/skill_library.yaml
│   │   │
│   │   ├── skill_msgs/
│   │   │   ├── action/
│   │   │   │   ├── ExecuteSkill.action
│   │   │   │   ├── ExecuteTask.action
│   │   │   │   └── RunArmPolicy.action          # 18D under the hood (v2)
│   │   │   └── package.xml
│   │   │
│   │   ├── robot_lerobot_bridge/                # ROS2↔LeRobot
│   │   │   ├── robot_lerobot_bridge/
│   │   │   │   ├── bridge_node.py               # 18D protocol, Nav2 bypass
│   │   │   │   └── (generated proto stubs)
│   │   │   ├── proto/local_bridge.proto         # Single source of truth
│   │   │   ├── scripts/generate_proto_stubs.sh
│   │   │   ├── config/bridge_params.yaml
│   │   │   └── test/
│   │   │       ├── test_mock_lerobot.py
│   │   │       └── test_bridge_node.py
│   │   │
│   │   ├── voice_interface/
│   │   │   ├── voice_interface/
│   │   │   │   ├── audio_capture_node.py
│   │   │   │   ├── wake_word_node.py
│   │   │   │   ├── stt_node.py
│   │   │   │   ├── intent_parser_client.py
│   │   │   │   ├── tts_node.py
│   │   │   │   └── voice_orchestrator_node.py
│   │   │   ├── config/{wake_words,tts_voice,intent_grammar}.yaml
│   │   │   └── launch/voice.launch.py
│   │   │
│   │   ├── voice_interface_msgs/
│   │   │   ├── msg/{ParsedIntent,VoiceState}.msg
│   │   │
│   │   ├── power_monitor/                       # OPTIONAL (with charger)
│   │   │   ├── power_monitor/battery_state_node.py
│   │   │   └── msg/BatteryState.msg
│   │   │
│   │   └── robot_safety/                        # RECOMMENDED
│   │       ├── robot_safety/
│   │       │   ├── safety_monitor_node.py       # Critical with Nav2 bypass
│   │       │   ├── cmd_vel_limiter.py
│   │       │   └── e_stop_handler.py
│   │       └── config/safety_limits.yaml
│   │
│   └── build/, install/, log/                   # colcon artifacts
│
├── lerobot_runtime/                             # LeRobot client wrapper (Python 3.12)
│   ├── proto/local_bridge.proto                 # symlink or copy
│   ├── wrapper_server.py                        # Python 3.12 gRPC wrapper
│   ├── configs/
│   │   ├── robot.yaml                           # xlerobot_full hardware config
│   │   ├── client.yaml
│   │   └── policy_server_remote.yaml            # 3090 Ti connection
│   └── scripts/{start_robot_client.sh, test_local_bridge.sh}
│
├── miniconda3/
│   └── envs/lerobot/                            # Python 3.12 env
│
├── code/
│   └── lerobot/                                 # The LeRobot fork
│       └── (structure detailed below)
│
├── maps/apartment/
│   ├── apartment.db                             # RTAB-Map database
│   ├── apartment.pgm + apartment.yaml           # 2D map for Nav2
│   ├── apartment_zones.yaml                     # Zone definitions
│   └── backups/
│
├── datasets/                                    # Pre-transfer local
│   ├── pickup_clothes_v1/
│   └── handoff_v1/
│
├── policies/                                    # Symlink to 3090 Ti or local copies
│
├── audio_models/
│   ├── whisper/ggml-base.en-q5_0.bin
│   ├── piper/en_US-amy-medium.onnx
│   ├── openwakeword/hey_jarvis_v0.1.onnx
│   └── silero_vad/silero_vad.onnx
│
├── logs/{ros2, bridge, inference_client}/
│
└── systemd/                                     # Auto-start services
    ├── robot-bringup.service
    ├── lerobot-client.service
    └── voice-interface.service
```

---

## On the 3090 Ti (Inference Server)

```
/home/inference/
│
├── miniconda3/envs/lerobot/                     # Same LeRobot env as Jetson
│
├── code/lerobot/                                # Synced via git, not NFS
│
├── inference_server/                            # Server-side runtime
│   ├── server/
│   │   ├── main.py
│   │   ├── policy_service.py                    # Wraps lerobot policy_server
│   │   ├── planner_service.py                   # Molmo2-ER VLM
│   │   └── intent_service.py                    # Quantized LLM for voice
│   ├── proto/{intent.proto, intent_pb2.py, intent_pb2_grpc.py}
│   ├── configs/
│   │   ├── policies.yaml                        # Skill name → checkpoint
│   │   ├── server.yaml                          # Ports, batch sizes
│   │   └── quantization.yaml
│   ├── scripts/{start_policy_server, start_planner_server, start_intent_server, start_all}.sh
│   └── logs/
│
├── policies/                                    # Trained policy artifacts
│   ├── act_pick_from_counter_v3/
│   ├── act_handoff_v2/
│   ├── act_pickup_clothes_v1/                   # whole-body skill
│   ├── molmoact2_kitchen_counter_v3/            # Per-zone fine-tunes
│   └── molmoact2_18d_apartment_v1/              # 18D fine-tune
│
├── models/                                      # Foundation models (read-only)
│   ├── molmo2_er_quantized_4bit/                # Visual planner
│   ├── qwen2.5_3b_4bit/                         # Intent parser
│   └── molmoact2_so100_101/                     # Base for 18D fine-tuning
│
├── datasets/                                    # Training data (large)
│   ├── apartment_18d_data_v1/                   # Your 18D mobile data
│   ├── apartment_14d_data_v1/                   # Arms-only collected data
│   ├── public_so101_local/
│   └── (TB-scale storage, NVMe recommended)
│
├── training/
│   ├── outputs/                                 # Training runs
│   │   ├── molmoact2_apartment_18d_v1/
│   │   │   ├── checkpoints/{5000, 10000, last}/
│   │   │   ├── tensorboard_logs/
│   │   │   └── eval_results.json
│   │   └── act_pickup_clothes_v1/
│   ├── configs/                                 # Training run configs
│   │   ├── molmoact2_18d_lora.yaml
│   │   └── act_specialist.yaml
│   └── scripts/{train_act_specialist, train_molmoact2_18d_lora}.sh
│
├── data_processing/                             # Co-training tooling
│   ├── co_training_utils.py                     # 18D-aware aggregation
│   ├── relabel_with_qwen.py                     # Language re-annotation
│   ├── filter_episodes.py
│   └── compute_stats.py
│
├── evaluation/                                  # Eval protocols and results
│   ├── protocols/
│   ├── results/
│   └── scripts/run_eval.py
│
└── systemd/inference-server.service
```

---

## LeRobot Fork Structure (Both Machines)

Inside `~/code/lerobot/`:

```
lerobot/                                         # Fork at v0.5.2
├── pyproject.toml                               # MODIFIED: molmoact2, tactile extras
├── (CLAUDE.md, AGENT_GUIDE.md from your fork)
│
├── src/lerobot/
│   ├── async_inference/
│   │   ├── configs.py
│   │   ├── constants.py                         # MODIFIED: add "molmoact2"
│   │   ├── policy_server.py                     # 3090 Ti
│   │   └── robot_client.py                      # Jetson conda env
│   │
│   ├── transport/                               # gRPC infrastructure
│   │   ├── services.proto
│   │   └── services_pb2*.py
│   │
│   ├── cameras/                                 # Existing camera abstraction
│   │
│   ├── tactiles/                                # NEW: tactile sensor module
│   │   ├── tactile_sensor.py
│   │   ├── anyskin/
│   │   └── eflesh/
│   │
│   ├── robots/
│   │   ├── xlerobot_full/                       # SINGLE 18D robot class (v2)
│   │   │   ├── xlerobot_full.py
│   │   │   ├── config_xlerobot_full.py
│   │   │   ├── lift_axis.py                     # MODIFIED: three-zone controller
│   │   │   └── xlerobot_full_client.py
│   │   └── (other robots: bi_so_follower, koch, etc.)
│   │
│   ├── policies/
│   │   ├── act/
│   │   ├── diffusion/
│   │   ├── pi0/, pi05/, pi0_fast/
│   │   ├── molmoact2/                           # NEW: integrated from Ai2
│   │   │   ├── configuration_molmoact2.py
│   │   │   ├── modeling_molmoact2.py
│   │   │   └── processing_molmoact2.py
│   │   ├── factory.py                           # MODIFIED: register molmoact2
│   │   └── (other policies)
│   │
│   ├── data_processing/
│   │   ├── co_training_utils.py                 # MODIFIED: 18D masking + sample weights
│   │   └── sarm_annotations/
│   │
│   ├── processor/
│   │   ├── tactile_steps.py                     # NEW
│   │   └── (existing processor steps)
│   │
│   ├── datasets/
│   ├── motors/                                  # Feetech, Dynamixel
│   ├── teleoperators/
│   ├── scripts/                                 # CLI entry points
│   │   ├── lerobot_train.py
│   │   ├── lerobot_record.py
│   │   ├── lerobot_eval.py
│   │   └── (others)
│   └── (other modules)
│
├── tests/
│   ├── tactiles/                                # NEW
│   └── (existing tests)
│
├── docs/
└── examples/
```

---

## How the Three Components Connect

End-to-end traversal for one voice command:

```
1. Voice captured (Jetson)
   /home/robot/audio_models/openwakeword/hey_robot.onnx → trigger
   /home/robot/audio_models/whisper/ggml-base.en-q5_0.bin → transcribe
   robot_ws/src/voice_interface/ → ROS2 nodes

2. Intent parsed (calls 3090 Ti)
   /home/inference/inference_server/server/intent_service.py
   uses /home/inference/models/qwen2.5_3b_4bit/

3. Skill executor invoked (Jetson)
   robot_ws/src/skill_executor/ receives ROS2 action
   loads behavior_trees/skills/pickup_clothes.xml
   queries robot_ws/src/robot_zones/

4. Navigation
   BT calls Nav2 → uses maps/apartment/apartment.pgm

5. Manipulation
   BT calls run_arm_policy action via robot_lerobot_bridge/
   Bridge → localhost gRPC → lerobot_runtime/wrapper_server.py
   Wrapper uses ~/code/lerobot/ (conda env)
   Streams to 3090 Ti policy_server
   Loads from /home/inference/policies/act_pickup_clothes_v1/

6. Audio response (Jetson)
   /home/robot/audio_models/piper/en_US-amy-medium.onnx
```

Every step crosses a directory boundary that maps to a process boundary, which maps to a Python environment boundary, which (sometimes) maps to a machine boundary. The structure makes those boundaries visible.

---

## Source vs Build vs Data

| Category | Locations | Backup strategy |
|---|---|---|
| Source (version control) | `robot_ws/src/`, `lerobot_runtime/`, `code/lerobot/`, `inference_server/` | git |
| Build artifacts | `robot_ws/build/`, `install/`, `log/`, `miniconda3/` | regenerable |
| Configs | All `config/`, all `*.yaml`, `*.proto`, `*.urdf.xacro` | with source in git |
| Data | `datasets/`, `maps/`, `policies/`, `training/outputs/` | separate large-data backup |
| Models | `audio_models/` (Jetson), `models/` (server) | downloaded, treat as cache |

---

## Sync Strategy

**LeRobot fork**: one canonical git repo, both machines clone independently. Don't NFS-share — Python imports hate filesystem latency.

**Proto files**: source of truth in `robot_ws/src/robot_lerobot_bridge/proto/`. Generated stubs:
- For ROS2 Python 3.10: `robot_ws/src/robot_lerobot_bridge/robot_lerobot_bridge/`
- For LeRobot Python 3.12: `lerobot_runtime/proto/` AND `inference_server/proto/`

Small build script regenerates all when `.proto` changes.

**Trained policies**: live on 3090 Ti. Jetson doesn't need them locally for normal operation (policy_server serves over gRPC). For offline backup, rsync mirror or symlink.

**Datasets**: stay on the machine that collected them initially. Move to 3090 Ti for training. Jetson's `datasets/` is for fresh recordings before transfer.

---

## Storage Sizing

**Jetson** (recommended NVMe):

- ROS2 workspace + builds: ~5GB
- LeRobot fork: ~3GB
- Audio models: ~1GB
- Maps and zones: <100MB
- Local datasets pre-transfer: 10-50GB
- Logs (rotating): ~10GB
- **Minimum 64GB, recommended 128GB+**

**3090 Ti**:

- LeRobot fork + venv: ~5GB
- Foundation models (quantized): ~10GB
- Trained policies: ~50GB
- Training datasets: 100GB-1TB
- Training run outputs: 100GB+
- **Minimum 1TB NVMe, ideally 2TB+**

---

## Key Discipline

The disciplined separation is what makes this work:

- ROS2 doesn't reach into LeRobot's directories
- LeRobot doesn't reach into ROS2's directories
- The bridge directory is the only place where both worlds meet (via the proto file as shared contract)
- The 3090 Ti receives observations and returns actions; it doesn't care about ROS2

Each directory has a clear single purpose. When something fails, you know which directory to look in.
