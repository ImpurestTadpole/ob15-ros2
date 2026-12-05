the current setup is using lidar from the LD06 lidar module for a rtab map when it should be using basic nav2 with the lidar data https://docs.nav2.org/rolling/tutorials/general_tutorials/navigation2_on_real_turtlebot3/navigation2_on_real_turtlebot3/#navigating-with-a-physical-turtlebot-3

as well as using the IMU in both the BNO055 as well as the IMU inside of the realsense 435I 

as well as using both the lidar and point cloud from the realsense to create a voxel costmap as welll as 2d costmap for obstical detection and aviodance https://docs.nav2.org/rolling/tutorials/general_tutorials/navigation2_with_stvl/#using-an-external-costmap-plugin-stvl
https://docs.nav2.org/rolling/tutorials/general_tutorials/integrating_vio/integrating_vio/#using-vio-to-augment-robot-odometry
also make sure to get proper VIO using all of these sensors 
ALso being able to navigate while mapping https://docs.nav2.org/rolling/tutorials/general_tutorials/navigation2_with_slam/navigation2_with_slam/#navigating-while-mapping-slam
https://docs.nav2.org/rolling/configuration_and_development/ 



## Autonomy plan, phase 1 (velocity arbitration) -- in progress on branch phase-1
- Every driver now publishes to a twist_mux input (/cmd_vel/teleop_joy 100, teleop_foxglove 90, dock 60, policy 50, nav 10); /e_stop locks the mux. Output /cmd_vel_raw -> cmd_vel_limiter -> /cmd_vel. `cmd_vel_source` publishes which source the mux passes on /ob15/cmd_vel_source (shown in /ob15/status.detail while driving).
- DURING A POLICY RUN the base, arms and lift are driven on the motor bus by lerobot-rollout, OUTSIDE mux, collision monitor and limiter (/cmd_vel/policy has no publisher). There is no software e-stop path to a running policy (mission_node.run_policy ignores /e_stop; lerobot's ob15 robot has no /e_stop subscription): only /ob15/stop (SIGINT, up to 20 s) or the physical e-stop. Phase 6 item. Measure with scripts/estop_probe.py (passive).
- Task 4: collision_monitor (footprint + 3 cm stop, + 15 cm slow to 50 %) between mux and limiter, fail-closed cmd_vel_gate; the dock bypasses the monitor only under the 3-part rule (robot_safety/gate_logic.py). Zones/heights/max_points are UNTUNED: watch for false stops.
- H5 (Nav2 final turn): FollowPath max_angular_accel 0.6 -> 2.4, rotate_to_heading_angular_vel 0.4 -> 0.25 (a from-rest in-place turn started at 0.03 rad/s, below the base's turn threshold, and deadlocked). OPEN QUESTION: the first stall recording showed /cmd_vel/nav exactly 0 (a ramp down from -0.25), not the -0.03 the model predicts; if the stall still happens with exact 0 output after H5, look at the goal yaw handed to Nav2 (nav_relay / plan last pose).
- Collision monitor (H6): `FootprintApproach` (footprint + 1 cm, 1.0 s projection incl. rotation, shape from robot_safety/footprint_pub) + `PolygonStop` thinned to a +1 cm emergency ring + `PolygonSlow` +15 cm at 50 %. Reason: a table leg 1.7 cm from the front-left corner put 5 scan points in the old +3 cm stop zone and froze every direction. Known limit: an obstacle already inside the +1 cm ring still blocks all directions. footprint_pub dead = approach rule off.
- Hardware checks still to run with Owen at the e-stop: see the phase 1 task messages (priority, joystick override, lock-zero, mux-kill).
