the current setup is using lidar from the LD06 lidar module for a rtab map when it should be using basic nav2 with the lidar data https://docs.nav2.org/rolling/tutorials/general_tutorials/navigation2_on_real_turtlebot3/navigation2_on_real_turtlebot3/#navigating-with-a-physical-turtlebot-3

as well as using the IMU in both the BNO055 as well as the IMU inside of the realsense 435I 

as well as using both the lidar and point cloud from the realsense to create a voxel costmap as welll as 2d costmap for obstical detection and aviodance https://docs.nav2.org/rolling/tutorials/general_tutorials/navigation2_with_stvl/#using-an-external-costmap-plugin-stvl
https://docs.nav2.org/rolling/tutorials/general_tutorials/integrating_vio/integrating_vio/#using-vio-to-augment-robot-odometry
also make sure to get proper VIO using all of these sensors 
ALso being able to navigate while mapping https://docs.nav2.org/rolling/tutorials/general_tutorials/navigation2_with_slam/navigation2_with_slam/#navigating-while-mapping-slam
https://docs.nav2.org/rolling/configuration_and_development/ 

