LIMO | map deformation / 2.41m localization jump workaround (ROS 2 Humble / Gazebo Classic)

A. Why
- Replaces slam_toolbox localization, which was changing the OccupancyGrid during driving,
  with a fixed map_server + AMCL localization for a controlled baseline test.
- Does not change the saved PGM/YAML, posegraph, Global Path, or controller.
- Does not guarantee that AMCL will never jump or that global path is collision-free.

B. Environment
- Run inside same Docker / ROS_DOMAIN_ID as Gazebo, RViz, follower.
- IMPORTANT: Stop slam_toolbox localization and other map->odom publishers FIRST.
- Stop all controllers while setting initial pose; Gazebo Pause before stopping any running vehicle.
- Check /root/maps/limo_map.yaml references an existing PGM in the same directory.

C. Install if missing (inside Docker root, apt sources/network required)
 apt-get update
 apt-get install -y ros-humble-nav2-amcl ros-humble-nav2-map-server ros-humble-nav2-lifecycle-manager

D. Start
 bash /tmp/limo_amcl_recovery/start_amcl.sh /root/maps/limo_map.yaml

E. Initial pose is REQUIRED
 RViz: Fixed Frame = map; Add Map /map if needed.
 Use 2D Pose Estimate and click+drag over the ACTUAL robot pose and heading on the SAVED map.
 The 2D Pose Estimate publishes to /initialpose; AMCL creates map->odom only with an initial pose.
 Confirm: ros2 lifecycle get /amcl
 Confirm: ros2 run tf2_ros tf2_echo map base_link
 Confirm: ros2 topic info /map -v

F. After pose aligns (before autonomous driving)
 Test slow teleop while map stays fixed.
 When safe, run existing stable follower in ONE controller branch only:
 python3 path_follower_stable.py --ros-args -p use_sim_time:=true -p speed:=0.25 -p max_angular_speed:=0.6
 CAUTION: Global path from previous saved map and actual current static map must align; previous path may touch static walls.
 If using Nature+DWA integration, DO NOT separately run stable follower; the bundle owns global follower and Mode Manager.

G. If no map->base_link after initial pose
 1) ros2 lifecycle get /amcl ; ros2 lifecycle get /map_server (both should say active)
 2) ros2 topic info /scan -v ; ros2 topic info /map -v
 3) ros2 topic echo /initialpose --once  (while clicking 2D Pose Estimate again)
 4) ros2 run tf2_ros tf2_echo odom base_link

H. Stop
 Gazebo Pause -> stop controller -> publish zero to /cmd_vel and /ackermann_controller/cmd_vel -> Ctrl+C AMCL

NOTE AMCL uses DifferentialMotionModel to approximate Ackermann odometry. Tune/replace motion model for precise performance if needed.
