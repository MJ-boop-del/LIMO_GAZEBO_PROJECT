LIMO Nature integration patch — experimental, safe-first.

Source checked against limo_full_diagnostics.tar.gz from 2026-10-17.

Changes:
- Nature checks candidate centerline clearance 0.12m from occupied cell centers at <=5cm intervals.
- Bridge overlays raw novel scan endpoints (no extra 0.10m inflation), preserves unknown cells as occupied.
- Manager uses same map geometry, dynamic scan hit checks, global lap wraparound, hysteresis, yaw-rate slew limiting, and hard stop if local plan unsafe.
- Local follower 0.45m lookahead and 0.24m emergency front brake.
- Global path_follower.py and ackermann adapter remain UNCHANGED.

IMPORTANT: This is a source-level integration patch, not a demonstrated collision-free Gazebo run. The Nature 0.12m clearance is a centerline approximation. Full 0.322m length and Ackermann swept footprint have not been formally checked. Never deploy at full speed or on physical LIMO without testing. If no safe candidate, STOP is expected.

From Ubuntu host:
 docker cp limo_integration_patch.tar.gz limo_gazebo_humble:/tmp/
From Docker:
 BASE=/home/myeongjae/download/LIMO_GAZEBO
 mkdir -p /tmp/limo_patch_backup
 for f in planner_test/nature-stack/src/planning/local/spline_planner.cpp planner_test/nature-stack/scripts/limo_nature_bridge.py raceline/Raceline-Optimization/path_mode_manager.py raceline/Raceline-Optimization/local_path_follower.py; do mkdir -p /tmp/limo_patch_backup/$(dirname "$f"); cp "$BASE/$f" /tmp/limo_patch_backup/$f; done
 tar -xzf /tmp/limo_integration_patch.tar.gz -C "$BASE"
 cd "$BASE/planner_test/nature-stack"
 colcon build --packages-select nature --symlink-install
 source install/setup.bash

Stop ALL four running nodes before applying. Launch Gazebo/SLAM/global publisher normally, then use separate sourced terminals:
 python3 "$BASE/planner_test/nature-stack/scripts/limo_nature_bridge.py"
 ros2 run nature nature_local_planner_node --ros-args -p use_global_path:=true -p vehicle_width:=0.22 -p dilation_factor:=0 -p use_blend:=false -p path_look_ahead:=3.0 -p output_path_step:=0.15 -p path_integration_step:=0.05 -p display:=none
 python3 "$BASE/raceline/Raceline-Optimization/path_follower.py" --ros-args -r /cmd_vel:=/global_cmd_vel
 python3 "$BASE/raceline/Raceline-Optimization/local_path_follower.py" --ros-args -r /cmd_vel:=/local_cmd_vel
 python3 "$BASE/raceline/Raceline-Optimization/path_mode_manager.py" --ros-args -p max_speed:=0.08

WARNING: launch command above is in a single shell invocation; each node needs its own terminal. Source ROS & both workspaces first.
Check ros2 topic info /cmd_vel -v, ROS path publications, RViz local path. Use Gazebo paused to inspect geometry before unpausing.
Rollback: cp -a /tmp/limo_patch_backup/. "$BASE"/; rebuild Nature again.
