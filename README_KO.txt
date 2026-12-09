LIMO validated local path patch (simulation test only)

1. Stop Manager and Local Follower. Keep Gazebo paused.
2. Backup existing manager, then unpack this archive into BASE.
3. Restart Local Follower with BOTH remaps:
   python3 local_path_follower.py --ros-args -r /cmd_vel:=/local_cmd_vel -r /nature/local_path:=/limo/validated_local_path
4. Start Manager at max_speed:=0.08 local_max_speed:=0.08 one_lap:=true.
5. Verify /cmd_vel has ONE publisher and /limo/validated_local_path is published.
6. Unpause and carefully test ONLY in simulation.

IMPORTANT: Hold is at most 0.7 second, and rechecks the full immediate segment against static map and live scan every cycle. The Manager latches STOP on failing checks. If the Nature planner cannot generate a verified path longer than this period, the robot must stop. Restart manager only after resolving the obstruction.

This does NOT guarantee passage through the narrow corridor or successful single lap.
