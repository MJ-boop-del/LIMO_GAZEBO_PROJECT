#!/usr/bin/env bash
# LIMO Q2: repeatable AMCL initial pose in the saved map frame.
# Run AFTER Gazebo + AMCL are active, with the same initial robot spawn.
set -eo pipefail
source /opt/ros/humble/setup.bash
if [ -f /home/myeongjae/download/LIMO_GAZEBO/ws_limo_humble/install/setup.bash ]; then
  source /home/myeongjae/download/LIMO_GAZEBO/ws_limo_humble/install/setup.bash
fi

python3 - <<'PY'
import math
import sys
import time

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, ReliabilityPolicy

# Approximate successful RViz 2D Pose Estimate (map frame).
x, y, yaw = -0.002, -0.339, -0.013

rclpy.init()
node = rclpy.create_node('limo_amcl_initial_pose_once')
try:
    node.set_parameters([Parameter('use_sim_time', Parameter.Type.BOOL, True)])
    publisher = node.create_publisher(
        PoseWithCovarianceStamped, '/initialpose',
        QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE),
    )

    print('Waiting for AMCL /initialpose subscriber and Gazebo /clock...', flush=True)
    deadline = time.monotonic() + 20.0
    while rclpy.ok() and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
        if (publisher.get_subscription_count() > 0
                and node.get_clock().now().nanoseconds > 0):
            break
    else:
        print('ERROR: AMCL subscriber or simulation clock not available.', file=sys.stderr)
        print('Check: ros2 lifecycle get /amcl ; ros2 topic echo /clock --once', file=sys.stderr)
        sys.exit(1)

    pose = PoseWithCovarianceStamped()
    pose.header.frame_id = 'map'
    pose.header.stamp = node.get_clock().now().to_msg()
    pose.pose.pose.position.x = x
    pose.pose.pose.position.y = y
    pose.pose.pose.position.z = 0.0
    pose.pose.pose.orientation.z = math.sin(yaw / 2.0)
    pose.pose.pose.orientation.w = math.cos(yaw / 2.0)
    pose.pose.covariance[0] = 0.25
    pose.pose.covariance[7] = 0.25
    pose.pose.covariance[35] = 0.0685

    publisher.publish(pose)
    for _ in range(12):
        rclpy.spin_once(node, timeout_sec=0.1)
    print(f'Initial pose sent: x={x:.3f} m, y={y:.3f} m, yaw={yaw:.3f} rad')
    print('Verify localization: ros2 run tf2_ros tf2_echo map base_link')
finally:
    node.destroy_node()
    rclpy.shutdown()
PY
