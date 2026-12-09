#!/usr/bin/env python3

import math
import time

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import Twist
from nav_msgs.msg import Path
from sensor_msgs.msg import LaserScan

from tf2_ros import Buffer, TransformListener


class LocalPathFollower(Node):
    def __init__(self):
        super().__init__('local_path_follower')

        self.path = None
        self.path_time = 0.0
        self.scan = None
        self.scan_time = 0.0

        self.speed = 0.25
        self.lookahead = 0.45
        self.max_yaw_rate = 0.6
        self.stop_distance = 0.24

        self.path_sub = self.create_subscription(
            Path, '/limo/validated_local_path', self.path_callback, 10
        )
        self.scan_sub = self.create_subscription(
            LaserScan, '/scan', self.scan_callback, 10
        )
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(
            self.tf_buffer, self
        )

        self.timer = self.create_timer(0.1, self.control_loop)

        self.get_logger().info(
            'Local Path Follower started; waiting for path and LiDAR.'
        )

    def path_callback(self, msg):
        if msg.header.frame_id != 'map' or not msg.poses:
            self.path = None
            return

        self.path = msg
        self.path_time = time.monotonic()

    def scan_callback(self, msg):
        self.scan = msg
        self.scan_time = time.monotonic()

    def stop(self):
        self.cmd_pub.publish(Twist())

    def control_loop(self):
        now = time.monotonic()

        if self.path is None or now - self.path_time > 0.5:
            self.stop()
            return

        if self.scan is None or now - self.scan_time > 0.5:
            self.stop()
            return

        scan = self.scan

        if not scan.ranges or scan.angle_increment == 0.0:
            self.stop()
            return

        # Check the forward LiDAR sector, approximately +/- 20 degrees.
        front_ranges = []
        for i, distance in enumerate(scan.ranges):
            angle = scan.angle_min + i * scan.angle_increment

            if abs(angle) <= math.radians(20):
                if math.isfinite(distance) and scan.range_min <= distance <= scan.range_max:
                    front_ranges.append(distance)

        if front_ranges and min(front_ranges) < self.stop_distance:
            self.stop()
            return

        try:
            transform = self.tf_buffer.lookup_transform(
                'map', 'base_link', rclpy.time.Time()
            )
        except Exception:
            self.stop()
            return

        p = transform.transform.translation
        q = transform.transform.rotation

        yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        )

        target = None
        target_distance = float('inf')

        for pose_stamped in self.path.poses:
            px = pose_stamped.pose.position.x
            py = pose_stamped.pose.position.y

            dx = px - p.x
            dy = py - p.y

            # Transform target point into the robot coordinate frame.
            x_robot = math.cos(yaw) * dx + math.sin(yaw) * dy
            y_robot = -math.sin(yaw) * dx + math.cos(yaw) * dy

            distance = math.hypot(x_robot, y_robot)

            if x_robot > 0.0 and distance >= self.lookahead:
                target = (x_robot, y_robot)
                target_distance = distance
                break

        if target is None or target_distance < 0.05:
            self.stop()
            return

        x_robot, y_robot = target

        curvature = 2.0 * y_robot / (
            x_robot * x_robot + y_robot * y_robot
        )

        cmd = Twist()
        cmd.linear.x = self.speed
        cmd.angular.z = max(
            -self.max_yaw_rate,
            min(self.max_yaw_rate, self.speed * curvature)
        )

        self.cmd_pub.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = LocalPathFollower()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
