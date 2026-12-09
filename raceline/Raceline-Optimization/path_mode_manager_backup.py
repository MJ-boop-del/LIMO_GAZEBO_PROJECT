#!/usr/bin/env python3

import math
import time

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Path


class PathModeManager(Node):

    def __init__(self):
        super().__init__('path_mode_manager')

        # 초기 시험에서는 장애물 앞에서 정지
        # Local Path 안전성 확인 후 true로 변경
        self.declare_parameter('enable_local', False)

        self.declare_parameter('detect_distance', 1.2)
        self.declare_parameter('clear_distance', 1.6)
        self.declare_parameter('emergency_distance', 0.45)
        self.declare_parameter('max_speed', 0.08)

        self.enable_local = self.get_parameter(
            'enable_local'
        ).value

        self.detect_distance = self.get_parameter(
            'detect_distance'
        ).value

        self.clear_distance = self.get_parameter(
            'clear_distance'
        ).value

        self.emergency_distance = self.get_parameter(
            'emergency_distance'
        ).value

        self.max_speed = self.get_parameter(
            'max_speed'
        ).value

        self.mode = 'STOP'

        self.front_distance = float('inf')

        self.global_cmd = None
        self.local_cmd = None

        self.global_time = 0.0
        self.local_time = 0.0
        self.scan_time = 0.0
        self.path_time = 0.0

        self.local_path_valid = False

        self.create_subscription(
            Twist,
            '/global_cmd_vel',
            self.global_callback,
            10
        )

        self.create_subscription(
            Twist,
            '/local_cmd_vel',
            self.local_callback,
            10
        )

        self.create_subscription(
            LaserScan,
            '/scan',
            self.scan_callback,
            10
        )

        self.create_subscription(
            Path,
            '/nature/local_path',
            self.path_callback,
            10
        )

        self.cmd_pub = self.create_publisher(
            Twist,
            '/cmd_vel',
            10
        )

        self.create_timer(0.05, self.control_loop)

        self.get_logger().info(
            'Path Mode Manager started'
        )

        self.get_logger().info(
            f'Local avoidance enabled: {self.enable_local}'
        )

    def global_callback(self, msg):
        self.global_cmd = msg
        self.global_time = time.monotonic()

    def local_callback(self, msg):
        self.local_cmd = msg
        self.local_time = time.monotonic()

    def path_callback(self, msg):
        self.local_path_valid = (
            msg.header.frame_id == 'map'
            and len(msg.poses) >= 3
        )
        self.path_time = time.monotonic()

    def scan_callback(self, msg):

        distances = []

        for i, distance in enumerate(msg.ranges):

            angle = msg.angle_min + i * msg.angle_increment

            # 전방 ±25도
            if abs(angle) > math.radians(25):
                continue

            if not math.isfinite(distance):
                continue

            if msg.range_min <= distance <= msg.range_max:
                distances.append(distance)

        if distances:
            self.front_distance = min(distances)
        else:
            # 유효한 전방 측정이 없으면 안전하게 정지
            self.front_distance = 0.0

        self.scan_time = time.monotonic()

    def stop_command(self):
        return Twist()

    def control_loop(self):

        now = time.monotonic()

        # 센서 데이터가 끊기면 정지
        if now - self.scan_time > 0.5:
            self.publish_command(self.stop_command())
            self.set_mode('STOP')
            return

        # 너무 가까운 장애물
        if self.front_distance < self.emergency_distance:
            self.publish_command(self.stop_command())
            self.set_mode('STOP')
            return

        # 장애물 감지
        obstacle_detected = (
            self.front_distance < self.detect_distance
        )

        # 회피 중이라면 충분히 멀어질 때까지 유지
        if self.mode == 'LOCAL':
            obstacle_detected = (
                self.front_distance < self.clear_distance
            )

        if obstacle_detected:

            local_ready = (
                self.enable_local
                and self.local_path_valid
                and now - self.path_time < 0.5
                and self.local_cmd is not None
                and now - self.local_time < 0.5
            )

            if local_ready:
                self.set_mode('LOCAL')
                self.publish_command(self.local_cmd)
            else:
                self.set_mode('STOP')
                self.publish_command(self.stop_command())

        else:

            global_ready = (
                self.global_cmd is not None
                and now - self.global_time < 0.5
            )

            if global_ready:
                self.set_mode('GLOBAL')
                self.publish_command(self.global_cmd)
            else:
                self.set_mode('STOP')
                self.publish_command(self.stop_command())

    def publish_command(self, cmd):

        safe_cmd = Twist()

        safe_cmd.linear.x = max(
            0.0,
            min(cmd.linear.x, self.max_speed)
        )

        safe_cmd.angular.z = cmd.angular.z

        self.cmd_pub.publish(safe_cmd)

    def set_mode(self, new_mode):

        if self.mode != new_mode:
            self.mode = new_mode

            self.get_logger().info(
                f'Mode changed: {self.mode}'
            )


def main():
    rclpy.init()

    node = PathModeManager()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.cmd_pub.publish(Twist())
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
