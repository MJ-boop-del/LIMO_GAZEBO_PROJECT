#!/usr/bin/env python3
import math
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from geometry_msgs.msg import Twist, PoseStamped
from nav_msgs.msg import Path
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener, TransformException


def get_yaw(q):
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    )


class GlobalLocalFollower(Node):
    def __init__(self):
        super().__init__('global_local_follower')
        self.path = None
        self.scan = None
        self.local_path = None
        self.mode = 'GLOBAL'
        self.side = 1.0

        self.speed = 0.10
        self.lookahead = 0.35
        self.trigger = 1.20

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.create_subscription(Path, '/global_path', self.path_cb, 10)
        self.create_subscription(LaserScan, '/scan', self.scan_cb, 10)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.local_pub = self.create_publisher(Path, '/local_path', 10)
        self.create_timer(0.05, self.control)

        self.get_logger().info('Global/local path follower started')

    def path_cb(self, msg):
        if len(msg.poses) >= 2:
            self.path = msg

    def scan_cb(self, msg):
        self.scan = msg

    def sector_min(self, low, high):
        if self.scan is None:
            return float('inf')
        values = []
        s = self.scan
        for i, r in enumerate(s.ranges):
            a = s.angle_min + i * s.angle_increment
            if low <= a <= high and math.isfinite(r):
                if s.range_min <= r <= s.range_max:
                    values.append(r)
        return min(values) if values else float('inf')

    def pose(self):
        try:
            t = self.tf_buffer.lookup_transform(
                'map', 'base_link', Time()).transform
            return (t.translation.x, t.translation.y, get_yaw(t.rotation))
        except TransformException:
            return None

    def make_detour(self, x, y, yaw):
        p = Path()
        p.header.frame_id = 'map'
        p.header.stamp = self.get_clock().now().to_msg()

        length = 2.5
        shift = 0.65 * self.side

        for i in range(31):
            s = length * i / 30.0
            d = shift * math.sin(math.pi * s / length) ** 2

            q = PoseStamped()
            q.header = p.header
            q.pose.position.x = x + s * math.cos(yaw) - d * math.sin(yaw)
            q.pose.position.y = y + s * math.sin(yaw) + d * math.cos(yaw)

            dd = shift * math.pi / length * math.sin(2 * math.pi * s / length)
            a = yaw + math.atan(dd)
            q.pose.orientation.z = math.sin(a / 2)
            q.pose.orientation.w = math.cos(a / 2)
            p.poses.append(q)

        return p

    def nearest(self, path, x, y):
        return min(
            range(len(path.poses)),
            key=lambda i: (
                (path.poses[i].pose.position.x - x) ** 2
                + (path.poses[i].pose.position.y - y) ** 2
            )
        )

    def control(self):
        cmd = Twist()

        if self.path is None or self.scan is None:
            self.cmd_pub.publish(cmd)
            return

        pose = self.pose()
        if pose is None:
            self.cmd_pub.publish(cmd)
            return

        x, y, yaw = pose
        front = self.sector_min(-0.30, 0.30)

        if self.mode == 'GLOBAL' and front < self.trigger:
            left = self.sector_min(0.40, 1.30)
            right = self.sector_min(-1.30, -0.40)

            if max(left, right) < 0.50:
                self.cmd_pub.publish(cmd)
                return

            self.side = 1.0 if left >= right else -1.0
            self.local_path = self.make_detour(x, y, yaw)
            self.mode = 'LOCAL'
            self.get_logger().info('Obstacle detected: local path activated')

        if self.mode == 'LOCAL':
            self.local_pub.publish(self.local_path)
            end = self.local_path.poses[-1].pose.position

            if math.hypot(end.x - x, end.y - y) < 0.40 and front > 1.50:
                self.mode = 'GLOBAL'
                self.local_path = None
                self.get_logger().info('Returning to global path')

        active = self.local_path if self.mode == 'LOCAL' else self.path
        idx = self.nearest(active, x, y)

        target = None
        for j in range(len(active.poses)):
            k = (idx + j) % len(active.poses) if self.mode == 'GLOBAL' else min(idx + j, len(active.poses) - 1)
            pt = active.poses[k].pose.position
            if math.hypot(pt.x - x, pt.y - y) >= self.lookahead:
                target = (pt.x, pt.y)
                break

        if target is None:
            self.cmd_pub.publish(cmd)
            return

        dx, dy = target[0] - x, target[1] - y
        lx = math.cos(yaw) * dx + math.sin(yaw) * dy
        ly = -math.sin(yaw) * dx + math.cos(yaw) * dy
        ld2 = max(lx * lx + ly * ly, 0.05)

        cmd.linear.x = self.speed
        cmd.angular.z = max(-0.45, min(0.45, self.speed * 2.0 * ly / ld2))

        # Emergency stop if an obstacle is very close.
        if front < 0.35:
            cmd.linear.x = 0.0
            cmd.angular.z = 0.0

        self.cmd_pub.publish(cmd)


def main():
    rclpy.init()
    node = GlobalLocalFollower()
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