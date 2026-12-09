#!/usr/bin/env python3
import math

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Path
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener, TransformException


def yaw_of(q):
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    )


def distance(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])


class GlobalLocalFollower(Node):
    def __init__(self):
        super().__init__('global_local_follower')

        self.declare_parameter('speed', 0.12)
        self.declare_parameter('lookahead', 0.40)
        self.declare_parameter('obstacle_trigger', 1.20)
        self.declare_parameter('stop_distance', 0.40)
        self.declare_parameter('clear_distance', 1.50)
        self.declare_parameter('rejoin_tolerance', 0.35)
        self.declare_parameter('max_yaw_rate', 0.65)

        gp = self.get_parameter
        self.speed = float(gp('speed').value)
        self.lookahead = float(gp('lookahead').value)
        self.trigger = float(gp('obstacle_trigger').value)
        self.stop_dist = float(gp('stop_distance').value)
        self.clear_dist = float(gp('clear_distance').value)
        self.rejoin_tol = float(gp('rejoin_tolerance').value)
        self.max_yaw = float(gp('max_yaw_rate').value)

        self.global_path = None
        self.local_path = None
        self.scan = None

        # GLOBAL: follow the original path
        # LOCAL: follow Nature's detour until the detour ends safely
        self.mode = 'GLOBAL'
        self.clear_count = 0
        self.last_log_mode = None

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.create_subscription(Path, '/global_path', self.global_cb, 10)
        self.create_subscription(
            Path, '/nature/local_path', self.local_cb, 10)
        self.create_subscription(LaserScan, '/scan', self.scan_cb, 10)

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.timer = self.create_timer(0.05, self.control)

        self.get_logger().info(
            'Started: GLOBAL -> NATURE LOCAL -> GLOBAL rejoin state machine')

    def global_cb(self, msg):
        self.global_path = msg

    def local_cb(self, msg):
        self.local_path = msg

    def scan_cb(self, msg):
        self.scan = msg

    def stop(self):
        self.cmd_pub.publish(Twist())

    @staticmethod
    def points(path):
        if path is None:
            return []
        result = []
        for pose in path.poses:
            x = pose.pose.position.x
            y = pose.pose.position.y
            if math.isfinite(x) and math.isfinite(y):
                p = (x, y)
                if not result or distance(p, result[-1]) > 0.02:
                    result.append(p)
        return result

    def front_range(self):
        if self.scan is None:
            return None

        s = self.scan
        ranges = []
        for i, r in enumerate(s.ranges):
            angle = s.angle_min + i * s.angle_increment
            if abs(angle) <= math.radians(22):
                if math.isfinite(r) and s.range_min <= r <= s.range_max:
                    ranges.append(r)
        return min(ranges) if ranges else None

    def robot_pose(self):
        try:
            tf = self.tf_buffer.lookup_transform(
                'map', 'base_link', rclpy.time.Time())
            t = tf.transform.translation
            return (t.x, t.y), yaw_of(tf.transform.rotation)
        except TransformException:
            return None

    @staticmethod
    def nearest_distance(point, points):
        if not points:
            return float('inf')
        return min(distance(point, p) for p in points)

    def select_target(self, points, robot):
        if len(points) < 2:
            return None

        # Find the nearest point, then look forward along the path.
        idx = min(range(len(points)), key=lambda i: distance(robot, points[i]))
        for i in range(idx, len(points)):
            if distance(robot, points[i]) >= self.lookahead:
                return points[i]
        return points[-1]

    def publish_tracking_command(self, target, robot, yaw, front):
        dx = target[0] - robot[0]
        dy = target[1] - robot[1]
        d = math.hypot(dx, dy)

        if d < 0.05:
            self.stop()
            return

        target_yaw = math.atan2(dy, dx)
        alpha = math.atan2(
            math.sin(target_yaw - yaw),
            math.cos(target_yaw - yaw)
        )

        # Pure-pursuit steering expressed as Twist.angular.z.
        curvature = 2.0 * math.sin(alpha) / d
        yaw_rate = max(-self.max_yaw, min(self.max_yaw,
                                          self.speed * curvature))

        # 장애물에 너무 가깝지 않으면 일정한 저속을 유지한다.
        # 긴급 정지는 control()의 stop_distance 조건에서 처리한다.
        speed = self.speed
        if front is not None and front < 0.70:
            speed = self.speed * 0.60

        cmd = Twist()
        cmd.linear.x = speed
        cmd.angular.z = yaw_rate
        self.cmd_pub.publish(cmd)

    def control(self):
        front = self.front_range()
        if front is None:
            self.stop()
            return

        if front <= self.stop_dist:
            self.stop()
            if self.last_log_mode != 'STOP':
                self.get_logger().warn(
                    f'Obstacle too close ({front:.2f} m): STOP')
                self.last_log_mode = 'STOP'
            return

        global_pts = self.points(self.global_path)
        local_pts = self.points(self.local_path)

        if len(global_pts) < 2:
            self.stop()
            return

        pose = self.robot_pose()
        if pose is None:
            self.stop()
            return
        robot, yaw = pose

        # Enter LOCAL only when an obstacle is ahead and Nature has supplied
        # a usable path. Never fall back to GLOBAL through a nearby obstacle.
        if self.mode == 'GLOBAL':
            if front < self.trigger:
                if len(local_pts) >= 2:
                    self.mode = 'LOCAL'
                    self.clear_count = 0
                    self.get_logger().info(
                        'Obstacle detected: switching to NATURE LOCAL path')
                else:
                    self.stop()
                    if self.last_log_mode != 'WAIT_LOCAL':
                        self.get_logger().warn(
                            'Obstacle detected, but Nature local path is '
                            'not usable. Waiting safely.')
                        self.last_log_mode = 'WAIT_LOCAL'
                    return

        # Stay in LOCAL until the end of the detour approaches the original
        # global path and the front has remained clear for several cycles.
        if self.mode == 'LOCAL':
            if len(local_pts) < 2:
                self.stop()
                return

            detour_end = local_pts[-1]
            end_to_global = self.nearest_distance(detour_end, global_pts)
            robot_to_end = distance(robot, detour_end)

            if front >= self.clear_dist:
                self.clear_count += 1
            else:
                self.clear_count = 0

            # Require both: near the end of Nature's path, and its endpoint
            # is close to the original global path. Clear front for 1.5 sec.
            if (robot_to_end <= 0.60
                    and end_to_global <= self.rejoin_tol
                    and self.clear_count >= 30):
                self.mode = 'GLOBAL'
                self.clear_count = 0
                self.get_logger().info(
                    'Detour complete: rejoining original GLOBAL path')
            else:
                target = self.select_target(local_pts, robot)
                if target is None:
                    self.stop()
                    return
                self.publish_tracking_command(target, robot, yaw, front)
                return

        target = self.select_target(global_pts, robot)
        if target is None:
            self.stop()
            return

        self.publish_tracking_command(target, robot, yaw, front)


def main(args=None):
    rclpy.init(args=args)
    node = GlobalLocalFollower()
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
