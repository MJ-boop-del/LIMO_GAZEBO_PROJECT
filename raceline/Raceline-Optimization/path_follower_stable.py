#!/usr/bin/env python3
"""Conservative closed-loop Pure Pursuit follower for ROS 2 Humble / LIMO.

Input: /global_path (nav_msgs/Path, usually map frame)
Output: /cmd_vel (geometry_msgs/Twist; bridge/adapter must be running)

Intended for controlled, slow Gazebo tests, not a guarantee of collision-free racing.
"""
import math

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.duration import Duration
from nav_msgs.msg import Path
from geometry_msgs.msg import Twist
from tf2_ros import Buffer, TransformListener, TransformException


def angle_diff(a, b):
    return math.atan2(math.sin(a - b), math.cos(a - b))


class StablePurePursuit(Node):
    def __init__(self):
        super().__init__('pure_pursuit_controller')
        self.declare_parameter('speed', 0.15)
        self.declare_parameter('lookahead', 0.50)
        self.declare_parameter('max_curvature', 2.5)
        self.declare_parameter('max_angular_speed', 0.40)
        self.declare_parameter('max_angular_accel', 0.8)
        self.declare_parameter('max_path_error', 0.40)
        self.declare_parameter('jump_distance', 0.24)
        self.declare_parameter('jump_yaw', 0.50)
        self.declare_parameter('control_period', 0.05)
        self.declare_parameter('output_topic', '/cmd_vel')
        self.declare_parameter('base_frame', 'base_link')
        self.speed = float(self.get_parameter('speed').value)
        self.lookahead = float(self.get_parameter('lookahead').value)
        self.max_curvature = float(self.get_parameter('max_curvature').value)
        self.max_angular_speed = float(self.get_parameter('max_angular_speed').value)
        self.max_angular_accel = float(self.get_parameter('max_angular_accel').value)
        self.max_path_error = float(self.get_parameter('max_path_error').value)
        self.jump_distance = float(self.get_parameter('jump_distance').value)
        self.jump_yaw = float(self.get_parameter('jump_yaw').value)
        self.period = float(self.get_parameter('control_period').value)
        self.base_frame = str(self.get_parameter('base_frame').value)
        out_topic = str(self.get_parameter('output_topic').value)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.cmd_pub = self.create_publisher(Twist, out_topic, 10)
        self.path_sub = self.create_subscription(Path, '/global_path', self.on_path, 10)
        self.points = []
        self.path_frame = 'map'
        self.nearest = None
        self.last_pose = None
        self.last_omega = 0.0
        self.last_tick = None
        self.last_msg_time = 0.0
        self.stopped_reason = None
        self.emergency_stop = False
        self.counter = 0
        self.timer = self.create_timer(self.period, self.tick)
        self.get_logger().info(
            f'STABLE Pure Pursuit running: /global_path -> {out_topic} '
            f'v={self.speed:.2f}m/s lookahead={self.lookahead:.2f}m')

    def on_path(self, msg):
        points = [(float(p.pose.position.x), float(p.pose.position.y)) for p in msg.poses]
        if len(points) < 3:
            self.get_logger().warn('Global Path has fewer than 3 points; stop')
            self.points = []
            self.nearest = None
            return
        frame = msg.header.frame_id or 'map'
        # Do not reset the nearest index if the same path is republished repeatedly.
        changed = (frame != self.path_frame or len(points) != len(self.points))
        if not changed and self.points:
            sample = [0, len(points)//2, len(points)-1]
            changed = any(math.hypot(points[i][0]-self.points[i][0],
                                     points[i][1]-self.points[i][1]) > .001 for i in sample)
        self.points = points
        self.path_frame = frame
        if changed:
            self.nearest = None
            self.last_pose = None
            self.last_omega = 0.0
            self.get_logger().info(f'Global Path received: {len(points)} points, frame={frame}')

    def stop(self, reason):
        self.last_omega = 0.0
        self.cmd_pub.publish(Twist())
        if self.stopped_reason != reason:
            self.get_logger().warn(f'STOP: {reason}')
            self.stopped_reason = reason

    def robot_pose(self):
        tf = self.tf_buffer.lookup_transform(
            self.path_frame, self.base_frame, Time(), timeout=Duration(seconds=0.05))
        now = self.get_clock().now()
        stamp = Time.from_msg(tf.header.stamp, clock_type=now.clock_type)
        age = (now - stamp).nanoseconds * 1e-9
        # Dynamic TF should be recent. A small negative age is OK with forward-dated transforms.
        if age > 0.60:
            raise ValueError(f'stale TF ({age:.2f}s old)')
        p = tf.transform.translation
        q = tf.transform.rotation
        yaw = math.atan2(2*(q.w*q.z + q.x*q.y), 1-2*(q.y*q.y + q.z*q.z))
        return float(p.x), float(p.y), yaw

    def nearest_index(self, x, y):
        n = len(self.points)
        if self.nearest is None:
            ids = range(n)
        else:
            # Track progression: allow a few points backward for noise, some forward.
            ids = [(self.nearest + delta) % n for delta in range(-7, 18)]
        return min(ids, key=lambda i: math.hypot(self.points[i][0]-x,
                                                 self.points[i][1]-y))

    def target_point(self, x, y, nearest):
        n = len(self.points)
        # Build a target at a fixed arclength along the original path.
        # Start near the closest path vertex, then interpolate along forward segments.
        distance = math.hypot(self.points[nearest][0]-x,
                              self.points[nearest][1]-y)
        remaining = max(0.0, self.lookahead - distance)
        if remaining == 0:
            remaining = self.lookahead
        for offset in range(n):
            a = self.points[(nearest + offset) % n]
            b = self.points[(nearest + offset + 1) % n]
            seg = math.hypot(b[0]-a[0], b[1]-a[1])
            if seg < 1e-9:
                continue
            if remaining <= seg:
                t = remaining / seg
                return (a[0] + t*(b[0]-a[0]), a[1] + t*(b[1]-a[1]))
            remaining -= seg
        return self.points[nearest]

    def tick(self):
        if self.emergency_stop:
            self.stop('localization jump latched: restart follower after checking pose')
            return
        if not self.points:
            self.stop('no /global_path')
            return
        try:
            x, y, yaw = self.robot_pose()
        except (TransformException, ValueError) as ex:
            self.stop(f'pose unavailable: {ex}')
            return

        now = self.get_clock().now().nanoseconds * 1e-9
        dt = self.period if self.last_tick is None else max(0.001, min(.15, now-self.last_tick))
        self.last_tick = now

        if self.last_pose is not None:
            old_x, old_y, old_yaw = self.last_pose
            moved = math.hypot(x-old_x, y-old_y)
            rotated = abs(angle_diff(yaw, old_yaw))
            if dt < .15 and (moved > self.jump_distance or rotated > self.jump_yaw):
                self.last_pose = (x, y, yaw)
                self.emergency_stop = True
                self.nearest = None
                self.stop(f'localization jump: {moved:.2f}m / {rotated:.2f}rad')
                return
        self.last_pose = (x, y, yaw)

        i = self.nearest_index(x, y)
        cx, cy = self.points[i]
        error = math.hypot(cx-x, cy-y)
        if error > self.max_path_error:
            self.stop(f'too far from path: {error:.2f}m')
            return
        self.nearest = i
        tx, ty = self.target_point(x, y, i)
        dx, dy = tx-x, ty-y
        local_x = math.cos(yaw)*dx + math.sin(yaw)*dy
        local_y = -math.sin(yaw)*dx + math.cos(yaw)*dy
        d2 = local_x*local_x + local_y*local_y
        if local_x < 0.06 or d2 < .02:
            self.stop(f'target not ahead: local_x={local_x:.2f}m')
            return
        curvature = 2.0*local_y/d2
        curvature = max(-self.max_curvature, min(self.max_curvature, curvature))
        # Slow down in turns and when off-center. Commanded yaw rate remains consistent with v*kappa.
        v = max(.08, self.speed/(1.0 + 0.22*abs(curvature) + 0.8*error))
        if abs(curvature) > 1e-6:
            v = min(v, self.max_angular_speed/abs(curvature))
        desired_omega = v*curvature
        limit = self.max_angular_accel*dt
        omega = max(self.last_omega-limit, min(self.last_omega+limit, desired_omega))
        self.last_omega = omega
        cmd = Twist()
        cmd.linear.x = float(v)
        cmd.angular.z = float(omega)
        self.cmd_pub.publish(cmd)
        self.stopped_reason = None
        self.counter += 1
        if self.counter % 20 == 0:
            self.get_logger().info(
                f'i={i} err={error:.2f} target=({tx:.2f},{ty:.2f}) '
                f'local=({local_x:.2f},{local_y:.2f}) v={v:.2f} '
                f'k={curvature:.2f} omega={omega:.2f}')


def main():
    rclpy.init()
    node = StablePurePursuit()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        for _ in range(10):
            if rclpy.ok():
                node.cmd_pub.publish(Twist())
                rclpy.spin_once(node, timeout_sec=0.02)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
