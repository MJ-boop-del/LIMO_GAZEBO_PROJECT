#!/usr/bin/env python3

import math
import time

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Path, OccupancyGrid
from tf2_ros import Buffer, TransformListener


class PathModeManager(Node):

    def __init__(self):
        super().__init__('path_mode_manager')

        # LIMO 크기 및 안전 설정
        self.declare_parameter('max_speed', 0.08)
        self.declare_parameter('robot_width', 0.22)
        self.declare_parameter('safety_margin', 0.05)

        # 장애물 감지 및 복귀
        self.declare_parameter('lookahead_distance', 1.5)
        self.declare_parameter('rejoin_distance', 0.30)

        # 처음에는 Local Path가 검증되지 않았으므로
        # 안전한 후보 경로만 사용
        self.max_speed = float(
            self.get_parameter('max_speed').value
        )

        self.robot_radius = (
            float(self.get_parameter('robot_width').value) / 2.0
            + float(self.get_parameter('safety_margin').value)
        )

        self.lookahead = float(
            self.get_parameter('lookahead_distance').value
        )

        self.rejoin_distance = float(
            self.get_parameter('rejoin_distance').value
        )

        self.mode = 'STOP'

        self.global_cmd = None
        self.local_cmd = None

        self.global_path = None
        self.local_path = None
        self.static_map = None
        self.scan = None

        self.global_time = 0.0
        self.local_time = 0.0
        self.scan_time = 0.0
        self.local_path_time = 0.0

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(
            self.tf_buffer, self
        )

        self.create_subscription(
            Twist, '/global_cmd_vel',
            self.global_callback, 10
        )

        self.create_subscription(
            Twist, '/local_cmd_vel',
            self.local_callback, 10
        )

        self.create_subscription(
            Path, '/global_path',
            self.global_path_callback, 10
        )

        self.create_subscription(
            Path, '/nature/local_path',
            self.local_path_callback, 10
        )

        self.create_subscription(
            LaserScan, '/scan',
            self.scan_callback, 10
        )

        self.create_subscription(
            OccupancyGrid, '/map',
            self.map_callback, 10
        )

        self.cmd_pub = self.create_publisher(
            Twist, '/cmd_vel', 10
        )

        self.create_timer(0.05, self.control_loop)

        self.get_logger().info(
            'Global/Local Path Manager started'
        )

    def global_callback(self, msg):
        self.global_cmd = msg
        self.global_time = time.monotonic()

    def local_callback(self, msg):
        self.local_cmd = msg
        self.local_time = time.monotonic()

    def global_path_callback(self, msg):
        self.global_path = msg

    def local_path_callback(self, msg):
        self.local_path = msg
        self.local_path_time = time.monotonic()

    def scan_callback(self, msg):
        self.scan = msg
        self.scan_time = time.monotonic()

    def map_callback(self, msg):
        self.static_map = msg

    def robot_pose(self):
        try:
            tf = self.tf_buffer.lookup_transform(
                'map', 'base_link',
                rclpy.time.Time()
            )

            x = tf.transform.translation.x
            y = tf.transform.translation.y

            q = tf.transform.rotation

            yaw = math.atan2(
                2.0 * (q.w * q.z + q.x * q.y),
                1.0 - 2.0 * (q.y*q.y + q.z*q.z)
            )

            return x, y, yaw

        except Exception:
            return None

    def map_value(self, x, y):

        if self.static_map is None:
            return -1

        info = self.static_map.info

        ox = info.origin.position.x
        oy = info.origin.position.y

        q = info.origin.orientation
        origin_yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y*q.y + q.z*q.z)
        )

        dx = x - ox
        dy = y - oy

        c = math.cos(origin_yaw)
        s = math.sin(origin_yaw)

        mx = int(math.floor((c*dx + s*dy) / info.resolution))
        my = int(math.floor((-s*dx + c*dy) / info.resolution))

        if not (0 <= mx < info.width and 0 <= my < info.height):
            return -1

        return self.static_map.data[my * info.width + mx]

    def near_static_wall(self, x, y):

        if self.static_map is None:
            return True

        resolution = self.static_map.info.resolution

        # 지도/위치추정 오차를 고려한 벽 주변 허용 영역
        radius = 0.15

        cells = int(math.ceil(radius / resolution))

        for ix in range(-cells, cells + 1):
            for iy in range(-cells, cells + 1):

                dx = ix * resolution
                dy = iy * resolution

                if math.hypot(dx, dy) > radius:
                    continue

                value = self.map_value(x + dx, y + dy)

                if value >= 65:
                    return True

        return False

    def scan_obstacles(self):

        if self.scan is None:
            return None

        frame = self.scan.header.frame_id

        try:
            tf = self.tf_buffer.lookup_transform(
                'map', frame,
                rclpy.time.Time()
            )
        except Exception:
            return None

        tx = tf.transform.translation.x
        ty = tf.transform.translation.y

        q = tf.transform.rotation

        yaw = math.atan2(
            2.0 * (q.w*q.z + q.x*q.y),
            1.0 - 2.0 * (q.y*q.y + q.z*q.z)
        )

        points = []

        for i, distance in enumerate(self.scan.ranges):

            if not math.isfinite(distance):
                continue

            if not (
                self.scan.range_min
                <= distance
                <= self.scan.range_max
            ):
                continue

            angle = (
                self.scan.angle_min
                + i * self.scan.angle_increment
                + yaw
            )

            x = tx + distance * math.cos(angle)
            y = ty + distance * math.sin(angle)

            # 기존 지도에 있는 벽은 새 장애물에서 제외
            if self.near_static_wall(x, y):
                continue

            # 지도에서 확인된 자유 공간의 물체만 후보로 사용
            if self.map_value(x, y) != 0:
                continue

            points.append((x, y))

        return points

    def path_points(self, path):

        if path is None or path.header.frame_id != 'map':
            return []

        return [
            (p.pose.position.x, p.pose.position.y)
            for p in path.poses
        ]

    def nearest_index(self, points, x, y):

        if not points:
            return None

        return min(
            range(len(points)),
            key=lambda i: math.hypot(
                points[i][0] - x,
                points[i][1] - y
            )
        )

    def path_blocked(self, points, obstacles, pose):

        if not points or obstacles is None or pose is None:
            return None

        rx, ry, yaw = pose

        nearest = self.nearest_index(points, rx, ry)

        if nearest is None:
            return None

        # 현재 위치부터 경로를 따라 전방 구간 검사
        selected = []
        distance_along = 0.0

        prev = (rx, ry)

        for i in range(nearest, len(points)):

            p = points[i]

            distance_along += math.hypot(
                p[0] - prev[0],
                p[1] - prev[1]
            )

            if distance_along > self.lookahead:
                break

            selected.append(p)
            prev = p

        if not selected:
            return None

        for ox, oy in obstacles:
            for px, py in selected:

                if math.hypot(
                    ox - px, oy - py
                ) < self.robot_radius:
                    return True

        return False

    def local_path_safe(self, points, obstacles):

        if len(points) < 3 or obstacles is None:
            return False

        # 점 사이를 보간해 충돌 검사
        for i in range(len(points) - 1):

            ax, ay = points[i]
            bx, by = points[i + 1]

            length = math.hypot(bx - ax, by - ay)

            steps = max(1, int(math.ceil(length / 0.05)))

            for j in range(steps + 1):

                t = j / steps

                x = ax + t * (bx - ax)
                y = ay + t * (by - ay)

                # 미확인/점유 공간은 통과 불가
                value = self.map_value(x, y)

                if value != 0:
                    self.report_safety_failure(
                        'MAP_OCCUPIED_OR_UNKNOWN',
                        x, y, value
                    )
                    return False

                # 기존 벽과 차체 사이의 여유 확보
                if self.near_wall_for_vehicle(x, y):
                    self.report_safety_failure(
                        'TOO_CLOSE_TO_WALL',
                        x, y, value
                    )
                    return False

                for ox, oy in obstacles:
                    if math.hypot(
                        x - ox, y - oy
                    ) < self.robot_radius:
                        self.report_safety_failure(
                            'DYNAMIC_OBSTACLE',
                            x, y, value
                        )
                        return False

        return True

    def nearest_wall_distance(self, x, y):

        if self.static_map is None:
            return None

        resolution = self.static_map.info.resolution

        search_radius = 0.50
        cells = int(math.ceil(search_radius / resolution))

        nearest = float('inf')

        for ix in range(-cells, cells + 1):
            for iy in range(-cells, cells + 1):

                dx = ix * resolution
                dy = iy * resolution

                distance = math.hypot(dx, dy)

                if distance > search_radius:
                    continue

                value = self.map_value(x + dx, y + dy)

                if value >= 65:
                    nearest = min(nearest, distance)

        if math.isinf(nearest):
            return None

        return nearest

    def report_safety_failure(self, reason, x, y, value):
        now = time.monotonic()

        if not hasattr(self, 'last_safety_log'):
            self.last_safety_log = 0.0

        if now - self.last_safety_log > 2.0:
            self.last_safety_log = now

            wall_distance = self.nearest_wall_distance(x, y)

            self.get_logger().warn(
                f'SAFETY FAIL: {reason}, '
                f'x={x:.3f}, y={y:.3f}, '
                f'map_value={value}, '
                f'wall_distance={wall_distance}'
            )

    def near_wall_for_vehicle(self, x, y):

        if self.static_map is None:
            return True

        resolution = self.static_map.info.resolution

        cells = int(
            math.ceil(self.robot_radius / resolution)
        )

        for ix in range(-cells, cells + 1):
            for iy in range(-cells, cells + 1):

                dx = ix * resolution
                dy = iy * resolution

                if math.hypot(dx, dy) > self.robot_radius:
                    continue

                value = self.map_value(x + dx, y + dy)

                if value != 0:
                    return True

        return False

    def set_mode(self, mode):

        if mode != self.mode:
            self.mode = mode
            self.get_logger().info(
                f'Mode changed: {mode}'
            )

    def publish_cmd(self, cmd):

        out = Twist()

        out.linear.x = max(
            0.0,
            min(float(cmd.linear.x), self.max_speed)
        )

        out.angular.z = float(cmd.angular.z)

        self.cmd_pub.publish(out)

    def stop(self, reason='UNKNOWN'):
        if self.mode != 'STOP':
            self.get_logger().warn(
                f'STOP reason: {reason}'
            )
        self.set_mode('STOP')
        self.cmd_pub.publish(Twist())

    def control_loop(self):

        now = time.monotonic()

        if now - self.scan_time > 0.5:
            self.stop('SCAN_TIMEOUT')
            return

        if self.static_map is None:
            self.stop('MAP_MISSING')
            return

        if self.global_path is None:
            self.stop('GLOBAL_PATH_MISSING')
            return

        pose = self.robot_pose()

        if pose is None:
            self.stop('ROBOT_TF_MISSING')
            return

        obstacles = self.scan_obstacles()

        if obstacles is None:
            self.stop('LASER_TF_MISSING')
            return

        global_points = self.path_points(
            self.global_path
        )

        local_points = self.path_points(
            self.local_path
        )

        blocked = self.path_blocked(
            global_points, obstacles, pose
        )

        if blocked is None:
            self.stop('PATH_CHECK_FAILED')
            return

        global_ready = (
            self.global_cmd is not None
            and now - self.global_time < 0.5
        )

        local_cmd_ok = (
            self.local_cmd is not None
            and now - self.local_time < 0.5
        )

        local_path_fresh = (
            self.local_path is not None
            and now - self.local_path_time < 0.5
        )

        local_path_collision_free = (
            local_path_fresh
            and self.local_path_safe(local_points, obstacles)
        )

        local_ready = (
            local_cmd_ok
            and local_path_fresh
            and local_path_collision_free
        )

        if blocked and not local_ready:
            if not hasattr(self, 'last_local_debug'):
                self.last_local_debug = 0.0

            if now - self.last_local_debug > 2.0:
                self.last_local_debug = now

                self.get_logger().warn(
                    f'LOCAL CHECK: '
                    f'cmd={local_cmd_ok}, '
                    f'fresh={local_path_fresh}, '
                    f'safe={local_path_collision_free}, '
                    f'points={len(local_points)}, '
                    f'obstacles={len(obstacles)}'
                )

        # 이미 회피 중이면, 경로에 복귀할 때까지 유지
        if self.mode == 'LOCAL':

            rx, ry, _ = pose

            nearest = self.nearest_index(
                global_points, rx, ry
            )

            dist_to_global = math.hypot(
                global_points[nearest][0] - rx,
                global_points[nearest][1] - ry
            )

            if (
                not blocked
                and dist_to_global < self.rejoin_distance
                and global_ready
            ):
                self.set_mode('GLOBAL')
                self.publish_cmd(self.global_cmd)
                return

            if local_ready:
                self.publish_cmd(self.local_cmd)
                return

            self.stop('LOCAL_PATH_UNSAFE_OR_STALE')
            return

        if blocked:

            if local_ready:
                self.set_mode('LOCAL')
                self.publish_cmd(self.local_cmd)
            else:
                self.stop('BLOCKED_LOCAL_NOT_READY')

        else:

            if global_ready:
                self.set_mode('GLOBAL')
                self.publish_cmd(self.global_cmd)
            else:
                self.stop('GLOBAL_CMD_STALE')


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
