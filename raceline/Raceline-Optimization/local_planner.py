#!/usr/bin/env python3

import math
import copy

import rclpy
from rclpy.node import Node
from rclpy.time import Time

from nav_msgs.msg import Path
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool

import tf2_ros


class LocalPlanner(Node):

    def __init__(self):
        super().__init__('local_planner')

        # 기본 설정
        self.map_frame = 'map'
        self.base_frame = 'base_link'

        self.lookahead_length = 5.0
        self.obstacle_check_length = 4.0

        # 장애물과 경로 사이의 거리 기준
        self.obstacle_path_threshold = 0.50
        self.collision_threshold = 0.35

        # 좌우 우회 경로의 최대 이동 거리
        self.max_offset = 0.55

        # 장애물 앞뒤에서 경로를 부드럽게 변경할 거리
        self.offset_start = 0.35
        self.offset_end = 1.40

        self.global_path = None
        self.scan = None

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(
            self.tf_buffer, self
        )

        self.path_sub = self.create_subscription(
            Path,
            '/global_path',
            self.path_callback,
            10
        )

        self.scan_sub = self.create_subscription(
            LaserScan,
            '/scan',
            self.scan_callback,
            10
        )

        self.local_path_pub = self.create_publisher(
            Path,
            '/local_path',
            10
        )

        self.planned_path_pub = self.create_publisher(
            Path,
            '/planned_path',
            10
        )

        self.blocked_pub = self.create_publisher(
            Bool,
            '/planner_blocked',
            10
        )

        self.timer = self.create_timer(
            0.1,
            self.planning_loop
        )

        self.last_status = None

        self.get_logger().info(
            'Local Planner started. Visualization only; no /cmd_vel.'
        )

    def path_callback(self, msg):
        if len(msg.poses) >= 3:
            self.global_path = msg

    def scan_callback(self, msg):
        self.scan = msg

    @staticmethod
    def distance(a, b):
        return math.hypot(a[0] - b[0], a[1] - b[1])

    @staticmethod
    def yaw_from_quaternion(q):
        return math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        )

    def get_robot_pose(self):
        transform = self.tf_buffer.lookup_transform(
            self.map_frame,
            self.base_frame,
            Time()
        )

        t = transform.transform.translation
        q = transform.transform.rotation

        return (
            (t.x, t.y),
            self.yaw_from_quaternion(q)
        )

    def get_scan_points(self):
        """
        LaserScan 점들을 map 좌표계로 변환한다.
        로봇 뒤쪽의 점과 지나치게 먼 점은 제외한다.
        """
        transform = self.tf_buffer.lookup_transform(
            self.map_frame,
            self.scan.header.frame_id,
            Time()
        )

        t = transform.transform.translation
        q = transform.transform.rotation
        yaw = self.yaw_from_quaternion(q)

        cos_yaw = math.cos(yaw)
        sin_yaw = math.sin(yaw)

        points = []
        angle = self.scan.angle_min

        for r in self.scan.ranges:

            # 전방 약 160도 범위의 점만 사용
            if (
                abs(angle) <= math.radians(80.0)
                and math.isfinite(r)
                and self.scan.range_min <= r <= min(
                    self.scan.range_max, 4.0
                )
            ):
                # laser_link 좌표
                lx = r * math.cos(angle)
                ly = r * math.sin(angle)

                # map 좌표
                mx = t.x + cos_yaw * lx - sin_yaw * ly
                my = t.y + sin_yaw * lx + cos_yaw * ly

                points.append((mx, my))

            angle += self.scan.angle_increment

        return points

    def make_forward_path(self, robot_xy):
        """
        로봇에서 가장 가까운 경로점을 찾고,
        폐곡선 경로라고 가정하여 앞쪽 순서로 재구성한다.
        """
        poses = self.global_path.poses

        coords = [
            (p.pose.position.x, p.pose.position.y)
            for p in poses
        ]

        nearest = min(
            range(len(coords)),
            key=lambda i: self.distance(coords[i], robot_xy)
        )

        ordered_indices = []
        arc_lengths = []
        total = 0.0

        for step in range(len(coords)):
            idx = (nearest + step) % len(coords)

            if step > 0:
                prev_idx = ordered_indices[-1]
                total += self.distance(
                    coords[prev_idx], coords[idx]
                )

            ordered_indices.append(idx)
            arc_lengths.append(total)

            if total >= self.lookahead_length:
                break

        return coords, ordered_indices, arc_lengths

    def find_first_obstacle(
        self, scan_points, coords, indices, arc_lengths
    ):
        """
        글로벌 경로에서 가까우면서 앞쪽에 있는 라이다 점 중
        가장 먼저 만나는 장애물 후보를 찾는다.
        """
        best = None

        for point in scan_points:
            closest_i = min(
                range(len(indices)),
                key=lambda j: self.distance(
                    point, coords[indices[j]]
                )
            )

            s = arc_lengths[closest_i]
            lateral_distance = self.distance(
                point, coords[indices[closest_i]]
            )

            if (
                0.20 < s < self.obstacle_check_length
                and lateral_distance < self.obstacle_path_threshold
            ):
                if best is None or s < best[0]:
                    best = (s, point)

        return best

    @staticmethod
    def smoothstep(value):
        value = max(0.0, min(1.0, value))
        return value * value * (3.0 - 2.0 * value)

    def offset_amount(self, s, obstacle_s, side):
        """
        장애물 근처에서만 경로를 옆으로 이동시킨다.
        이동 시작과 종료 구간은 부드럽게 연결한다.
        """
        d = abs(s - obstacle_s)

        if d <= self.offset_start:
            weight = 1.0
        elif d >= self.offset_end:
            weight = 0.0
        else:
            u = (
                (self.offset_end - d)
                / (self.offset_end - self.offset_start)
            )
            weight = self.smoothstep(u)

        return side * self.max_offset * weight

    def build_candidate(
        self, side, obstacle_s, coords, indices, arc_lengths
    ):
        """
        글로벌 경로의 전방 구간에 좌우 오프셋을 적용한다.
        """
        candidate = {}

        for j, idx in enumerate(indices):
            if j + 1 < len(indices):
                next_idx = indices[j + 1]
            else:
                next_idx = (idx + 1) % len(coords)

            x, y = coords[idx]
            nx, ny = coords[next_idx]

            dx = nx - x
            dy = ny - y
            norm = math.hypot(dx, dy)

            if norm < 1e-6:
                continue

            # 경로 진행 방향의 왼쪽 법선
            normal_x = -dy / norm
            normal_y = dx / norm

            offset = self.offset_amount(
                arc_lengths[j], obstacle_s, side
            )

            candidate[idx] = (
                x + normal_x * offset,
                y + normal_y * offset
            )

        return candidate

    def candidate_clearance(
        self, candidate, scan_points, coords, indices, arc_lengths
    ):
        """
        전방 경로가 라이다 점과 너무 가까운지 확인한다.
        이는 초기 필터이며, 로봇 형상이나 맵 경계를 완벽하게
        검사하는 충돌 검사는 아니다.
        """
        min_clearance = float('inf')

        for j, idx in enumerate(indices):
            if arc_lengths[j] > self.obstacle_check_length + 1.5:
                break

            point = candidate.get(idx, coords[idx])

            for obstacle in scan_points:
                d = self.distance(point, obstacle)
                min_clearance = min(min_clearance, d)

        return min_clearance

    def make_path_message(self, source_poses, coords_by_index, header):
        msg = Path()
        msg.header = copy.deepcopy(header)
        msg.header.stamp = self.get_clock().now().to_msg()

        for i, source in enumerate(source_poses):
            pose = copy.deepcopy(source)
            pose.header = copy.deepcopy(msg.header)

            if i in coords_by_index:
                x, y = coords_by_index[i]
                pose.pose.position.x = x
                pose.pose.position.y = y

            msg.poses.append(pose)

        return msg

    def planning_loop(self):
        if self.global_path is None or self.scan is None:
            return

        try:
            robot_xy, _ = self.get_robot_pose()
            scan_points = self.get_scan_points()

        except Exception as exc:
            self.get_logger().warn(
                f'TF not ready: {exc}',
                throttle_duration_sec=2.0
            )
            return

        coords, indices, arc_lengths = self.make_forward_path(
            robot_xy
        )

        obstacle = self.find_first_obstacle(
            scan_points, coords, indices, arc_lengths
        )

        selected_candidate = {}
        blocked = False

        if obstacle is not None:
            obstacle_s, obstacle_xy = obstacle

            left = self.build_candidate(
                1, obstacle_s, coords, indices, arc_lengths
            )
            right = self.build_candidate(
                -1, obstacle_s, coords, indices, arc_lengths
            )

            left_clearance = self.candidate_clearance(
                left, scan_points, coords, indices, arc_lengths
            )
            right_clearance = self.candidate_clearance(
                right, scan_points, coords, indices, arc_lengths
            )

            valid_left = left_clearance > self.collision_threshold
            valid_right = right_clearance > self.collision_threshold

            # 장애물과 좌우 후보 경로의 진단 정보
            nearest_path_distance = min(
                self.distance(obstacle_xy, coords[idx])
                for idx in indices
            )

            self.get_logger().info(
                f"Obstacle map=({obstacle_xy[0]:.2f}, "
                f"{obstacle_xy[1]:.2f}), "
                f"distance_to_global_path={nearest_path_distance:.2f}m, "
                f"left_clearance={left_clearance:.2f}m, "
                f"right_clearance={right_clearance:.2f}m, "
                f"threshold={self.collision_threshold:.2f}m, "
                f"valid_left={valid_left}, valid_right={valid_right}",
                throttle_duration_sec=2.0
            )

            if valid_left or valid_right:
                if valid_left and (
                    not valid_right or left_clearance >= right_clearance
                ):
                    selected_candidate = left
                else:
                    selected_candidate = right
            else:
                blocked = True

        # 우회할 수 없으면 글로벌 경로를 그대로 표시하되,
        # /planner_blocked=True를 발행한다.
        planned = self.make_path_message(
            self.global_path.poses,
            selected_candidate,
            self.global_path.header
        )

        self.planned_path_pub.publish(planned)

        # 로컬 경로는 현재 위치 앞쪽 구간만 발행한다.
        local = Path()
        local.header.frame_id = self.map_frame
        local.header.stamp = self.get_clock().now().to_msg()

        for idx, s in zip(indices, arc_lengths):
            if s > self.lookahead_length:
                break

            pose = copy.deepcopy(
                self.global_path.poses[idx]
            )
            pose.header = copy.deepcopy(local.header)

            if idx in selected_candidate:
                pose.pose.position.x = selected_candidate[idx][0]
                pose.pose.position.y = selected_candidate[idx][1]

            local.poses.append(pose)

        self.local_path_pub.publish(local)

        status = Bool()
        status.data = blocked
        self.blocked_pub.publish(status)

        if blocked != self.last_status:
            if blocked:
                self.get_logger().warn(
                    'No candidate passed the clearance filter. '
                    'Do not use this result to drive.'
                )
            else:
                self.get_logger().info(
                    'Planner clearance filter passed.'
                )

            self.last_status = blocked


def main(args=None):
    rclpy.init(args=args)
    node = LocalPlanner()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
