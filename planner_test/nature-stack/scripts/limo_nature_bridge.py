#!/usr/bin/env python3
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy

from nav_msgs.msg import Odometry, OccupancyGrid, Path
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener


def quaternion_yaw(q):
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    )


class LimoNatureBridge(Node):
    def __init__(self):
        super().__init__('limo_nature_bridge')

        self.map_msg = None
        self.odom_msg = None
        self.path_msg = None
        self.scan_msg = None

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        map_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL
        )

        self.create_subscription(OccupancyGrid, '/map', self.map_cb, map_qos)
        self.create_subscription(Odometry, '/odom', self.odom_cb, 10)
        self.create_subscription(Path, '/global_path', self.path_cb, 10)
        self.create_subscription(LaserScan, '/scan', self.scan_cb, 10)

        self.grid_pub = self.create_publisher(
            OccupancyGrid, '/nature/occupancy_grid', 1
        )
        self.seg_pub = self.create_publisher(
            OccupancyGrid, '/nature/segmentation_grid', 1
        )
        self.odom_pub = self.create_publisher(
            Odometry, '/nature/odometry', 10
        )
        self.path_pub = self.create_publisher(
            Path, '/nature/global_path', 1
        )
        self.local_map_path_pub = self.create_publisher(
            Path, '/nature/local_path_map', 10
        )

        self.create_subscription(Path, '/nature/local_path', self.local_path_cb, 10)
        self.create_timer(0.1, self.publish_inputs)

        self.get_logger().info(
            'LIMO-Nature bridge started: map + live LaserScan'
        )

    def map_cb(self, msg):
        self.map_msg = msg

    def odom_cb(self, msg):
        self.odom_msg = msg

    def path_cb(self, msg):
        self.path_msg = msg

    def scan_cb(self, msg):
        self.scan_msg = msg

    def local_path_cb(self, msg):
        try:
            source_frame = msg.header.frame_id or 'odom'
            tf = self.tf_buffer.lookup_transform(
                'map', source_frame, rclpy.time.Time()
            )

            tx = tf.transform.translation.x
            ty = tf.transform.translation.y
            yaw_tf = quaternion_yaw(tf.transform.rotation)

            out = Path()
            out.header = msg.header
            out.header.frame_id = 'map'

            for pose in msg.poses:
                p = type(pose)()
                p.header = pose.header
                p.header.frame_id = 'map'

                x = pose.pose.position.x
                y = pose.pose.position.y
                p.pose.position.x = (
                    tx + math.cos(yaw_tf) * x - math.sin(yaw_tf) * y
                )
                p.pose.position.y = (
                    ty + math.sin(yaw_tf) * x + math.cos(yaw_tf) * y
                )
                p.pose.position.z = 0.0

                yaw = quaternion_yaw(pose.pose.orientation)
                yaw_map = yaw_tf + yaw
                p.pose.orientation.z = math.sin(yaw_map / 2.0)
                p.pose.orientation.w = math.cos(yaw_map / 2.0)
                out.poses.append(p)

            self.local_map_path_pub.publish(out)

        except Exception as ex:
            self.get_logger().warning(
                f'Local path transform failed: {ex}',
                throttle_duration_sec=3.0
            )

    def add_live_scan_obstacles(self, data, src, width, height):
        """Overlay current scan endpoints onto the static map for this cycle."""
        scan = self.scan_msg
        if scan is None or not scan.ranges:
            return

        try:
            frame = scan.header.frame_id or 'laser_link'
            tf = self.tf_buffer.lookup_transform(
                'map',
                frame,
                rclpy.time.Time(),
                timeout=rclpy.duration.Duration(seconds=0.1)
            )

            tx = tf.transform.translation.x
            ty = tf.transform.translation.y
            yaw_tf = quaternion_yaw(tf.transform.rotation)
            cos_tf = math.cos(yaw_tf)
            sin_tf = math.sin(yaw_tf)

            resolution = src.info.resolution
            if resolution <= 0.0:
                return

            origin = src.info.origin.position
            origin_yaw = quaternion_yaw(src.info.origin.orientation)
            cos_origin = math.cos(origin_yaw)
            sin_origin = math.sin(origin_yaw)

            # Overlay non-static scan endpoints only. Do not double-inflate:
            # the Nature footprint and Manager both apply vehicle clearance.
            inflation_cells = 0  # footprint clearance is checked by Nature and Manager
            max_valid_range = min(
                scan.range_max - 0.03,
                8.0
            )

            for i, distance in enumerate(scan.ranges):
                if not math.isfinite(distance):
                    continue
                if distance < max(scan.range_min, 0.05):
                    continue
                # Ignore max-range readings: they do not indicate an obstacle.
                if distance >= max_valid_range:
                    continue

                angle = scan.angle_min + i * scan.angle_increment
                x_scan = distance * math.cos(angle)
                y_scan = distance * math.sin(angle)

                # Laser frame -> map frame.
                x_map = tx + cos_tf * x_scan - sin_tf * y_scan
                y_map = ty + sin_tf * x_scan + cos_tf * y_scan

                # Map frame -> occupancy-grid cell coordinates.
                dx = x_map - origin.x
                dy = y_map - origin.y
                local_x = cos_origin * dx + sin_origin * dy
                local_y = -sin_origin * dx + cos_origin * dy

                ix = int(math.floor(local_x / resolution))
                iy = int(math.floor(local_y / resolution))

                if not (0 <= ix < width and 0 <= iy < height):
                    continue

                # Ignore LiDAR endpoints matching existing static walls.
                # src.data is ROS row-major; data is Nature column-major.
                wall_tolerance = max(
                    1, int(math.ceil(0.075 / resolution))
                )

                is_static_wall = False

                for wx in range(-wall_tolerance, wall_tolerance + 1):
                    for wy in range(-wall_tolerance, wall_tolerance + 1):

                        if wx * wx + wy * wy > wall_tolerance * wall_tolerance:
                            continue

                        sx = ix + wx
                        sy = iy + wy

                        if 0 <= sx < width and 0 <= sy < height:
                            static_value = src.data[sy * width + sx]

                            if static_value >= 65:
                                is_static_wall = True
                                break

                    if is_static_wall:
                        break

                if is_static_wall:
                    continue

                # Only overlay obstacles detected in known free space.
                if src.data[iy * width + ix] != 0:
                    continue

                for ox in range(-inflation_cells, inflation_cells + 1):
                    for oy in range(-inflation_cells, inflation_cells + 1):
                        if ox * ox + oy * oy > inflation_cells * inflation_cells:
                            continue

                        cx = ix + ox
                        cy = iy + oy
                        if 0 <= cx < width and 0 <= cy < height:
                            # Nature expects column-major indexing: ix * height + iy.
                            data[cx * height + cy] = 100

        except Exception as ex:
            self.get_logger().warning(
                f'Live scan overlay unavailable; publishing static map only: {ex}',
                throttle_duration_sec=3.0
            )

    def publish_inputs(self):
        if self.map_msg is not None:
            src = self.map_msg
            width = src.info.width
            height = src.info.height

            if (
                width > 0 and height > 0
                and len(src.data) == width * height
            ):
                out = OccupancyGrid()
                out.header = src.header
                out.info = src.info

                # Convert ROS row-major layout to Nature's column-major layout.
                data = [0] * (width * height)
                for y in range(height):
                    for x in range(width):
                        value = src.data[y * width + x]
                        if value < 0:
                            converted = 100  # unknown space is not traversable
                        elif value >= 50:
                            converted = 100
                        else:
                            converted = 0
                        data[x * height + y] = converted

                # Add live LiDAR obstacle endpoints on top of the static map.
                self.add_live_scan_obstacles(data, src, width, height)

                out.data = data
                self.grid_pub.publish(out)

                seg = OccupancyGrid()
                seg.header = out.header
                seg.info = out.info
                seg.data = [0] * (width * height)
                self.seg_pub.publish(seg)

        if self.path_msg is not None:
            self.path_pub.publish(self.path_msg)

        if self.odom_msg is not None:
            src = self.odom_msg
            try:
                tf = self.tf_buffer.lookup_transform(
                    'map', 'odom', rclpy.time.Time()
                )

                tx = tf.transform.translation.x
                ty = tf.transform.translation.y
                yaw_tf = quaternion_yaw(tf.transform.rotation)

                p = src.pose.pose.position
                yaw = quaternion_yaw(src.pose.pose.orientation)

                x_map = tx + math.cos(yaw_tf) * p.x - math.sin(yaw_tf) * p.y
                y_map = ty + math.sin(yaw_tf) * p.x + math.cos(yaw_tf) * p.y
                yaw_map = yaw_tf + yaw

                out = Odometry()
                out.header = src.header
                out.header.frame_id = 'map'
                out.child_frame_id = 'base_link'
                out.pose = src.pose
                out.pose.pose.position.x = x_map
                out.pose.pose.position.y = y_map
                out.pose.pose.orientation.x = 0.0
                out.pose.pose.orientation.y = 0.0
                out.pose.pose.orientation.z = math.sin(yaw_map / 2.0)
                out.pose.pose.orientation.w = math.cos(yaw_map / 2.0)
                out.twist = src.twist
                self.odom_pub.publish(out)

            except Exception as ex:
                self.get_logger().warning(
                    f'Waiting for map->odom TF: {ex}',
                    throttle_duration_sec=3.0
                )


def main():
    rclpy.init()
    node = LimoNatureBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
