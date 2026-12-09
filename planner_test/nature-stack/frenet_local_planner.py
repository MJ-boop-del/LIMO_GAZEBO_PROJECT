#!/usr/bin/env python3
"""Frenet-lattice local path generator for the LIMO ROS 2 stack.

This node replaces nature_local_planner_node. It follows the existing closed
global raceline when clear; when the raceline is blocked, it samples smooth
lateral offsets, checks each candidate against OccupancyGrid and live LiDAR,
and publishes the lowest-cost safe path on /nature/local_path.

It does not publish velocity commands. The PathModeManager and the two path
followers keep their existing responsibilities.
"""
import bisect
from collections import deque
import math
import time
from collections import OrderedDict

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid, Path
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener


def wrap_angle(a):
    return math.atan2(math.sin(a), math.cos(a))


def yaw_from_quaternion(q):
    return math.atan2(2.0 * (q.w*q.z + q.x*q.y),
                      1.0 - 2.0 * (q.y*q.y + q.z*q.z))


def solve_quintic(y0, dy0, ddy0, y1, length):
    """Quintic d(u), u in [0,1], with start slope in metres/metre."""
    length = max(1e-3, length)
    a0 = y0
    a1 = dy0 * length
    a2 = 0.5 * ddy0 * length * length
    aa = y1 - (a0 + a1 + a2)
    bb = -(a1 + 2.0*a2)
    cc = -2.0*a2
    a3 = 10.0*aa - 4.0*bb + 0.5*cc
    a4 = -15.0*aa + 7.0*bb - cc
    a5 = 6.0*aa - 3.0*bb + 0.5*cc
    return (a0, a1, a2, a3, a4, a5)


def eval_poly(c, u):
    u = min(1.0, max(0.0, u))
    return (((((c[5]*u + c[4])*u + c[3])*u + c[2])*u + c[1])*u + c[0])


class ClosedReference:
    """Closed, piecewise cubic Hermite reference curve parameterized by arc s."""
    def __init__(self, points):
        clean = []
        for p in points:
            if not clean or math.dist(p, clean[-1]) > 1e-4:
                clean.append(p)
        if len(clean) > 2 and math.dist(clean[0], clean[-1]) < 1e-3:
            clean.pop()
        if len(clean) < 4:
            raise ValueError('global path needs at least four distinct points')
        self.p = clean
        n = len(clean)
        self.s = [0.0]
        for i in range(n):
            self.s.append(self.s[-1] + math.dist(clean[i], clean[(i+1) % n]))
        self.length = self.s[-1]
        if self.length < 3.0:
            raise ValueError('global path is not a closed lap')
        self.tangents = []
        for i in range(n):
            prev = clean[(i-1) % n]
            nxt = clean[(i+1) % n]
            dx, dy = nxt[0]-prev[0], nxt[1]-prev[1]
            norm = math.hypot(dx, dy)
            if norm < 1e-8:
                a, b = clean[i], clean[(i+1) % n]
                dx, dy = b[0]-a[0], b[1]-a[1]
                norm = max(1e-8, math.hypot(dx, dy))
            self.tangents.append((dx/norm, dy/norm))
        self.reject_counts = {}
        self.tested_candidates = 0
        
    def sample(self, s_value):
        s_value %= self.length
        i = bisect.bisect_right(self.s, s_value) - 1
        i = min(len(self.p)-1, max(0, i))
        j = (i+1) % len(self.p)
        seg = self.s[i+1] - self.s[i]
        u = min(1.0, max(0.0, (s_value-self.s[i])/max(seg, 1e-8)))
        u2, u3 = u*u, u*u*u
        h00, h10 = 2*u3-3*u2+1, u3-2*u2+u
        h01, h11 = -2*u3+3*u2, u3-u2
        p0, p1 = self.p[i], self.p[j]
        t0, t1 = self.tangents[i], self.tangents[j]
        x = h00*p0[0] + h10*seg*t0[0] + h01*p1[0] + h11*seg*t1[0]
        y = h00*p0[1] + h10*seg*t0[1] + h01*p1[1] + h11*seg*t1[1]
        dh00, dh10 = 6*u2-6*u, 3*u2-4*u+1
        dh01, dh11 = -6*u2+6*u, 3*u2-2*u
        dux = dh00*p0[0] + dh10*seg*t0[0] + dh01*p1[0] + dh11*seg*t1[0]
        duy = dh00*p0[1] + dh10*seg*t0[1] + dh01*p1[1] + dh11*seg*t1[1]
        yaw = math.atan2(duy, dux)
        ddh00, ddh10 = 12*u-6, 6*u-4
        ddh01, ddh11 = -12*u+6, 6*u-2
        ddux = ddh00*p0[0] + ddh10*seg*t0[0] + ddh01*p1[0] + ddh11*seg*t1[0]
        dduy = ddh00*p0[1] + ddh10*seg*t0[1] + ddh01*p1[1] + ddh11*seg*t1[1]
        speed = math.hypot(dux, duy)
        curvature = ((dux*dduy-duy*ddux)/(speed**3)
                     if speed > 1e-8 else 0.0)
        return x, y, yaw, curvature

    def project(self, x, y, yaw, hint=None):
        """Project onto nearby path segments; keep s continuous around a loop."""
        n = len(self.p)
        best = None
        best_cost = float('inf')
        for i in range(n):
            ax, ay = self.p[i]
            bx, by = self.p[(i+1) % n]
            dx, dy = bx-ax, by-ay
            den = dx*dx + dy*dy
            if den < 1e-10:
                continue
            t = max(0.0, min(1.0, ((x-ax)*dx+(y-ay)*dy)/den))
            px, py = ax+t*dx, ay+t*dy
            seg_yaw = math.atan2(dy, dx)
            ss = self.s[i] + t*math.sqrt(den)
            if hint is not None:
                forward = (ss-hint) % self.length
                signed = forward if forward <= self.length/2 else forward-self.length
                if abs(signed) > 2.0:
                    continue
            else:
                signed = 0.0
            ddx, ddy = x-px, y-py
            lateral = math.cos(seg_yaw)*ddy-math.sin(seg_yaw)*ddx
            heading_error = wrap_angle(yaw-seg_yaw)
            cost = ddx*ddx+ddy*ddy + 0.025*heading_error*heading_error
            if cost < best_cost:
                best_cost = cost
                best = (ss % self.length, lateral, seg_yaw, signed)
        if best is None and hint is not None:
            return self.project(x, y, yaw, None)
        return best


class Grid:
    def __init__(self, msg):
        self.msg = msg
        self.w = int(msg.info.width)
        self.h = int(msg.info.height)
        self.res = float(msg.info.resolution)
        self.data = msg.data
        self.ox = float(msg.info.origin.position.x)
        self.oy = float(msg.info.origin.position.y)
        self.oyaw = yaw_from_quaternion(msg.info.origin.orientation)
        self.co, self.si = math.cos(self.oyaw), math.sin(self.oyaw)
        # A local plan checks many poses against the same map. Cache a
        # conservative footprint stencil for quantized heading and sub-cell
        # position; this avoids repeating trigonometry for every map cell.
        self._yaw_bins = 360
        self._fraction_bins = 5
        self._stencil_cache = OrderedDict()
        self._stencil_cache_limit = 1024

    def cell(self, x, y):
        if self.res <= 0.0:
            return None
        dx, dy = x-self.ox, y-self.oy
        gx = math.floor((self.co*dx+self.si*dy)/self.res)
        gy = math.floor((-self.si*dx+self.co*dy)/self.res)
        if not (0 <= gx < self.w and 0 <= gy < self.h):
            return None
        return gx, gy, int(self.data[gy*self.w+gx])

    def footprint_clear(self, x, y, yaw, half_length, half_width, margin):
        """Check a rotated LIMO rectangle; unknown and out-of-map cells block."""
        center = self.cell(x, y)
        if center is None:
            return False
        ix, iy, _ = center
        dx, dy = x-self.ox, y-self.oy
        gx_f = (self.co*dx+self.si*dy)/self.res
        gy_f = (-self.si*dx+self.co*dy)/self.res
        fx, fy = gx_f-math.floor(gx_f), gy_f-math.floor(gy_f)
        yaw_rel = wrap_angle(yaw-self.oyaw)
        yaw_step = 2.0*math.pi/self._yaw_bins
        yaw_bin = int(round(yaw_rel/yaw_step)) % self._yaw_bins
        fraction_x_bin = min(self._fraction_bins-1,
                             int(fx*self._fraction_bins))
        fraction_y_bin = min(self._fraction_bins-1,
                             int(fy*self._fraction_bins))
        key = (yaw_bin, fraction_x_bin, fraction_y_bin,
               half_length, half_width, margin)
        cached = self._stencil_cache.get(key)
        if cached is None:
            yaw_q = yaw_bin*yaw_step
            fx_q = (fraction_x_bin+0.5)/self._fraction_bins
            fy_q = (fraction_y_bin+0.5)/self._fraction_bins
            # Expand the footprint by the largest quantization error so the
            # cached stencil stays conservative for the actual pose.
            fraction_error = (math.sqrt(2.0)*self.res /
                              (2.0*self._fraction_bins))
            yaw_error = math.hypot(half_length, half_width)*yaw_step*0.5
            pad = margin+0.71*self.res+fraction_error+yaw_error
            reach = math.hypot(half_length+pad, half_width+pad)+self.res
            count = int(math.ceil(reach/self.res))
            cy, sy = math.cos(yaw_q), math.sin(yaw_q)
            found = []
            for oy in range(-count, count+1):
                for ox in range(-count, count+1):
                    cell_x = (ox+0.5-fx_q)*self.res
                    cell_y = (oy+0.5-fy_q)*self.res
                    lx, ly = cy*cell_x+sy*cell_y, -sy*cell_x+cy*cell_y
                    if (abs(lx) <= half_length+pad and
                            abs(ly) <= half_width+pad):
                        found.append((ox, oy))
            offsets = tuple(found)
            cached = (count, offsets)
            self._stencil_cache[key] = cached
            if len(self._stencil_cache) > self._stencil_cache_limit:
                self._stencil_cache.popitem(last=False)
        else:
            self._stencil_cache.move_to_end(key)
        count, offsets = cached

        # Preserve conservative boundary behavior with one bounding-box check
        # instead of checking every cell in the box.
        if (ix-count < 0 or iy-count < 0 or
                ix+count >= self.w or iy+count >= self.h):
            return False
        for ox, oy in offsets:
            if int(self.data[(iy+oy)*self.w+(ix+ox)]) != 0:
                return False
        return True


class ObstacleIndex:
    """Small uniform spatial index for fast dynamic obstacle checks."""
    def __init__(self, points, cell_size):
        self.cell_size = max(0.10, float(cell_size))
        self.bins = {}
        for x, y in points:
            key = (math.floor(x/self.cell_size), math.floor(y/self.cell_size))
            self.bins.setdefault(key, []).append((x, y))

    def nearby(self, x, y, radius):
        cx, cy = math.floor(x/self.cell_size), math.floor(y/self.cell_size)
        reach = int(math.ceil(radius/self.cell_size))
        for iy in range(cy-reach, cy+reach+1):
            for ix in range(cx-reach, cx+reach+1):
                yield from self.bins.get((ix, iy), ())


class FrenetLatticePlanner(Node):
    def __init__(self):
        super().__init__('frenet_lattice_planner')
        defaults = [
            ('robot_length', 0.322), ('robot_width', 0.220),
            ('safety_margin', 0.01), ('obstacle_padding', 0.04),
            ('max_curvature', 2.5), ('path_spacing', 0.04),
            ('normal_horizon', 2.5), ('max_horizon', 8.0),
            ('max_lateral_offset', 0.65), ('lateral_step', 0.10),
            ('trigger_lateral', 0.50), ('obstacle_clearance_s', 0.48),
            ('replan_rate', 5.0), ('stale_timeout', 0.6),
        ]
        for name, value in defaults:
            self.declare_parameter(name, value)
        self.length = float(self.get_parameter('robot_length').value)
        self.width = float(self.get_parameter('robot_width').value)
        self.hl, self.hw = self.length/2.0, self.width/2.0
        self.margin = float(self.get_parameter('safety_margin').value)
        self.obs_pad = float(self.get_parameter('obstacle_padding').value)
        self.max_k = float(self.get_parameter('max_curvature').value)
        self.ds = max(0.02, float(self.get_parameter('path_spacing').value))
        self.normal_horizon = float(self.get_parameter('normal_horizon').value)
        self.max_horizon = float(self.get_parameter('max_horizon').value)
        self.max_offset = float(self.get_parameter('max_lateral_offset').value)
        self.d_step = float(self.get_parameter('lateral_step').value)
        self.clearance_s = float(self.get_parameter('obstacle_clearance_s').value)
        self.stale = float(self.get_parameter('stale_timeout').value)

        self.path_msg = self.scan_msg = self.map_msg = None
        self.grid = None
        self.ref = None
        self.ref_signature = None
        self.pose_times = {}
        self.s_hint = None
        self.last_offset = 0.0
        self.previous_avoidance = None
        self.last_log = 0.0
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)

        map_qos = QoSProfile(depth=1,
                             reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Path, '/global_path', self.path_cb, 10)
        self.recent_scans = deque(maxlen=8)
        self.create_subscription(LaserScan, '/scan', self.scan_cb, 10)
        self.create_subscription(OccupancyGrid, '/map', self.map_cb, map_qos)
        self.pub = self.create_publisher(Path, '/nature/local_path', 10)
        rate = max(2.0, float(self.get_parameter('replan_rate').value))
        self.create_timer(1.0/rate, self.plan)
        self.get_logger().info(
            'Frenet lattice planner started; stop nature_local_planner_node first')

    def path_cb(self, msg):
        self.path_msg = msg
        self.pose_times['path'] = time.monotonic()
        coords = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]
        signature = (len(coords), coords[0] if coords else None,
                     coords[-1] if coords else None)
        if signature != self.ref_signature:
            try:
                if msg.header.frame_id != 'map':
                    raise ValueError('global path frame must be map')
                self.ref = ClosedReference(coords)
                self.ref_signature = signature
                self.s_hint = None
            except Exception as exc:
                self.ref = None
                self.get_logger().error(f'Invalid global path: {exc}')

    def scan_cb(self, msg):
        self.recent_scans.append((time.monotonic(), msg))
        self.scan_msg = msg
        self.pose_times['scan'] = time.monotonic()

    def map_cb(self, msg):
        changed = self.grid is None
        if not changed and self.map_msg is not None:
            old = self.map_msg
            changed = (msg.info.width != old.info.width or
                       msg.info.height != old.info.height or
                       msg.info.resolution != old.info.resolution or
                       msg.info.origin.position.x != old.info.origin.position.x or
                       msg.info.origin.position.y != old.info.origin.position.y or
                       msg.info.origin.orientation != old.info.origin.orientation or
                       msg.data != old.data)
        if changed:
            self.grid = Grid(msg)
        self.map_msg = msg
        self.pose_times['map'] = time.monotonic()

    def robot_pose(self):
        try:
            t = self.tf.lookup_transform('map', 'base_link', rclpy.time.Time())
            p, q = t.transform.translation, t.transform.rotation
            return p.x, p.y, yaw_from_quaternion(q)
        except Exception:
            return None

    def scan_with_transform(self):
        now = time.monotonic()
        for received, scan in reversed(self.recent_scans):
            if now - received > 0.35:
                break
            try:
                stamp = rclpy.time.Time.from_msg(scan.header.stamp)
                transform = self.tf.lookup_transform(
                    'map', scan.header.frame_id or 'laser_link', stamp
                )
            except Exception:
                continue
            return scan, transform
        return None, None

    def scan_points(self, grid):
        scan, t = self.scan_with_transform()
        if scan is None or not scan.ranges:
            return None
        p, q = t.transform.translation, t.transform.rotation
        yaw = yaw_from_quaternion(q)
        co, si = math.cos(yaw), math.sin(yaw)
        points = []
        seen_cells = set()
        # Keep a bounded obstacle set for planning latency.
        stride = max(1, len(scan.ranges)//360)
        for i in range(0, len(scan.ranges), stride):
            r = float(scan.ranges[i])
            if (not math.isfinite(r) or r < max(0.05, scan.range_min)
                    or r >= min(scan.range_max-0.03, 8.0)):
                continue
            a = scan.angle_min+i*scan.angle_increment
            x = p.x+co*r*math.cos(a)-si*r*math.sin(a)
            y = p.y+si*r*math.cos(a)+co*r*math.sin(a)
            cell = grid.cell(x, y)
            if cell is None or cell[2] != 0:
                continue
            cell_key=(cell[0],cell[1])
            if cell_key in seen_cells:
                continue
            seen_cells.add(cell_key)
            # A hit close to a mapped wall is already represented by the map.
            static_hit = False
            tol = max(1, int(math.ceil(0.075/grid.res)))
            for gy in range(max(0,cell[1]-tol), min(grid.h,cell[1]+tol+1)):
                for gx in range(max(0,cell[0]-tol), min(grid.w,cell[0]+tol+1)):
                    if ((gx-cell[0])**2+(gy-cell[1])**2 <= tol*tol and
                            int(grid.data[gy*grid.w+gx]) >= 65):
                        static_hit = True
                        break
                if static_hit:
                    break
            if not static_hit:
                points.append((x, y))
        return points

    def obstacle_station(self, ref, s0, obstacles, grid):
        """Return the first obstacle along the reference footprint corridor."""
        step = min(0.04, self.ds)
        count = max(1, math.ceil(self.max_horizon / step))
        radius = math.hypot(self.hl + self.obs_pad, self.hw + self.obs_pad)
        scan_stations = {}
        first_map = None
        for j in range(count + 1):
            ahead = self.max_horizon * j / count
            x, y, yaw, _ = ref.sample(s0 + ahead)
            for ox, oy in obstacles.nearby(x, y, radius):
                if self.point_clears_rect(ox, oy, x, y, yaw, self.obs_pad):
                    continue
                distance_sq = (ox - x)**2 + (oy - y)**2
                point = (ox, oy)
                previous = scan_stations.get(point)
                if previous is None or distance_sq < previous[0]:
                    # Use the obstacle's station rather than the leading bumper's
                    # first contact. make_candidate applies its own clearance.
                    scan_stations[point] = (distance_sq, ahead)
            if first_map is None and ahead >= 0.20 and not grid.footprint_clear(
                    x, y, yaw, self.hl, self.hw, self.margin):
                first_map = ahead

        first_scan = min((station for _, station in scan_stations.values()), default=None)
        return min((s for s in (first_scan, first_map) if s is not None), default=None)

    def make_candidate(self, ref, s0, d0, d_slope, event_s, d_target, return_len, grid, obstacles, shift_scale=1.0, extra_hold=0.0, exit_offset=None, entry_override=None):
        self.tested_candidates += 1

        def reject(reason):
            self.reject_counts[reason] = self.reject_counts.get(reason, 0) + 1
            return None

        if event_s is None:
            end = self.normal_horizon
            s_out, s_hold, s_return = end, end, end
            d_target = 0.0
        else:
            # 횡방향 이동 후 장애물까지 clearance_s만큼의 여유를 확보한다.
            s_out = max(0.4, shift_scale * (event_s - self.clearance_s))
            if entry_override is not None:
                s_out = entry_override
            s_hold = event_s + self.clearance_s + extra_hold
            s_return = s_hold
            end = s_return + return_len

            # 설정한 여유 거리를 확보할 수 없는 후보는 거부한다.
            already_shifted_toward_candidate = (
                d0 * d_target > 0.0 and
                abs(d0) + max(self.ds, 0.05) >= abs(d_target)
            )

            if (entry_override is None and not already_shifted_toward_candidate and
                    s_out + self.clearance_s > event_s + 1e-6):
                return reject('SHIFT_TOO_LATE')
            if end > self.max_horizon:
                return reject('END_BEYOND_HORIZON')

        exit_offset = d_target if exit_offset is None else exit_offset
        entry = solve_quintic(d0, d_slope, 0.0, d_target, s_out)
        crossing = None
        if exit_offset != d_target and s_return > s_out:
            crossing = solve_quintic(d_target, 0.0, 0.0, exit_offset, s_return - s_out)
        recovery = None
        if end > s_return:
            recovery = solve_quintic(exit_offset, 0.0, 0.0, 0.0, end - s_return)

        n = max(3, int(math.ceil(end / self.ds)))
        points = []
        lateral_values = []

        for i in range(n + 1):
            ss = end * i / n
            if ss <= s_out:
                d = eval_poly(entry, ss / s_out)
            elif ss <= s_return:
                d = d_target if crossing is None else eval_poly(
                    crossing, (ss - s_out) / (s_return - s_out)
                )
            else:
                d = eval_poly(recovery, (ss - s_return) / (end - s_return))
            rx, ry, ryaw, rk = ref.sample(s0 + ss)
            x = rx - math.sin(ryaw) * d
            y = ry + math.cos(ryaw) * d
            points.append((x, y))
            lateral_values.append(d)

        max_k, reason = self.check_geometry(points, grid, obstacles, offset=d_target)
        if reason is not None:
            return reject(reason)

        # 횡방향 편차, 급격한 변화, 불필요한 경로 길이에 비용을 부여한다.
        integral = sum(abs(d) for d in lateral_values) / len(lateral_values)
        jerk = 0.0

        for i in range(1, len(lateral_values) - 1):
            dd = lateral_values[i + 1] - 2 * lateral_values[i] + lateral_values[i - 1]
            jerk += dd * dd

        side_change = abs(d_target - self.last_offset)
        cost = (
            0.45 * integral
            + 0.80 * abs(lateral_values[-1])
            + 0.10 * end
            + 0.08 * jerk
            + 0.20 * max_k
            + 0.15 * side_change
        )

        return points, cost, d_target
    def passing_candidates(self, ref, s0, d0, slope, event_s, grid, obstacles):
        """Maintain clearance when the robot is already alongside an obstacle."""
        if (event_s is None or event_s > 1.2 or abs(d0) < 0.45
                or d0 * self.last_offset <= 0.0):
            return []
        side = math.copysign(1.0, d0)
        results = []
        for magnitude in (0.70, 0.65):
            if not 0.0 <= magnitude - abs(d0) <= 0.16:
                continue
            for entry_length in (0.50, 0.65):
                result = self.make_candidate(
                    ref, s0, d0, slope, event_s, side * magnitude,
                    1.8, grid, obstacles, extra_hold=0.70,
                    entry_override=entry_length
                )
                if result:
                    results.append(result)
            if results:
                break
        return results

    def wider_candidates(self, ref, s0, d0, d_slope, event_s, grid, obstacles):
        """Try a wider pass when all nominal candidates have failed."""
        if event_s is None or not self.reject_counts.get('DYNAMIC_SCAN'):
            return []
        results = []
        side = -1.0 if self.last_offset < 0.0 else 1.0
        for magnitude in (0.70, 0.80):
            if magnitude <= self.max_offset:
                continue
            for sign in (side, -side):
                for scale in (1.0, 0.80):
                    result = self.make_candidate(
                        ref, s0, d0, d_slope, event_s, sign * magnitude,
                        1.8, grid, obstacles, shift_scale=scale
                    )
                    if result:
                        results.append(result)
        return results

    def check_geometry(self, points, grid, obstacles, start_yaw=None, offset=None):
        max_k = 0.0
        body_radius = math.hypot(self.hl, self.hw) + self.obs_pad + 0.10
        body_radius_sq = body_radius * body_radius

        along = 0.0
        for i, (x, y) in enumerate(points):
            if i:
                along += math.dist(points[i - 1], points[i])
            if i == 0:
                a, b = points[0], points[1]
            elif i == len(points) - 1:
                a, b = points[-2], points[-1]
            else:
                a, b = points[i - 1], points[i + 1]

            yaw = math.atan2(b[1] - a[1], b[0] - a[0])
            if i == 0 and start_yaw is not None:
                yaw = start_yaw

            for ox, oy in obstacles.nearby(x, y, body_radius):
                dx, dy = ox - x, oy - y

                if (dx * dx + dy * dy <= body_radius_sq and
                        not self.point_clears_rect(
                            ox, oy, x, y, yaw, self.obs_pad
                        )):
                    if self.first_scan_hit is None or along < self.first_scan_hit[0]:
                        self.first_scan_hit = (along, x, y, ox, oy, offset)
                    return None, 'DYNAMIC_SCAN'

            if not grid.footprint_clear(
                    x, y, yaw, self.hl, self.hw, self.margin):
                return None, 'MAP_FOOTPRINT'

            if 0 < i < len(points) - 1:
                p0, p1, p2 = points[i - 1], points[i], points[i + 1]
                ab = math.dist(p0, p1)
                bc = math.dist(p1, p2)
                ac = math.dist(p0, p2)
                area2 = abs(
                    (p1[0] - p0[0]) * (p2[1] - p0[1]) -
                    (p1[1] - p0[1]) * (p2[0] - p0[0])
                )
                curvature = 2.0 * area2 / max(1e-8, ab * bc * ac)
                max_k = max(max_k, curvature)

                if curvature > self.max_k:
                    return None, 'CURVATURE'

        return max_k, None

    def continue_avoidance(self, pose, grid, obstacles):
        if self.previous_avoidance is None:
            return None, 'NO_PREVIOUS_PATH'
        reference, points, offset = self.previous_avoidance
        if reference is not self.ref:
            return None, 'REFERENCE_CHANGED'

        x, y, yaw = pose
        origin = (x, y)
        best = None
        for i, (a, b) in enumerate(zip(points, points[1:])):
            dx, dy = b[0] - a[0], b[1] - a[1]
            length_sq = dx * dx + dy * dy
            if length_sq <= 1e-10:
                continue
            if abs(wrap_angle(math.atan2(dy, dx) - yaw)) > 0.20:
                continue
            t = max(0.0, min(1.0, ((x-a[0])*dx + (y-a[1])*dy) / length_sq))
            projected = (a[0]+t*dx, a[1]+t*dy)
            distance = math.dist(origin, projected)
            if best is None or distance < best[0]:
                best = distance, i

        if best is None or best[0] > min(0.04, self.ds):
            return None, 'OFF_PREVIOUS_PATH'

        _, i = best
        forward = (math.cos(yaw), math.sin(yaw))
        reasons = {}
        for join in range(i + 1, len(points) - 1):
            target = points[join]
            dx, dy = target[0] - x, target[1] - y
            distance = math.hypot(dx, dy)
            angle = wrap_angle(math.atan2(dy, dx) - yaw)
            if not 0.12 <= distance <= 0.60 or abs(angle) >= math.pi / 3:
                continue

            tx = points[join + 1][0] - target[0]
            ty = points[join + 1][1] - target[1]
            length = math.hypot(tx, ty)
            if length <= 1e-8:
                continue
            tangent = (tx / length, ty / length)
            handle = distance / 3.0
            c1 = (x + handle * forward[0], y + handle * forward[1])
            c2 = (target[0] - handle * tangent[0], target[1] - handle * tangent[1])
            controls = (origin, c1, c2, target)
            # Require the connector to keep advancing in the robot frame.
            if any((b[0]-a[0])*forward[0] + (b[1]-a[1])*forward[1] <= 0.0
                   for a, b in zip(controls, controls[1:])):
                continue
            longest = max(math.dist(a, b) for a, b in zip(controls, controls[1:]))
            samples = max(4, math.ceil(3.0 * longest / self.ds))
            remaining = []
            for j in range(samples):
                t = j / samples
                u = 1.0 - t
                remaining.append(tuple(
                    u**3 * origin[k] + 3*u*u*t*c1[k] +
                    3*u*t*t*c2[k] + t**3 * target[k]
                    for k in range(2)
                ))
            remaining.extend(points[join:])
            if sum(math.dist(a, b) for a, b in zip(remaining, remaining[1:])) < 0.45:
                continue
            _, reason = self.check_geometry(remaining, grid, obstacles, start_yaw=yaw, offset=offset)
            if reason is None:
                self.previous_avoidance = (reference, remaining, offset)
                return remaining, None
            reasons[reason] = reasons.get(reason, 0) + 1

        if reasons:
            return None, 'JOIN_' + ','.join(f'{key}={value}' for key, value in reasons.items())
        target = points[i + 1]
        dx, dy = target[0] - x, target[1] - y
        angle_deg = math.degrees(wrap_angle(math.atan2(dy, dx) - yaw))
        return None, f'JOIN_NO_TARGET next_distance={math.hypot(dx, dy):.3f} next_angle_deg={angle_deg:.1f}'

    def point_clears_rect(self,px,py,x,y,yaw,padding):
        dx,dy=px-x,py-y
        cy,sy=math.cos(yaw),math.sin(yaw)
        lx,ly=cy*dx+sy*dy,-sy*dx+cy*dy
        return not (abs(lx)<=self.hl+padding and
                    abs(ly)<=self.hw+padding)

    def create_path_msg(self, points):
        out=Path()
        out.header.frame_id='map'
        out.header.stamp=self.get_clock().now().to_msg()
        poses=[]
        for i,(x,y) in enumerate(points):
            if i+1 < len(points):
                nx,ny=points[i+1]
            elif i > 0:
                nx,ny=points[i]
                x0,y0=points[i-1]
                yaw=math.atan2(y-y0,x-x0)
                nx,ny=x+math.cos(yaw),y+math.sin(yaw)
            else:
                nx,ny=x+1.0,y
            yaw=math.atan2(ny-y,nx-x)
            pose=PoseStamped()
            pose.header=out.header
            pose.pose.position.x=x
            pose.pose.position.y=y
            pose.pose.orientation.z=math.sin(yaw/2.0)
            pose.pose.orientation.w=math.cos(yaw/2.0)
            poses.append(pose)
        out.poses=poses
        return out

    def plan(self):
        now=time.monotonic()
        if (self.ref is None or self.map_msg is None or self.scan_msg is None or
                now-self.pose_times.get('path',0)>self.stale or
                now-self.pose_times.get('scan',0)>self.stale):
            return
        pose=self.robot_pose()
        if pose is None:
            return
        try:
            grid=self.grid
            if grid is None:
                return
            proj=self.ref.project(pose[0],pose[1],pose[2],self.s_hint)
            if proj is None:
                return
            s0,d0,ref_yaw,_=proj
            self.s_hint=s0
            d_slope=max(-1.0,min(1.0,math.tan(wrap_angle(pose[2]-ref_yaw))))
            obstacles=self.scan_points(grid)
            if obstacles is None:
                self.pub.publish(self.create_path_msg([(pose[0], pose[1])]))
                return
            obstacle_index=ObstacleIndex(
                obstacles, math.hypot(self.hl,self.hw)+self.obs_pad+0.10)
            event_s = self.obstacle_station(self.ref, s0, obstacle_index, grid)
            self.reject_counts = {}
            self.tested_candidates = 0
            self.first_scan_hit = None
            adaptive = False
            two_stage = False
            candidates=[]
            rejoin_pending = abs(d0) > self.hw and self.previous_avoidance is not None
            if event_s is None and rejoin_pending:
                remaining, _ = self.continue_avoidance(pose, grid, obstacle_index)
                if remaining is not None:
                    self.pub.publish(self.create_path_msg(remaining))
                    if now - self.last_log > 1.0:
                        self.last_log = now
                        self.get_logger().info(
                            f'FRENET REJOIN_CONTINUE d0={d0:.2f} points={len(remaining)}')
                    return
            if event_s is None:
                result=self.make_candidate(self.ref,s0,d0,d_slope,None,0.0,
                                           self.normal_horizon,grid,obstacle_index)
                if result:
                    candidates.append(result)
            else:
                values=[]
                v=self.d_step
                while v <= self.max_offset+1e-6:
                    values.extend((-v,v))
                    v+=self.d_step
                # Try progressively longer return transitions after passing.
                for offset in values:
                    for return_len in (0.9,1.3,1.8,2.4):
                        result=self.make_candidate(self.ref,s0,d0,d_slope,
                                                   event_s,offset,return_len,
                                                   grid,obstacle_index)
                        if result:
                            candidates.append(result)
            if not candidates and event_s is not None and self.reject_counts.get('DYNAMIC_SCAN'):
                # Limit fallback work per cycle. Try the previous side and larger offsets first.
                preferred = sorted(values, key=lambda d: (
                    d * self.last_offset < 0, abs(d - self.last_offset), -abs(d)
                ))
                for shift_scale, extra_hold in ((0.75, 0.0), (1.0, 0.45), (0.75, 0.45)):
                    for offset in preferred:
                        result = self.make_candidate(
                            self.ref, s0, d0, d_slope, event_s, offset, 1.8,
                            grid, obstacle_index, shift_scale=shift_scale,
                            extra_hold=extra_hold
                        )
                        if result:
                            candidates.append(result)
                    if candidates:
                        adaptive = True
                        break
            if not candidates and event_s is not None and (
                    self.reject_counts.get('DYNAMIC_SCAN') or
                    self.reject_counts.get('MAP_FOOTPRINT')):
                # Explore changing clearances along the obstacle, with bounded extra work.
                ordered = sorted(values, key=lambda d: abs(d - self.last_offset))
                for offset in ordered[:6]:
                    side = math.copysign(1.0, offset)
                    for adjustment in (-self.d_step, self.d_step):
                        exit_offset = offset + side * adjustment
                        if exit_offset * offset <= 0 or abs(exit_offset) > self.max_offset + 1e-6:
                            continue
                        result = self.make_candidate(
                            self.ref, s0, d0, d_slope, event_s, offset, 1.8,
                            grid, obstacle_index, extra_hold=0.45,
                            exit_offset=exit_offset
                        )
                        if result:
                            candidates.append(result)
                two_stage = bool(candidates)
            wide_recovery = False
            if not candidates:
                candidates = self.wider_candidates(
                    self.ref, s0, d0, d_slope, event_s, grid, obstacle_index
                )
                wide_recovery = bool(candidates)
            if candidates:
                best=min(candidates,key=lambda c:c[1])
                points,cost,offset=best
                if offset != 0.0:
                    self.last_offset = offset
                    self.previous_avoidance = (self.ref, points, offset)
                elif not rejoin_pending:
                    self.last_offset = 0.0
                    self.previous_avoidance = None
                self.pub.publish(self.create_path_msg(points))
                if now-self.last_log>2.0:
                    self.last_log=now
                    self.get_logger().info(
                        f'FRENET OK event={event_s} offset={offset:.2f} '
                        f'points={len(points)} candidates={len(candidates)} cost={cost:.3f} adaptive={adaptive} two_stage={two_stage} wide_recovery={wide_recovery}')
            else:
                remaining, continuation_reason = self.continue_avoidance(
                    pose, grid, obstacle_index
                )
                if remaining is not None:
                    self.pub.publish(self.create_path_msg(remaining))
                    if now - self.last_log > 1.0:
                        self.last_log = now
                        self.get_logger().info(
                            f'FRENET CONTINUE event={event_s} points={len(remaining)}')
                    return
                passing = self.passing_candidates(
                    self.ref, s0, d0, d_slope, event_s, grid, obstacle_index
                )
                if passing:
                    points, _, offset = min(passing, key=lambda candidate: candidate[1])
                    self.last_offset = offset
                    self.previous_avoidance = (self.ref, points, offset)
                    self.pub.publish(self.create_path_msg(points))
                    if now - self.last_log > 1.0:
                        self.last_log = now
                        self.get_logger().info(
                            f'FRENET PASS_FALLBACK event={event_s} d0={d0:.2f} '
                            f'offset={offset:.2f} points={len(points)}')
                    return
                self.pub.publish(self.create_path_msg([(pose[0], pose[1])]))
                if now - self.last_log > 1.0:
                    self.last_log = now
                    reject_summary = ', '.join(
                        f'{name}={count}'
                        for name, count in sorted(self.reject_counts.items())
                    ) or 'unknown'
                    hit_detail = ''
                    if self.first_scan_hit is not None:
                        along, x, y, ox, oy, hit_offset = self.first_scan_hit
                        hit_detail = (
                            f'; first_scan_hit path_m={along:.2f} '
                            f'path_xy=({x:.2f},{y:.2f}) scan_xy=({ox:.2f},{oy:.2f}) '
                            f'offset={hit_offset}'
                        )
                    self.get_logger().warn(
                        f'FRENET BLOCKED event={event_s}; d0={d0:.2f}; '
                        f'd_slope={d_slope:.2f}; last_offset={self.last_offset:.2f}; '
                        f'tested={self.tested_candidates} '
                        f'rejects=[{reject_summary}]; continuation={continuation_reason}{hit_detail}'
                    )
        except Exception as exc:
            if now-self.last_log>1.0:
                self.last_log=now
                self.get_logger().error(f'FRENET planning error: {exc}')


def main(args=None):
    rclpy.init(args=args)
    node=FrenetLatticePlanner()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__=='__main__':
    main()
