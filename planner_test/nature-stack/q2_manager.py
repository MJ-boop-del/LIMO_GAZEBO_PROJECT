#!/usr/bin/env python3
"""Global -> Nature local -> global mode selector for LiDAR-only LIMO.
Only this node must publish /cmd_vel. Fails closed on stale data / unknown map.
"""
from collections import deque
import math
import time
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Path, OccupancyGrid
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy


def yaw_of(q):
    return math.atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2 * (q.y*q.y + q.z*q.z))


def segment_distance(px, py, ax, ay, bx, by):
    dx, dy = bx-ax, by-ay
    t = max(0.0, min(1.0, ((px-ax)*dx+(py-ay)*dy)/(dx*dx+dy*dy))) if dx*dx+dy*dy > 1e-9 else 0.0
    return math.hypot(px-(ax+t*dx),py-(ay+t*dy))


class PathModeManager(Node):
    def __init__(self):
        super().__init__('path_mode_manager')
        for name, default in [
            ('max_speed', 1.0), ('local_max_speed', 0.25),
            ('acceleration', 0.6), ('deceleration', 1.2),
            ('brake_reaction_sec', 0.35), ('one_lap', True),
            ('lap_finish_tolerance', 0.45), ('robot_width', 0.22), ('safety_margin', 0.01),
            ('lookahead_distance', 3.0), ('local_check_distance', 1.3),
            ('rejoin_distance', 0.25), ('clear_cycles', 12),
            ('obstacle_pass_margin', 0.40), ('rejoin_check_distance', 1.0),
            ('min_local_seconds', 1.5), ('local_hold_seconds', 0.7), ('max_yaw_rate', 0.6),
            ('max_yaw_change_per_sec', 1.5), ('emergency_distance', 0.24)]:
            self.declare_parameter(name, default)
        self.speed = float(self.get_parameter('max_speed').value)
        self.local_speed = float(self.get_parameter('local_max_speed').value)
        self.accel = max(0.05, float(self.get_parameter('acceleration').value))
        self.decel = max(0.1, float(self.get_parameter('deceleration').value))
        self.brake_reaction = max(0.2, float(self.get_parameter('brake_reaction_sec').value))
        self.one_lap = bool(self.get_parameter('one_lap').value)
        self.finish_tol = float(self.get_parameter('lap_finish_tolerance').value)
        self.last_speed = 0.0
        self.lap_s = None
        self.lap_start_s = None
        self.lap_unwrapped = 0.0
        self.lap_start_xy = None
        self.finished = False
        self.prev_lap_log = 0.0
        self.radius = (float(self.get_parameter('robot_width').value) / 2.0
                       + float(self.get_parameter('safety_margin').value))
        self.lookahead = float(self.get_parameter('lookahead_distance').value)
        self.local_horizon = float(self.get_parameter('local_check_distance').value)
        self.rejoin = float(self.get_parameter('rejoin_distance').value)
        self.pass_margin = max(0.25, float(self.get_parameter('obstacle_pass_margin').value))
        self.rejoin_check = max(0.5, float(self.get_parameter('rejoin_check_distance').value))
        self.avoid_target = None
        self.avoid_required = None
        self.avoid_start_progress = None
        self.clear_cycles = int(self.get_parameter('clear_cycles').value)
        self.min_local_sec = float(self.get_parameter('min_local_seconds').value)
        self.max_yaw = float(self.get_parameter('max_yaw_rate').value)
        self.max_change = float(self.get_parameter('max_yaw_change_per_sec').value)
        self.emergency = float(self.get_parameter('emergency_distance').value)
        self.hold_sec = max(0.0, min(2.5, float(self.get_parameter('local_hold_seconds').value)))  # CHECKED_HOLD_V1
        self.mode = 'STOP'
        self.safety_latched = False
        self.waiting_for_local = False
        self.validated_path = None
        self.validated_at = 0.0
        self.entered = time.monotonic()
        self.clear_count = 0
        self.global_cmd = self.local_cmd = None
        self.global_path = self.local_path = None
        self.grid = self.scan = None
        self.times = {}
        self.last_log = 0.0
        self.local_reject = 'NOT_CHECKED'
        self.last_yaw = 0.0
        self.last_tick = time.monotonic()
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.create_subscription(Twist, '/global_cmd_vel', lambda m:self.update('global_cmd',m),10)
        self.create_subscription(Twist, '/local_cmd_vel', lambda m:self.update('local_cmd',m),10)
        self.create_subscription(Path, '/global_path', lambda m:self.update('global_path',m),10)
        self.create_subscription(Path, '/nature/local_path', lambda m:self.update('local_path',m),10)
        self.recent_scans = deque(maxlen=8)
        self.create_subscription(LaserScan, '/scan', lambda m:self.update('scan',m),10)
        map_qos=QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, '/map', lambda m:self.update('grid',m),map_qos)
        self.cmd_pub=self.create_publisher(Twist, '/cmd_vel',10)
        self.validated_pub=self.create_publisher(Path, '/limo/validated_local_path',10)
        self.create_timer(0.05,self.tick)
        self.get_logger().info('LIMO global/local manager ready (fail-closed)')

    def update(self,key,val):
        if key == 'scan':
            self.recent_scans.append((time.monotonic(), val))
        setattr(self,key,val)
        self.times[key]=time.monotonic()

    def pose(self):
        try:
            t=self.tf.lookup_transform('map','base_link',rclpy.time.Time())
            return (t.transform.translation.x,t.transform.translation.y,yaw_of(t.transform.rotation))
        except Exception:
            return None

    def value(self,x,y):
        if self.grid is None or self.grid.info.resolution<=0: return -1
        info=self.grid.info
        a=yaw_of(info.origin.orientation)
        c,s=math.cos(a),math.sin(a)
        dx,dy=x-info.origin.position.x,y-info.origin.position.y
        ix=math.floor((c*dx+s*dy)/info.resolution)
        iy=math.floor((-s*dx+c*dy)/info.resolution)
        if not(0<=ix<info.width and 0<=iy<info.height):return -1
        return self.grid.data[iy*info.width+ix]

    def static_clear(self,x,y):
        # Match Nature's 0.12m center-to-cell-center criterion; unknown is occupied.
        res=self.grid.info.resolution
        n=math.ceil((self.radius+res)/res)
        if self.value(x,y)!=0: return False
        a=yaw_of(self.grid.info.origin.orientation)
        c,s=math.cos(a),math.sin(a)
        ox,oy=self.grid.info.origin.position.x,self.grid.info.origin.position.y
        dx,dy=x-ox,y-oy
        ix=math.floor((c*dx+s*dy)/res);iy=math.floor((-s*dx+c*dy)/res)
        for u in range(ix-n,ix+n+1):
            for v in range(iy-n,iy+n+1):
                xx=ox+c*(u+0.5)*res-s*(v+0.5)*res
                yy=oy+s*(u+0.5)*res+c*(v+0.5)*res
                if math.hypot(xx-x,yy-y)<=self.radius and self.value(xx,yy)!=0:
                    return False
        return True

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

    def dynamic_obstacles(self):
        if self.scan is None or self.grid is None:return None
        scan, tf = self.scan_with_transform()
        if scan is None:
            return None
        tx,ty=tf.transform.translation.x,tf.transform.translation.y
        yaw=yaw_of(tf.transform.rotation)
        points=[]
        res=self.grid.info.resolution
        for i,r in enumerate(scan.ranges):
            if not math.isfinite(r) or r<scan.range_min or r>=scan.range_max-0.03:continue
            a=yaw+scan.angle_min+i*scan.angle_increment
            x,y=tx+r*math.cos(a),ty+r*math.sin(a)
            if self.value(x,y)!=0:continue
            # Use the SAME static-wall exclusion as limo_nature_bridge.py.
            # Both nodes must see the same newly detected obstacles; otherwise
            # a Nature-valid route can be rejected due to a false dynamic hit.
            info = self.grid.info
            origin_yaw = yaw_of(info.origin.orientation)
            co, si = math.cos(origin_yaw), math.sin(origin_yaw)
            delta_x = x - info.origin.position.x
            delta_y = y - info.origin.position.y
            ix = math.floor((co*delta_x + si*delta_y)/res)
            iy = math.floor((-si*delta_x + co*delta_y)/res)
            if not (0 <= ix < info.width and 0 <= iy < info.height):
                continue
            # Bridge uses ceil(0.075/res) cells in a circular stencil.
            tol = max(1, math.ceil(0.075/res))
            is_static = False
            for wx in range(-tol, tol+1):
                for wy in range(-tol, tol+1):
                    if wx*wx + wy*wy > tol*tol:
                        continue
                    sx, sy = ix+wx, iy+wy
                    if (0 <= sx < info.width and 0 <= sy < info.height and
                            self.grid.data[sy*info.width+sx] >= 65):
                        is_static = True
                        break
                if is_static:
                    break
            if is_static:
                continue
            points.append((x,y))
        return points

    @staticmethod
    def pts(path):
        if path is None or path.header.frame_id!='map':return []
        return [(p.pose.position.x,p.pose.position.y) for p in path.poses]

    @staticmethod
    def closest(points,x,y):
        return min(range(len(points)),key=lambda i:(points[i][0]-x)**2+(points[i][1]-y)**2) if points else None

    def ahead(self,points,pose,horizon,closed=False):
        if len(points)<2:return []
        rx,ry,_=pose
        nearest=self.closest(points,rx,ry)
        result=[]; travelled=0.0
        previous=(rx,ry)
        count=min(len(points),int(math.ceil(horizon/0.04))+5) if closed else len(points)-nearest
        for k in range(count):
            i=(nearest+k)%len(points) if closed else nearest+k
            p=points[i]
            d=math.dist(previous,p)
            if d>0.8 and k==0:
                # Avoid treating distant global point as immediate reachable segment.
                previous=p
                continue
            if travelled+d>horizon:
                frac=(horizon-travelled)/d if d>0 else 0
                end=(previous[0]+frac*(p[0]-previous[0]),previous[1]+frac*(p[1]-previous[1]))
                result.append((previous,end));break
            result.append((previous,p));travelled+=d;previous=p
            if travelled>=horizon:break
        return result

    def blocked(self,segments,obstacles):
        for ax_b,bx_b in segments:
            ax,ay=ax_b;bx,by=bx_b
            for ox,oy in obstacles:
                if segment_distance(ox,oy,ax,ay,bx,by)<self.radius:
                    return True
        return False

    def projected_s(self, points, x, y):
        """Nearest arclength projection onto the closed global reference."""
        if len(points) < 3 or self.lap_s is None or len(self.lap_s) != len(points)+1:
            return None
        best_d2 = float('inf')
        best_s = None
        for i in range(len(points)):
            ax, ay = points[i]
            bx, by = points[(i+1) % len(points)]
            dx, dy = bx-ax, by-ay
            den = dx*dx+dy*dy
            t = max(0.0, min(1.0, ((x-ax)*dx+(y-ay)*dy)/den)) if den > 1e-9 else 0.0
            px, py = ax+t*dx, ay+t*dy
            d2 = (x-px)**2+(y-py)**2
            if d2 < best_d2:
                best_d2 = d2
                best_s = self.lap_s[i] + t*math.sqrt(den)
        return best_s

    def mark_avoid_target(self, gp, pose, obstacles):
        """Latch the obstacle that caused LOCAL, until the robot actually passes it."""
        here = self.projected_s(gp, pose[0], pose[1])
        if here is None:
            return False
        perimeter = self.lap_s[-1]
        candidates = []
        # Require proximity to upcoming reference path AND positive forward progress.
        # Prefer the first obstacle along the route rather than all scan returns.
        for ox, oy in obstacles:
            target_s = self.projected_s(gp, ox, oy)
            if target_s is None:
                continue
            forward = (target_s - here) % perimeter
            if not (0.05 <= forward <= self.lookahead + 0.50):
                continue
            segs = self.ahead(gp, pose, min(self.lookahead, forward+0.25), closed=True)
            if not any(segment_distance(ox,oy,*a,*b) <= self.radius for a,b in segs):
                continue
            candidates.append((forward, ox, oy))
        if not candidates:
            return False
        forward, ox, oy = min(candidates)
        self.avoid_target = (ox,oy)
        self.avoid_required = forward + self.pass_margin
        self.avoid_start_progress = self.lap_unwrapped
        self.get_logger().info(
            f'AVOID TARGET x={ox:.3f} y={oy:.3f} '
            f'progress_to_pass={self.avoid_required:.2f}m')
        return True

    def target_passed(self):
        if self.avoid_start_progress is None or self.avoid_required is None:
            return False
        return (self.lap_unwrapped - self.avoid_start_progress) >= self.avoid_required

    def global_rejoin_safe(self, gp, pose, obstacles):
        """Check the actual connection and immediate upcoming reference, not only nearness."""
        rx, ry, _ = pose
        i = self.closest(gp, rx, ry)
        if i is None:
            return False
        gx,gy = gp[i]
        connector = [((rx,ry),(gx,gy))]
        # Ensure return point, connection and near-future route are collision free.
        segs = connector + self.ahead(gp, (gx,gy,pose[2]), self.rejoin_check, closed=True)
        for a,b in segs:
            n=max(1, int(math.ceil(math.dist(a,b)/0.035)))
            for j in range(n+1):
                t=j/n
                x=a[0]+t*(b[0]-a[0])
                y=a[1]+t*(b[1]-a[1])
                if not self.static_clear(x,y):
                    return False
                if any(math.hypot(x-ox,y-oy)<self.radius for ox,oy in obstacles):
                    return False
        return True

    def safe_local(self,segments,obstacles,pose):
        if not segments:
            self.local_reject = 'NO_LOCAL_SEGMENTS'
            return False
        rx,ry,_=pose
        first=segments[0][0]
        if math.hypot(rx-first[0],ry-first[1])>0.8:
            self.local_reject = f'LOCAL_START_FAR distance={math.hypot(rx-first[0],ry-first[1]):.3f}'
            return False
        for a,b in segments:
            length=math.dist(a,b)
            n=max(1,math.ceil(length/0.035))
            for j in range(n+1):
                t=j/n
                x=a[0]+t*(b[0]-a[0]);y=a[1]+t*(b[1]-a[1])
                if not self.static_clear(x,y):
                    self.local_reject = f'STATIC_CLEAR_FAIL x={x:.3f} y={y:.3f} map={self.value(x,y)}'
                    return False
                for ox,oy in obstacles:
                    d=math.hypot(x-ox,y-oy)
                    if d<self.radius:
                        self.local_reject = f'DYNAMIC_CLOSE x={x:.3f} y={y:.3f} obstacle_x={ox:.3f} obstacle_y={oy:.3f} d={d:.3f}'
                        return False
        self.local_reject = 'OK'
        return True

    def lap_progress(self, points, pose):
        """Track arclength around a closed global loop with forward wraparound."""
        if len(points) < 4 or not self.one_lap or self.finished:
            return
        if self.lap_s is None or len(self.lap_s) != len(points)+1:
            d=[0.0]
            for i in range(len(points)):
                d.append(d[-1] + math.dist(points[i],points[(i+1)%len(points)]))
            if d[-1] < 3.0:
                return
            self.lap_s=d
        perimeter=self.lap_s[-1]
        # Project onto each segment, rather than relying on discrete path index.
        x,y=pose[0],pose[1]
        best=(float('inf'),0.0)
        for i in range(len(points)):
            ax,ay=points[i]; bx,by=points[(i+1)%len(points)]
            dx,dy=bx-ax,by-ay; den=dx*dx+dy*dy
            t=max(0.0,min(1.0,((x-ax)*dx+(y-ay)*dy)/den)) if den>1e-9 else 0.0
            ex=x-ax-t*dx;ey=y-ay-t*dy
            dist2=ex*ex+ey*ey
            if dist2<best[0]:
                best=(dist2,self.lap_s[i]+t*math.sqrt(den))
        if best[0]>0.7**2:
            return # Ignore an unrelated map pose or off-course localization.
        current=best[1]
        if self.lap_start_s is None:
            self.lap_start_s=current
            self.lap_prev_s=current
            self.lap_start_xy=(x,y)
            self.get_logger().info(f'Lap tracking started; length={perimeter:.2f}m')
            return
        delta=(current-self.lap_prev_s+perimeter/2)%perimeter-perimeter/2
        self.lap_prev_s=current
        # Reject localization discontinuities, rather than counting them as distance.
        if delta > 0 and delta < 0.4:
            self.lap_unwrapped += delta
        if time.monotonic()-self.prev_lap_log>5.0:
            self.prev_lap_log=time.monotonic()
            self.get_logger().info(f'LAP {min(100.,100*self.lap_unwrapped/perimeter):.1f}% / {self.lap_unwrapped:.1f}m')
        if (self.lap_unwrapped >= perimeter-self.finish_tol and
                math.hypot(x-self.lap_start_xy[0],y-self.lap_start_xy[1]) < self.finish_tol):
            self.finished=True
            self.get_logger().info(f'ONE LAP COMPLETE: {self.lap_unwrapped:.2f}m, STOP')
            self.stop('ONE_LAP_COMPLETE')

    def switch(self,new):
        if new!=self.mode:
            self.get_logger().info('Mode changed: '+new)
            self.mode=new;self.entered=time.monotonic()
            self.clear_count=0

    def issue(self,cmd):
        now=time.monotonic()
        dt=max(0.01,min(0.2,now-self.last_tick))
        self.last_tick=now
        cap=min(self.speed,self.local_speed) if self.mode=='LOCAL' else self.speed
        target=max(0.0,min(cap,float(cmd.linear.x)))
        # The adapter converts Twist yaw rate to an Ackermann steering angle.
        yaw=float(cmd.angular.z)
        # Limit speed when curvature would exceed the configured yaw-rate bound.
        if target > 0.01 and abs(yaw)>self.max_yaw:
            target=min(target, self.max_yaw*target/abs(yaw))
        rate=self.accel if target>=self.last_speed else self.decel
        actual=max(self.last_speed-rate*dt,min(self.last_speed+rate*dt,target))
        self.last_speed=max(0.0,actual)
        yaw=max(-self.max_yaw,min(self.max_yaw,yaw))
        # IMPORTANT: when reducing speed, scale yaw so steering curvature
        # stays similar. Otherwise the Ackermann adapter amplifies steering.
        if target > 0.01 and self.last_speed < target:
            yaw *= self.last_speed/target
        if self.last_speed<0.01:
            yaw=0.0
        lim=self.max_change*dt
        yaw=max(self.last_yaw-lim,min(self.last_yaw+lim,yaw))
        self.last_yaw=yaw
        out=Twist()
        out.linear.x=self.last_speed
        out.angular.z=yaw
        self.cmd_pub.publish(out)

    def stop(self,reason):
        now=time.monotonic()
        if self.mode != 'STOP' or now-self.last_log>2:
            self.get_logger().warn('STOP / '+reason)
            self.last_log=now
        self.switch('STOP')
        self.last_yaw=0.0
        self.last_speed=0.0
        self.cmd_pub.publish(Twist())

    def tick(self):
        if self.safety_latched:
            self.cmd_pub.publish(Twist())
            return
        if self.finished:
            self.cmd_pub.publish(Twist())
            return
        now=time.monotonic()
        for name in ('scan','grid','global_path'):
            if getattr(self,name) is None:
                self.stop(name.upper()+'_MISSING');return
        if now-self.times.get('scan',0)>0.6:
            self.stop('STALE_SENSOR_OR_MAP');return
        pose=self.pose()
        if pose is None:self.stop('MAP_TF_MISSING');return
        obstacles=self.dynamic_obstacles()
        if obstacles is None:self.stop('SCAN_TF_MISSING');return
        gp=self.pts(self.global_path);lp=self.pts(self.local_path)
        if len(gp)<4:self.stop('GLOBAL_PATH_INVALID');return
        self.lap_progress(gp,pose)
        if self.finished:return
        # Emergency frontal braking still active independent of planner choice.
        front=[r for i,r in enumerate(self.scan.ranges)
               if abs(self.scan.angle_min+i*self.scan.angle_increment)<math.radians(12)
               and math.isfinite(r) and self.scan.range_min<=r<self.scan.range_max]
        # Dynamic emergency radius includes reaction and physical stopping distance.
        # This is still a simplification; validate actual Gazebo deceleration.
        dynamic_emergency=max(self.emergency,
            self.last_speed*self.brake_reaction +
            self.last_speed*self.last_speed/(2*self.decel) + 0.18)
        if front and min(front)<dynamic_emergency:
            self.safety_latched = True
            self.stop(f'FRONT_EMERGENCY distance={min(front):.2f} required={dynamic_emergency:.2f}');return
        globalsegs=self.ahead(gp,pose,self.lookahead,closed=True)
        blocked=self.blocked(globalsegs,obstacles)
        localfresh=now-self.times.get('local_path',0)<0.6
        localcmdfresh=now-self.times.get('local_cmd',0)<0.6
        globalfresh=now-self.times.get('global_cmd',0)<0.6
        localsegs=self.ahead(lp,pose,self.local_horizon) if localfresh else []
        # Retain a recently verified Nature trajectory across brief one-point
        # planner dropouts. Each cycle the retained path is fully re-checked.
        # The follower subscribes ONLY to /limo/validated_local_path.
        candidate_ok = localfresh and len(lp) >= 3 and self.safe_local(localsegs, obstacles, pose)
        selected = None
        using_hold = False
        if candidate_ok:
            selected = self.local_path
            self.validated_path = self.local_path
            self.validated_at = now
        elif (self.mode == 'LOCAL' and self.validated_path is not None and
              now - self.validated_at <= self.hold_sec):
            held_pts = self.pts(self.validated_path)
            held_segs = self.ahead(held_pts, pose, self.local_horizon)
            # Keep using the old path only if at least 0.45m of geometrically
            # checked route remains ahead of the robot. At 0.08m/s this
            # retains braking/replanning space, not permission to drive blind.
            remaining = sum(math.dist(a,b) for a,b in held_segs)
            if remaining >= 0.45 and self.safe_local(held_segs, obstacles, pose):
                selected = self.validated_path
                using_hold = True
        if selected is not None:
            # Republish a path that has JUST passed static and dynamic checks.
            # Do not rewrite the underlying geometry or disguise failed paths.
            checked = Path()
            checked.header = selected.header
            checked.header.stamp = self.get_clock().now().to_msg()
            checked.poses = selected.poses
            self.validated_pub.publish(checked)
        localok = (selected is not None and localcmdfresh)
        if not localok:
            if selected is not None:
                self.local_reject = f'LOCAL_CMD_STALE age={now-self.times.get("local_cmd",0):.2f}s'
            elif not localfresh:
                self.local_reject = f'LOCAL_PATH_STALE age={now-self.times.get("local_path",0):.2f}s'
            elif len(lp)<3:
                self.local_reject = f'LOCAL_PATH_TOO_SHORT points={len(lp)} / no_safe_hold'
            # Otherwise, safe_local already set the rejection explanation.
        elif using_hold and now-self.last_log>2.0:
            self.last_log=now
            self.get_logger().warn(f'LOCAL HOLD {now-self.validated_at:.2f}s (rechecked live)')
        if blocked:
            self.clear_count=0
        else:
            self.clear_count=min(self.clear_count+1,self.clear_cycles+1)
        if self.waiting_for_local:
            if not localok:
                self.stop('WAITING_FOR_SAFE_LOCAL / ' + self.local_reject)
                return
            self.waiting_for_local = False
            self.switch('LOCAL')
            self.cmd_pub.publish(Twist())
            return
        if self.mode=='LOCAL':
            if localok:
                dist=min(math.hypot(pose[0]-x,pose[1]-y) for x,y in gp)
                can_rejoin = (globalfresh and not blocked and self.target_passed()
                    and self.clear_count >= self.clear_cycles
                    and now-self.entered >= self.min_local_sec and dist < self.rejoin
                    and self.global_rejoin_safe(gp, pose, obstacles))
                if can_rejoin:
                    self.get_logger().info('REJOIN: target passed and connector clear')
                    self.avoid_target = None
                    self.avoid_required = None
                    self.avoid_start_progress = None
                    self.switch('GLOBAL')
                    self.issue(self.global_cmd)
                else:
                    self.issue(self.local_cmd)
            else:
                self.waiting_for_local = True
                self.stop('LOCAL_UNSAFE_OR_STALE / '+self.local_reject)
            return
        if blocked:
            if localok:
                # Do not enter LOCAL unless an identifiable obstacle is latched.
                if self.avoid_target is None and not self.mark_avoid_target(gp, pose, obstacles):
                    self.safety_latched = True
                    self.stop('BLOCKED_TARGET_UNRESOLVED')
                    return
                self.switch('LOCAL')
                self.issue(self.local_cmd)
            else:
                self.stop('BLOCKED_NO_SAFE_LOCAL / '+self.local_reject+f' / obstacle_points={len(obstacles)}')
        elif globalfresh:
            self.switch('GLOBAL');self.issue(self.global_cmd)
        else:self.stop('GLOBAL_CMD_STALE')


def main():
    rclpy.init();node=PathModeManager()
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:
        node.cmd_pub.publish(Twist());node.destroy_node();rclpy.shutdown()

if __name__=='__main__':main()
