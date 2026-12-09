#!/usr/bin/env python3
"""Global -> Nature local -> global mode selector for LiDAR-only LIMO.
Only this node must publish /cmd_vel. Fails closed on stale data / unknown map.
"""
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
            ('max_speed', 1.0), ('local_max_speed', 0.20),
            ('acceleration', 0.6), ('deceleration', 1.2),
            ('brake_reaction_sec', 0.35), ('one_lap', True),
            ('lap_finish_tolerance', 0.45), ('robot_width', 0.22), ('safety_margin', 0.01),
            ('lookahead_distance', 2.5), ('local_check_distance', 1.3),
            ('rejoin_distance', 0.25), ('clear_cycles', 12),
            ('min_local_seconds', 1.5), ('max_yaw_rate', 0.6),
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
        self.clear_cycles = int(self.get_parameter('clear_cycles').value)
        self.min_local_sec = float(self.get_parameter('min_local_seconds').value)
        self.max_yaw = float(self.get_parameter('max_yaw_rate').value)
        self.max_change = float(self.get_parameter('max_yaw_change_per_sec').value)
        self.emergency = float(self.get_parameter('emergency_distance').value)
        self.mode = 'STOP'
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
        self.create_subscription(LaserScan, '/scan', lambda m:self.update('scan',m),10)
        map_qos=QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, '/map', lambda m:self.update('grid',m),map_qos)
        self.cmd_pub=self.create_publisher(Twist, '/cmd_vel',10)
        self.create_timer(0.05,self.tick)
        self.get_logger().info('LIMO global/local manager ready (fail-closed)')

    def update(self,key,val):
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

    def dynamic_obstacles(self):
        if self.scan is None or self.grid is None:return None
        try:
            tf=self.tf.lookup_transform('map',self.scan.header.frame_id or 'laser_link',rclpy.time.Time())
        except Exception:
            return None
        tx,ty=tf.transform.translation.x,tf.transform.translation.y
        yaw=yaw_of(tf.transform.rotation)
        points=[]
        res=self.grid.info.resolution
        for i,r in enumerate(self.scan.ranges):
            if not math.isfinite(r) or r<self.scan.range_min or r>=self.scan.range_max-0.03:continue
            a=yaw+self.scan.angle_min+i*self.scan.angle_increment
            x,y=tx+r*math.cos(a),ty+r*math.sin(a)
            if self.value(x,y)!=0:continue
            # Exclude existing static walls; tolerate scan/map registration noise.
            if any(self.value(x+dx*res,y+dy*res)>=65 for dx,dy in
                   [(0,0),(1,0),(-1,0),(0,1),(0,-1)]):continue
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
        if now-self.last_log>2:
            self.get_logger().warn('STOP / '+reason);self.last_log=now
        self.switch('STOP')
        self.last_yaw=0.0
        self.last_speed=0.0
        self.cmd_pub.publish(Twist())

    def tick(self):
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
            self.stop(f'FRONT_EMERGENCY distance={min(front):.2f} required={dynamic_emergency:.2f}');return
        globalsegs=self.ahead(gp,pose,self.lookahead,closed=True)
        blocked=self.blocked(globalsegs,obstacles)
        localfresh=now-self.times.get('local_path',0)<0.6
        localcmdfresh=now-self.times.get('local_cmd',0)<0.6
        globalfresh=now-self.times.get('global_cmd',0)<0.6
        localsegs=self.ahead(lp,pose,self.local_horizon) if localfresh else []
        if not localfresh:
            self.local_reject=f'LOCAL_PATH_STALE age={now-self.times.get("local_path",0):.2f}s'
            localok=False
        elif not localcmdfresh:
            self.local_reject=f'LOCAL_CMD_STALE age={now-self.times.get("local_cmd",0):.2f}s'
            localok=False
        elif len(lp)<3:
            self.local_reject=f'LOCAL_PATH_TOO_SHORT points={len(lp)}'
            localok=False
        else:
            localok=self.safe_local(localsegs,obstacles,pose)
        if blocked:
            self.clear_count=0
        else:
            self.clear_count=min(self.clear_count+1,self.clear_cycles+1)
        if self.mode=='LOCAL':
            if localok:
                dist=min(math.hypot(pose[0]-x,pose[1]-y) for x,y in gp)
                if (globalfresh and not blocked and self.clear_count>=self.clear_cycles
                        and now-self.entered>=self.min_local_sec and dist<self.rejoin):
                    self.switch('GLOBAL');self.issue(self.global_cmd)
                else:self.issue(self.local_cmd)
            else:self.stop('LOCAL_UNSAFE_OR_STALE / '+self.local_reject)
            return
        if blocked:
            if localok:
                self.switch('LOCAL');self.issue(self.local_cmd)
            else:self.stop('BLOCKED_NO_SAFE_LOCAL / '+self.local_reject+f' / obstacle_points={len(obstacles)}')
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
