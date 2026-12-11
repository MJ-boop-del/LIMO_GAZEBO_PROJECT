#!/usr/bin/env python3
"""Onboard ROS 2 Humble AMCL pose picker. No motion commands, no network services.
Requires python3-tk and python3-numpy. Run with --self-test for offline math tests.
"""
import math
import sys
import time
import numpy as np


def yaw(q):
    return math.atan2(2*(q.w*q.z + q.x*q.y), 1-2*(q.y*q.y + q.z*q.z))


class View:
    def __init__(self, cells, resolution, origin, screen):
        self.cells = cells
        self.h, self.w = cells.shape
        self.res = resolution
        self.ox, self.oy, self.angle = origin
        if resolution <= 0 or min(self.h, self.w) <= 0:
            raise ValueError("Invalid /map geometry")
        self.c, self.s = math.cos(self.angle), math.sin(self.angle)
        self.scale = min(screen[0]/self.w, screen[1]/self.h)
        self.dw, self.dh = max(1, round(self.w*self.scale)), max(1, round(self.h*self.scale))
        self.sx, self.sy = self.dw/self.w, self.dh/self.h
        self.left = (screen[0]-self.dw)//2
        self.top = (screen[1]-self.dh)//2

    def world(self, px, py):
        a = (px-self.left)/self.sx*self.res
        b = (self.h-(py-self.top)/self.sy)*self.res
        return self.ox+self.c*a-self.s*b, self.oy+self.s*a+self.c*b

    def pixel(self, x, y):
        a, b = x-self.ox, y-self.oy
        kx, ky = self.sx/self.res, self.sy/self.res
        return (self.left+kx*(self.c*a+self.s*b),
                self.top+self.dh-ky*(-self.s*a+self.c*b))

    def free(self, px, py):
        i = math.floor((px-self.left)/self.sx)
        j = self.h-1-math.floor((py-self.top)/self.sy)
        return 0 <= i < self.w and 0 <= j < self.h and self.cells[j, i] == 0

    def select(self, start, end):
        if not self.free(*start) or math.dist(start, end) < 15:
            return None
        x, y = self.world(*start)
        xx, yy = self.world(*end)
        return x, y, math.atan2(yy-y, xx-x)

    def ppm(self):
        # Map data starts at bottom left, display at top left.
        w, h = self.dw, self.dh
        rows = np.minimum(self.h-1, ((np.arange(h)+.5)/self.sy).astype(int))
        cols = np.minimum(self.w-1, ((np.arange(w)+.5)/self.sx).astype(int))
        a = self.cells[::-1][np.ix_(rows, cols)]
        rgb = np.full((h, w, 3), (100, 116, 134), dtype=np.uint8)
        rgb[a == 0] = (244, 247, 250)
        rgb[a > 0] = (15, 23, 42)
        return f'P6\n{w} {h}\n255\n'.encode() + rgb.tobytes()


def self_test():
    cells = np.zeros((159, 441), dtype=int)
    cells[0, 0], cells[-1, -1] = -1, 100
    for angle in (0, .73, -1.57):
        for size in ((800, 480), (640, 300), (320, 220)):
            v = View(cells, .05, (-11.8, -1.44, angle), size)
            assert np.allclose(v.world(v.left, v.top+v.dh), (-11.8, -1.44))
            for p in ((0, 0), (1, 2), (-8.3, 1.1)):
                assert np.allclose(v.world(*v.pixel(*p)), p)
            assert not v.free(v.left+.5*v.scale, v.top+158.5*v.sy)
            assert not v.free(v.left+440.5*v.sx, v.top+.5*v.scale)
            assert not v.free(v.left-1, v.top)
            x, y = size[0]/2, size[1]/2
            assert v.select((x, y), (x+1, y)) is None
            for dx, dy in ((30, 0), (-30, 0), (0, -30), (0, 30)):
                a = v.select((x, y), (x+dx, y+dy))[2]
                assert math.cos(a-angle-math.atan2(-dy, dx)) > .999999
            assert v.ppm().startswith(b'P6')
    print('PASS: map transforms, occupancy, drag heading, raster')


def main():
    import tkinter as tk
    import rclpy
    from rclpy.time import Time
    from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
    from nav_msgs.msg import OccupancyGrid
    from geometry_msgs.msg import PoseWithCovarianceStamped as Pose
    from sensor_msgs.msg import LaserScan
    from lifecycle_msgs.srv import GetState
    from tf2_ros import Buffer, TransformListener, TransformException

    try:
        root = tk.Tk()
    except tk.TclError as exc:
        sys.exit(f'Cannot open onboard display: {exc}. Check DISPLAY and X11 access.')
    rclpy.init()
    node = rclpy.create_node('limo_initial_pose_picker')
    pub = node.create_publisher(Pose, '/initialpose', 1)
    state = node.create_client(GetState, '/amcl/get_state')
    tf = Buffer()
    listener = TransformListener(tf, node)
    root.title('LIMO | AMCL')
    root.attributes('-fullscreen', True)
    width, height = root.winfo_screenwidth(), root.winfo_screenheight()
    font = ('DejaVu Sans', -max(11, min(18, width//47)))
    canvas = tk.Canvas(root, bg='#182536', highlightthickness=0)
    canvas.pack(fill='both', expand=True)

    class Picker:
        view = start = chosen = scan = estimate = pending = None
        sent = active_at = scan_at = last_check = -100.
        hint = 'Waiting for /map'
        frame = ''
        image = None

        def map_cb(self, m):
            g = m.info
            o = g.origin
            cells = np.asarray(m.data, dtype=np.int8).reshape(g.height, g.width)
            origin = (o.position.x, o.position.y, yaw(o.orientation))
            key = (m.header.frame_id, origin, g.resolution, cells.shape)
            if key == getattr(self, 'key', None) and np.array_equal(cells, self.view.cells):
                return
            self.key, self.frame = key, m.header.frame_id
            self.view = View(cells.copy(), g.resolution, origin, (width, height-104))
            self.view.top += 42
            self.image = tk.PhotoImage(data=self.view.ppm(), format='PPM')
            canvas.delete('all')
            canvas.create_image(self.view.left, self.view.top, image=self.image, anchor='nw')
            self.reset()

        def reset(self, event=None):
            self.start = self.chosen = self.estimate = None
            self.sent = -100.
            self.hint = 'Drag from robot center toward front' if self.view else 'Waiting for /map'

        def down(self, e):
            if not self.view:
                return
            self.reset()
            if self.view.free(e.x, e.y):
                self.start = (e.x, e.y)
            else:
                self.hint = 'Select a white free cell'

        def drag(self, e):
            if self.start:
                self.chosen = self.view.select(self.start, (e.x, e.y))
                self.hint = 'Enter: send initial pose' if self.chosen else 'Drag at least 15 pixels'

        def up(self, e):
            self.drag(e)
            self.start = None

        def scan_cb(self, m):
            self.scan, self.scan_at = m, time.monotonic()

        def pose_cb(self, m):
            if self.sent > 0 and m.header.frame_id == self.frame:
                stamp = Time.from_msg(m.header.stamp).nanoseconds
                if stamp >= self.sent_ns:
                    self.estimate = m.pose.pose
                    self.hint = 'AMCL reply | Check heading and scan alignment'

        def issue(self):
            now = time.monotonic()
            if not self.view or self.frame != 'map':
                return 'Need /map in map frame'
            if now-self.active_at > 2 or pub.get_subscription_count() == 0:
                return 'Waiting for active /amcl and /initialpose subscriber'
            if not self.scan or now-self.scan_at > .7 or not self.scan.ranges:
                return 'Waiting for live /scan'
            age = (node.get_clock().now().nanoseconds-Time.from_msg(self.scan.header.stamp).nanoseconds)/1e9
            if not -.15 <= age <= .7:
                return 'Check scan timestamp and ROS clock'
            return ''

        def send(self, event):
            if self.start or not self.chosen or self.sent > 0 or self.issue():
                return
            x, y, a = self.chosen
            m = Pose()
            now = node.get_clock().now()
            m.header.frame_id, m.header.stamp = self.frame, now.to_msg()
            p = m.pose.pose
            p.position.x, p.position.y = x, y
            p.orientation.z, p.orientation.w = math.sin(a/2), math.cos(a/2)
            m.pose.covariance[0] = m.pose.covariance[7] = .20**2
            m.pose.covariance[35] = math.radians(15)**2
            self.sent_ns = now.nanoseconds
            self.sent = time.monotonic()
            pub.publish(m)
            self.hint = 'Sent once | Waiting for a new /amcl_pose'
            print(f'Initial pose sent: x={x:.3f} y={y:.3f} yaw={a:.4f}', flush=True)

        def arrow(self, x, y, a, color):
            u, v = self.view.pixel(x, y)
            a -= self.view.angle
            canvas.create_line(u, v, u+44*math.cos(a), v-44*math.sin(a),
                               arrow='last', width=4, fill=color, tags='live')
            canvas.create_oval(u-4, v-4, u+4, v+4, fill=color, tags='live')

        def scan_overlay(self):
            m = self.scan
            if self.estimate is None or not m or time.monotonic()-self.scan_at > .7:
                return False
            try:
                t = tf.lookup_transform(self.frame, m.header.frame_id,
                                        Time.from_msg(m.header.stamp)).transform
            except TransformException:
                return False
            # First two rows of the 3-D rotation also support upside-down lidars.
            q = t.rotation
            x, y, z, w = q.x, q.y, q.z, q.w
            count = 0
            for i in range(0, len(m.ranges), max(1, len(m.ranges)//360)):
                r = m.ranges[i]
                if not math.isfinite(r) or not m.range_min <= r <= m.range_max:
                    continue
                a = m.angle_min+i*m.angle_increment
                b, c = r*math.cos(a), r*math.sin(a)
                u, v = self.view.pixel(t.translation.x+(1-2*(y*y+z*z))*b+2*(x*y-w*z)*c,
                                       t.translation.y+2*(x*y+w*z)*b+(1-2*(x*x+z*z))*c)
                canvas.create_rectangle(u-1, v-1, u+1, v+1, fill='#ff375f', outline='', tags='live')
                count += 1
            return count > 0

        def tick(self):
            if not rclpy.ok():
                root.quit()
                return
            for _ in range(16):
                rclpy.spin_once(node, timeout_sec=0.)
            now = time.monotonic()
            if self.pending and self.pending.done():
                if not self.pending.exception() and self.pending.result().current_state.id == 3:
                    self.active_at = now
                else:
                    self.active_at = -100.
                self.pending = None
            if self.pending and now-self.last_check > 2:
                self.pending.cancel()
                self.pending = None
            if not self.pending and now-self.last_check > .5 and state.service_is_ready():
                self.pending = state.call_async(GetState.Request())
                self.last_check = now
            canvas.delete('live')
            overlay = self.scan_overlay()
            line = 'Blue: input    Green: AMCL    Red: scan'
            if self.chosen:
                self.arrow(*self.chosen, '#2367ff')
                x, y, a = self.chosen
                line = f'Input x={x:.2f} y={y:.2f} yaw={a:.2f} rad'
            if self.estimate:
                p = self.estimate
                self.arrow(p.position.x, p.position.y, yaw(p.orientation), '#00a86b')
                line = f'AMCL x={p.position.x:.2f} y={p.position.y:.2f} yaw={yaw(p.orientation):.2f}'
                line += ' | Red: scan' if overlay else ' | No scan TF/points'
            for y, label in [(20, 'LIMO   |   Drag: pose    Enter: send    R: reset    Esc: exit'),
                             (height-44, self.issue() or self.hint), (height-19, line)]:
                canvas.create_text(width/2, y, text=label, fill='white', font=font, tags='live')
            root.after(65, self.tick)

    app = Picker()
    node.create_subscription(OccupancyGrid, '/map', app.map_cb,
                             QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    node.create_subscription(LaserScan, '/scan', app.scan_cb, qos_profile_sensor_data)
    node.create_subscription(Pose, '/amcl_pose', app.pose_cb, 1)
    canvas.bind('<ButtonPress-1>', app.down)
    canvas.bind('<B1-Motion>', app.drag)
    canvas.bind('<ButtonRelease-1>', app.up)
    root.bind('<Return>', app.send)
    root.bind('<KP_Enter>', app.send)
    root.bind('<r>', app.reset)
    root.bind('<R>', app.reset)
    root.bind('<Escape>', lambda e: root.quit())
    root.protocol('WM_DELETE_WINDOW', root.quit)
    try:
        root.after(50, app.tick)
        root.mainloop()
    finally:
        root.destroy()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    self_test() if '--self-test' in sys.argv else main()
