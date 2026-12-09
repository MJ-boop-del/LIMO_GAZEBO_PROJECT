#!/usr/bin/env python3
"""Publish a generated map-frame closed-loop CSV, anchored to AMCL's robot start pose.

Run ONLY AFTER generating CSV from the current saved map and starting AMCL.
Do not simultaneously run the old global_path_publisher.py.
"""
import csv
import json
import math
from pathlib import Path
import hashlib

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from nav_msgs.msg import Path as RosPath
from geometry_msgs.msg import PoseStamped
from tf2_ros import Buffer, TransformListener


def normalize(a):
    return math.atan2(math.sin(a),math.cos(a))


def get_map_image(map_yaml):
    import yaml
    with open(map_yaml,encoding='utf-8') as f:
        cfg=yaml.safe_load(f)
    image=Path(cfg['image'])
    return image if image.is_absolute() else Path(map_yaml).parent/image


class GeneratedPathPublisher(Node):
    def __init__(self):
        super().__init__('generated_global_path_publisher')
        self.declare_parameter('csv_path','/root/maps/global_path_generated.csv')
        self.declare_parameter('map_yaml','/root/maps/limo_map.yaml')
        self.declare_parameter('max_start_distance',1.0)
        self.declare_parameter('publish_hz',2.0)
        self.declare_parameter('require_metadata',True)
        self.csv_path=Path(self.get_parameter('csv_path').value)
        self.map_yaml=Path(self.get_parameter('map_yaml').value)
        self.max_dist=float(self.get_parameter('max_start_distance').value)
        hz=float(self.get_parameter('publish_hz').value)
        if hz<=0 or self.max_dist<=0:
            raise ValueError('publish_hz and max_start_distance must be positive')
        self._validate_input()
        self.points=self._read_csv()
        if len(self.points)<20:
            raise ValueError('Path CSV too short')
        qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE)
        self.pub=self.create_publisher(RosPath,'/global_path',qos)
        self.tf_buffer=Buffer()
        self.tf_listener=TransformListener(self.tf_buffer,self)
        self.path=None
        self.count=0
        self.timer=self.create_timer(1.0/hz,self.tick)
        self.get_logger().info('Loaded %d points. Waiting for TF map -> base_link (AMCL initial pose).'%len(self.points))

    def _validate_input(self):
        if not self.csv_path.exists():
            raise FileNotFoundError('Run generate_global_path_from_map.py first: '+str(self.csv_path))
        meta_path=Path(str(self.csv_path)+'.meta.json')
        require=bool(self.get_parameter('require_metadata').value)
        if not meta_path.exists():
            if require:
                raise RuntimeError('Missing CSV metadata. Regenerate path from current map.')
            self.get_logger().warn('CSV metadata missing; map freshness NOT checked.')
            return
        meta=json.loads(meta_path.read_text(encoding='utf-8'))
        cur_img=get_map_image(self.map_yaml)
        sha=hashlib.sha256(cur_img.read_bytes()).hexdigest()
        if meta.get('map_sha256')!=sha or meta.get('yaml_sha256')!=hashlib.sha256(self.map_yaml.read_bytes()).hexdigest():
            raise RuntimeError('Map image or map YAML changed after CSV generation. Re-run generator before driving.')
        if meta.get('path_sha256')!=hashlib.sha256(self.csv_path.read_bytes()).hexdigest():
            raise RuntimeError('CSV changed after validation. Re-run generator before driving.')
        self.get_logger().info('CSV integrity and current map image SHA256 verified.')

    def _read_csv(self):
        out=[]
        with self.csv_path.open(newline='',encoding='utf-8') as f:
            reader=csv.DictReader(f,delimiter=';')
            for row in reader:
                x,y=float(row['x_m']),float(row['y_m'])
                if not (math.isfinite(x) and math.isfinite(y)):
                    raise ValueError('Non-finite CSV path coordinate')
                out.append((x,y))
        return out

    def initialize_from_tf(self):
        try:
            trans=self.tf_buffer.lookup_transform('map','base_link',Time())
        except Exception:
            self.count+=1
            if self.count%10==1:
                self.get_logger().info('Waiting for map -> base_link TF. Run AMCL and set_pose.sh first.')
            return
        rx=trans.transform.translation.x; ry=trans.transform.translation.y
        q=trans.transform.rotation
        yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
        pts=self.points
        i=min(range(len(pts)),key=lambda k:(pts[k][0]-rx)**2+(pts[k][1]-ry)**2)
        d=math.hypot(pts[i][0]-rx,pts[i][1]-ry)
        if d>self.max_dist:
            self.count+=1
            if self.count%10==1:
                self.get_logger().error('Start too far from generated path: %.2fm > %.2fm. No publication.'%(d,self.max_dist))
            return
        n=len(pts)
        a=pts[(i+1)%n]; b=pts[(i-1)%n]
        forward_yaw=math.atan2(a[1]-b[1],a[0]-b[0])
        forward=math.cos(normalize(yaw-forward_yaw)) >= 0
        if forward:
            ordered=[pts[(i+k)%n] for k in range(n)]
        else:
            ordered=[pts[(i-k)%n] for k in range(n)]
        path=RosPath()
        path.header.frame_id='map'
        for k,(x,y) in enumerate(ordered):
            prev=ordered[(k-1)%n]; nxt=ordered[(k+1)%n]
            theta=math.atan2(nxt[1]-prev[1],nxt[0]-prev[0])
            pose=PoseStamped()
            pose.header.frame_id='map'
            pose.pose.position.x=x; pose.pose.position.y=y
            pose.pose.orientation.z=math.sin(theta/2)
            pose.pose.orientation.w=math.cos(theta/2)
            path.poses.append(pose)

        # 마지막 경로점에서 시작점으로 이어지는 선분을 명시적으로 추가
        path.poses.append(path.poses[0])

        self.path = path
        self.get_logger().info('READY: %d poses, start=(%.2f,%.2f), nearest=%.2fm, direction=%s. '
                               'Check RViz geometry BEFORE enabling Mode Manager.'%
                               (n,ordered[0][0],ordered[0][1],d,'forward' if forward else 'reverse'))

    def tick(self):
        if self.path is None:
            self.initialize_from_tf()
            if self.path is None:
                return
        stamp=self.get_clock().now().to_msg()
        self.path.header.stamp=stamp
        for p in self.path.poses:
            p.header.stamp=stamp
        self.pub.publish(self.path)


def main():
    rclpy.init()
    node=None
    try:
        node=GeneratedPathPublisher()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except Exception as exc:
        print('ERROR:',exc)
        raise
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()

if __name__=='__main__':
    main()
