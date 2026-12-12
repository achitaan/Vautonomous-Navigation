"""One ROS 2 node, one socket client, one paired stereo capture per simulation tick."""

from collections import Counter
import json
from math import atan2, cos, hypot, isfinite, sin, tan
from pathlib import Path
import socket
import struct
import time
import traceback

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, TransformStamped, Twist
from nav_msgs.msg import OccupancyGrid, Odometry, Path as Route
from ros_gz_interfaces.srv import ControlWorld, SetEntityPose
from sensor_msgs.msg import CameraInfo, Image, PointCloud2, PointField
from std_msgs.msg import Bool, Header, String
from tf2_msgs.msg import TFMessage
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

WORLD = '/world/cedar_valley'
SOCKET = Path('/ws/drive.sock')
LEFT, RIGHT = 'left', 'right'


def yaw_to_quat(q, yaw):
    q.z = sin(yaw/2)
    q.w = cos(yaw/2)


def xyz(p):
    if isinstance(p, dict):
        return float(p['x']), float(p['y']), float(p.get('z', 0))
    return float(p[0]), float(p[1]), float(p[2]) if len(p)>2 else 0.


def set_point(pos, p):
    pos.x, pos.y, pos.z = xyz(p)


def nanoseconds(stamp):
    return stamp.sec*1_000_000_000 + stamp.nanosec


class Outputs:
    """Publish only estimates from the autonomy process into the navigation graph."""

    def __init__(self, node, world):
        self.bounds = world.get("bounds",[-170,-160,170,160])
        self.odometry = node.create_publisher(Odometry, '/slam/odometry', 5)
        self.tracking = node.create_publisher(Bool, '/slam/tracking', 5)
        self.points = node.create_publisher(PointCloud2, '/slam/landmarks', 2)
        self.grid = node.create_publisher(OccupancyGrid, '/map', 2)
        self.paths = {name: node.create_publisher(Route, topic, 2)
                      for name,topic in [('path','/navigation/route'), ('plan','/navigation/plan')]}
        self.tf = TransformBroadcaster(node)
        self.fixed = StaticTransformBroadcaster(node)
        extrinsics = []
        for side, lateral in [(LEFT, .2), (RIGHT, -.2)]:
            t = TransformStamped()
            t.header.frame_id = 'base_link'
            t.child_frame_id = side+'_optical'
            set_point(t.transform.translation, [2.5,lateral,1.25])
            q = t.transform.rotation
            q.x, q.y, q.z, q.w = -.5, .5, -.5, .5
            extrinsics.append(t)
        self.fixed.sendTransform(extrinsics)

    def publish(self, state, stamp):
        if not state:
            return
        self.tracking.publish(Bool(data=bool(state.get('tracking', False))))
        header = Header(stamp=stamp, frame_id='map')
        est = state.get('estimate')
        if est:
            odom = Odometry(header=header, child_frame_id='base_link')
            set_point(odom.pose.pose.position, est)
            yaw_to_quat(odom.pose.pose.orientation, float(est['yaw']))
            odom.twist.twist.linear.x = float(est.get('speed',0))
            self.odometry.publish(odom)
            t = TransformStamped(header=header, child_frame_id='base_link')
            set_point(t.transform.translation, est)
            t.transform.rotation = odom.pose.pose.orientation
            self.tf.sendTransform(t)
        for key,topic in self.paths.items():
            route = Route(header=header)
            for p in state.get(key, []):
                pose = PoseStamped(header=header)
                set_point(pose.pose.position, p)
                pose.pose.orientation.w = 1.
                route.poses.append(pose)
            topic.publish(route)
        points = state.get('landmarks',[])
        cloud = PointCloud2(header=header, height=1, width=len(points), point_step=12,
                            row_step=len(points)*12, is_dense=False)
        cloud.fields = [PointField(name=axis, offset=i*4, datatype=PointField.FLOAT32, count=1)
                        for i,axis in enumerate('xyz')]
        cloud.data = b''.join(struct.pack('<fff',*xyz(p)) for p in points)
        self.points.publish(cloud)
        grid = OccupancyGrid(header=header)
        grid.info.resolution = .5
        grid.info.width, grid.info.height = 680, 640
        x0,y0,x1,y1 = self.bounds
        if est and x1-x0>340:
            x0 = max(x0,min(x1-340,round(est['x'])-170))
        if est and y1-y0>320:
            y0 = max(y0,min(y1-320,round(est['y'])-160))
        set_point(grid.info.origin.position, [x0,y0,0])
        grid.info.origin.orientation.w = 1.
        # Sparse endpoints do not prove free space. Preserve unknown elsewhere.
        grid.data = grid.data.__class__('b', [-1]) * (680*640)
        for p in state.get('occupied', []):
            x,y,_ = xyz(p)
            if x0 <= x < x0+340 and y0 <= y < y0+320:
                grid.data[int((y-y0)*2)*680 + int((x-x0)*2)] = 100
        self.grid.publish(grid)


class Drive(Node):
    def __init__(self):
        super().__init__('cedar_driver')
        self.control = self.create_client(ControlWorld, WORLD+'/control')
        self.move_entity = self.create_client(SetEntityPose, WORLD+'/set_pose')
        self.cmd = self.create_publisher(Twist, '/cmd_vel', 1)
        self.create_subscription(TFMessage,WORLD+'/dynamic_pose/info',self.ground_truth,5)
        self.frames = self.create_publisher(String,'/cedar/frame_state',2)
        self.images = {LEFT:{}, RIGHT:{}}
        self.calibration = {}
        self.cameras = {}
        for side in (LEFT, RIGHT):
            self.create_subscription(Image, '/gazebo/'+side+'/image_raw',
                                     lambda image,s=side:self.receive(s,image),3)
            self.create_subscription(CameraInfo, '/gazebo/'+side+'/camera_info',
                                     lambda info,s=side:self.calibrate(s,info),3)
            for suffix, cls in [('image_raw',Image), ('camera_info',CameraInfo)]:
                self.cameras[side,suffix] = self.create_publisher(cls,'/stereo/'+side+'/'+suffix,2)
        self.spawn = json.loads(Path('/ws/active-world.json').read_text()).get('spawn',[-100,-81.8,0,0])
        self.pose = None
        self.stamp = None
        self.lights = json.loads(Path('/ws/lights.json').read_text())
        self.active = {}
        self.last = None
        self.frame_ns = 0

    def receive(self, side, image):
        queue = self.images[side]
        queue[nanoseconds(image.header.stamp)] = image
        while len(queue) > 4:
            queue.pop(next(iter(queue)))

    def calibrate(self, side, info):
        self.calibration[side] = info

    def ground_truth(self, msg):
        # The world pose is only for the simulator display and evaluation socket.
        for t in msg.transforms:
            if t.child_frame_id == 'cedar':
                v, q = t.transform.translation, t.transform.rotation
                self.pose = (v.x,v.y,atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z)))
                break

    def wait(self, predicate, timeout, label):
        deadline = time.monotonic()+timeout
        while not predicate():
            if time.monotonic() > deadline:
                raise RuntimeError('timed out waiting for '+label)
            rclpy.spin_once(self, timeout_sec=.05)

    def step(self, steps=50):
        req = ControlWorld.Request()
        req.world_control.pause = True
        req.world_control.multi_step = steps
        pending = self.control.call_async(req)
        self.wait(pending.done, 8, 'Gazebo step service')
        if not pending.result().success:
            raise RuntimeError('Gazebo rejected physics step')

    def arrange(self, state):
        poses = {}
        counts = Counter()
        for a in state.get('actors',[]):
            kind = a['kind']
            if kind not in ('car','person'):
                continue
            i = counts[kind]
            counts[kind] += 1
            if i >= (12 if kind=='car' else 6):
                raise ValueError('too many '+kind+' actors for Gazebo pool')
            x,y,z = xyz(a)
            yaw = float(a['yaw'])
            shift = 1.28 if kind=='car' else 0
            poses[kind+str(i)] = (x-shift*cos(yaw),y-shift*sin(yaw),z,yaw)
        for i,(x,y,z,yaw) in enumerate(self.lights):
            t = (float(state.get('time',0))+(12 if abs(sin(yaw))>.7 else 0))%24
            key, dz = ('green',1.11) if t<10 else ('yellow',.69) if t<12 else ('red',.27)
            poses[key+str(i)] = (x-.13*cos(yaw),y-.13*sin(yaw),z-dz,yaw)
        changes = {k:v for k,v in poses.items() if self.active.get(k) != v}
        for missing in self.active.keys()-poses.keys():
            changes[missing] = (0,0,-80,0)
        # Humble services keep only ten requests by default. A first traffic
        # frame can place eleven actors plus six lamps. Drain a small batch
        # before enqueueing the next one so no queued request is overwritten.
        pending = {}
        deadline = time.monotonic()+15
        def drain():
            self.wait(lambda:all(f.done() for f in pending.values()),
                      deadline-time.monotonic(), 'actor placement')
            for name, future in pending.items():
                if not future.result().success:
                    raise RuntimeError('Gazebo rejected actor pose '+name)
            pending.clear()
        for name, pose in changes.items():
            req = SetEntityPose.Request()
            req.entity.name = name
            req.entity.type = req.entity.MODEL
            set_point(req.pose.position,pose)
            yaw_to_quat(req.pose.orientation,pose[3])
            pending[name] = self.move_entity.call_async(req)
            if len(pending) == 4:
                drain()
        drain()
        self.active = poses

    def reset(self):
        # Let the Ackermann limiter come to rest before repositioning. The
        # simulation clock remains monotonic across episodes for ROS clients.
        x,y,yaw,z = self.spawn
        if self.last and self.pose and hypot(self.pose[0]-x,self.pose[1]-y)>.01:
            self.cmd.publish(Twist())
            quiet_count = 0
            for _ in range(24):
                self.capture({'speed':0, 'steering':0})
                quiet_count = quiet_count + 1 if self.stationary else 0
                if quiet_count == 2:
                    break
        req = SetEntityPose.Request()
        req.entity.name = 'cedar'
        req.entity.type = req.entity.MODEL
        set_point(req.pose.position,[x,y,z+.012])
        yaw_to_quat(req.pose.orientation,yaw)
        pending = self.move_entity.call_async(req)
        self.wait(pending.done,5,'vehicle reset')
        if not pending.result().success:
            raise RuntimeError('Gazebo rejected vehicle reset')
        self.last = None
        self.stamp = None
        # Process the teleport before the next user command.
        self.capture({'speed':0,'steering':0})

    def capture(self, command):
        if command.get('reset'):
            self.reset()
        state = command.get('state') or {}
        if self.stamp and state:
            fallback = dict(sec=self.stamp.sec,nanosec=self.stamp.nanosec,state=state)
            self.frames.publish(String(data=json.dumps(fallback,separators=(',',':'))))
        self.arrange(state)
        v, angle = float(command['speed']),float(command['steering'])
        if not isfinite(v+angle):
            raise ValueError('invalid drive command')
        msg = Twist()
        msg.linear.x = min(max(v,-3.),10.)
        msg.angular.z = msg.linear.x * tan(min(max(angle,-.52),.52)) / 2.4
        self.cmd.publish(msg)
        self.step()
        # Fortress can emit a startup image at 2 ms as well as the 100 ms
        # exposure. Never consume the former as the result of a whole tick.
        self.frame_ns += 100_000_000
        ns = self.frame_ns
        self.wait(lambda:self.pose and len(self.calibration)==2 and
                  ns in self.images[LEFT] and ns in self.images[RIGHT],
                  30 if ns == 100_000_000 else 12,f'synchronized stereo at {ns}')
        payload = []
        for side in (LEFT, RIGHT):
            image = self.images[side][ns]
            self.images[side].clear()
            if (image.width,image.height,image.encoding,image.step) != (960,540,'rgb8',2880):
                raise RuntimeError('invalid camera output')
            info = self.calibration[side]
            if abs(info.k[0]-480)>.01 or abs(info.k[4]-480)>.01:
                raise RuntimeError('wrong camera intrinsics')
            image.header.frame_id = side+'_optical'
            info.header = image.header
            info.p[3] = -192. if side==RIGHT else 0.
            self.cameras[side,'camera_info'].publish(info)
            self.cameras[side,'image_raw'].publish(image)
            payload.append(image.data)
        x,y,yaw = self.pose
        v = 0.
        if self.last:
            old,px,py = self.last
            if old>=ns:
                raise RuntimeError('stale camera stamp')
            v = ((x-px)*cos(yaw)+(y-py)*sin(yaw))*1e9/(ns-old)
        self.stationary = abs(v) < .005
        self.stamp = image.header.stamp
        self.last = (ns,x,y)
        return [f'FRAME {ns} 960 540 {x} {y} {yaw} {v}\n'.encode(), *payload]

    def run(self):
        self.wait(lambda:self.control.service_is_ready() and self.move_entity.service_is_ready()
                  and self.cmd.get_subscription_count(),20,'ROS 2 bridge')
        # Prime rendering and settle the chassis before accepting a client.
        self.capture({'speed':0,'steering':0})
        with socket.socket(socket.AF_UNIX,socket.SOCK_STREAM) as server:
            SOCKET.unlink(missing_ok=True)
            server.bind(str(SOCKET))
            SOCKET.chmod(0o600)
            server.listen(1)
            server.settimeout(.5)
            self.get_logger().info('Stereo initialized, listening on drive.sock')
            while rclpy.ok():
                try:
                    client,_ = server.accept()
                except socket.timeout:
                    continue
                with client,client.makefile('rb') as stream:
                    try:
                        while line := stream.readline(16*1024*1024):
                            if not line.endswith(b'\n'):
                                raise ValueError('incomplete or oversized command')
                            for part in self.capture(json.loads(line)):
                                client.sendall(part)
                    except (BrokenPipeError,ConnectionResetError):
                        pass
                    except Exception as ex:
                        traceback.print_exc()
                        try:
                            client.sendall(('ERROR '+str(ex)+'\n').encode())
                        except OSError:
                            pass
                    finally:
                        self.cmd.publish(Twist())


if __name__ == '__main__':
    rclpy.init()
    drive = Drive()
    try:
        drive.run()
    finally:
        SOCKET.unlink(missing_ok=True)
        drive.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
