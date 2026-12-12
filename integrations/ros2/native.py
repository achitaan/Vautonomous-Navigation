"""Native controls and RViz scene. Runs independently of the physics barrier.

Only the connected C++ client can advance the simulator. A steady timer keeps
ROS input, command expiry and RViz controls responsive when /clock is paused.
"""
import argparse
import json
from math import hypot, isfinite
from pathlib import Path
import re
import socket
import time

import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.qos import QoSProfile, DurabilityPolicy
from builtin_interfaces.msg import Time
from geometry_msgs.msg import Point, PoseStamped
from std_msgs.msg import Int32, String
from visualization_msgs.msg import Marker, MarkerArray
from drive import Outputs, set_point

MAP = 'map'
AQUA = (.23, .95, .78)
GOLD = (1., .8, .25)
WHITE = (.9, .94, 1.)
DARK = (.11, .24, .32)
RED = (1., .34, .24)
VALID = re.compile(r'(?:start|pause|step|manual|auto|reset|stop|goal [0-9]{1,2}|keys -?[01] -?[01])')
MOVEMENT = {87:(1,0), 83:(-1,0), 65:(0,1), 68:(0,-1), 81:(1,1), 69:(1,-1),
            16777235:(1,0),16777237:(-1,0),16777234:(0,1),16777236:(0,-1)}


def shape(namespace, index, kind, position, scale, color, text=''):
    item = Marker(ns=namespace,id=index,type=kind,text=text)
    item.header.frame_id = MAP
    item.pose.orientation.w = 1.
    set_point(item.pose.position,position)
    set_point(item.scale,scale)
    item.color.r,item.color.g,item.color.b = color
    item.color.a = 1.
    return item


def label(ns,index,at,size,text,color=WHITE):
    return shape(ns,index,Marker.TEXT_VIEW_FACING,at,[0,0,size],color,text)


def roads(world):
    result = MarkerArray()
    for index,road in enumerate(world['roads']):
        # Keep the geometric lane map and the measured occupancy grid separate.
        for name,width,paint,lift in [('pavement',7.2,(.11,.18,.24),.07),
                                      ('divider',.41,(.52,.66,.65),.10)]:
            line = shape(name,index,Marker.LINE_STRIP,[0,0,0],[width,0,0],paint)
            for x,y,z in road['points']:
                line.points.append(Point(x=float(x),y=float(y),z=float(z)+lift))
            result.markers.append(line)
    return result


class Native(Node):
    def __init__(self, folder):
        super().__init__('cedar_native')
        self.world = json.loads((folder/'active-world.json').read_text())
        self.stops = self.world['destinations']
        self.map = roads(self.world)
        self.out = Outputs(self,self.world)
        x0,y0,x1,y1 = self.world.get('bounds',[-170,-160,170,160])
        self.mx, self.my = (x0+x1)/2,(y0+y1)/2
        self.factor = max(1.,(x1-x0)/340,(y1-y0)/320)
        style = Path(__file__).with_name('cedar.rviz').read_text()
        style = style.replace('Scale: 2.05', f'Scale: {2.05/self.factor:.4f}')
        style = style.replace('      X: 0\n      Y: 0',f'      X: {self.mx}\n      Y: {self.my}')
        (folder/'cedar.rviz').write_text(style)
        self.state = {}
        self.paused, self.manual = True,False
        self.goal = 0
        self.last_key = {}
        self.last_motion = None
        self.socket_path = folder / 'control.sock'
        self.socket_path.unlink(missing_ok=True)
        self.listener = socket.socket(socket.AF_UNIX,socket.SOCK_STREAM)
        self.listener.bind(str(self.socket_path))
        self.socket_path.chmod(0o600)
        self.listener.setblocking(False)
        self.listener.listen(1)
        self.client = None
        self.buffer = bytearray()
        qos = QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.background = self.create_publisher(MarkerArray,'/cedar/roads',qos)
        self.markers = self.create_publisher(MarkerArray,'/cedar/navigation',qos)
        self.status = self.create_publisher(String,'/cedar/state',qos)
        self.create_subscription(PoseStamped,'/goal_pose',self.choose_goal,5)
        self.create_subscription(Int32,'/keyboard/keypress',self.key,8)
        self.create_subscription(String,'/cedar/command',lambda msg:self.send(msg.data.strip()),5)
        self.create_subscription(String,'/cedar/frame_state',self.fallback,2)
        self.steady = Clock(clock_type=ClockType.STEADY_TIME)
        self.buttons()
        self.create_timer(.03,self.poll,clock=self.steady)
        self.create_timer(1.,self.refresh,clock=self.steady)
        self.refresh()

    def buttons(self):
        # The smaller headless Humble image may omit interactive_markers.
        try:
            from interactive_markers.interactive_marker_server import InteractiveMarkerServer
            from visualization_msgs.msg import InteractiveMarker, InteractiveMarkerControl
        except ImportError:
            return
        self.buttons_server = InteractiveMarkerServer(self,'/cedar/controls')
        for i,command in enumerate(['start','pause','step','manual','auto','reset','stop']):
            button = InteractiveMarker(name=command,scale=1.)
            button.header.frame_id = MAP
            set_point(button.pose.position,[self.mx+(i-3)*37*self.factor,self.my-118*self.factor,24])
            button.pose.orientation.w = 1.
            c = InteractiveMarkerControl(name=command,always_visible=True,
                                         interaction_mode=InteractiveMarkerControl.BUTTON)
            color = (.67,.11,.08) if command=='stop' else (.01,.41,.34) if command=='start' else DARK
            c.markers = [shape('button',0,Marker.CUBE,[0,0,0],[34*self.factor,12*self.factor,.3],color),
                         label('command',0,[0,0,1],5.5*self.factor,command.upper())]
            for part in c.markers:
                part.header.frame_id = ''
            button.controls.append(c)
            self.buttons_server.insert(button,feedback_callback=self.click)
        self.buttons_server.applyChanges()

    def click(self, feedback):
        if feedback.event_type==feedback.BUTTON_CLICK:
            self.send(feedback.marker_name)

    def choose_goal(self,msg):
        if msg.header.frame_id not in ('',MAP):
            return
        pos = msg.pose.position
        if isfinite(pos.x) and isfinite(pos.y):
            i = min(range(len(self.stops)),key=lambda k:hypot(
                self.stops[k]['point'][0]-pos.x,self.stops[k]['point'][1]-pos.y))
            self.send(f'goal {i}')

    def key(self,msg):
        key, now = msg.data,time.monotonic()
        if key in MOVEMENT:
            if not self.manual or self.paused:
                return
            t,s = MOVEMENT[key]
            if not t and self.last_motion and now-self.last_motion[0] < .45:
                t = self.last_motion[1]
            self.last_motion = (now,t)
            self.send(f'keys {t} {s}')
            return
        elapsed = now-self.last_key.get(key,0)
        self.last_key[key] = now
        if elapsed < .65 and key != 88:
            return
        op = {32:'start' if self.paused else 'pause',77:'auto' if self.manual else 'manual',
              80:'pause',78:'step',88:'stop',82:'reset',16777219:'reset'}.get(key)
        if 49 <= key <= 57 and key-49<len(self.stops):
            op = f'goal {key-49}'
        if op:
            self.send(op)

    def send(self,op):
        if not self.client or not VALID.fullmatch(op):
            return
        if op.startswith('goal ') and int(op[5:])>=len(self.stops):
            return
        try:
            self.client.sendall((op+'\n').encode())
        except OSError:
            self.detach()
            return
        if op.startswith('goal '):
            self.goal = int(op[5:])
        elif op in ('start','pause','step','stop','reset'):
            self.paused = op!='start'
            self.last_motion = None
        elif op in ('auto','manual'):
            self.manual = op=='manual'
            self.last_motion = None
        self.draw()

    def draw(self):
        markers = MarkerArray()
        for i,stop in enumerate(self.stops):
            x,y,z = stop['point']
            tint = GOLD if i==self.goal else AQUA
            markers.markers.append(shape('stop',i,Marker.CYLINDER,[x,y,z+1],[5,5,1.4],tint))
            dy = -9 if y < -40 else 10
            markers.markers.append(label('name',i,[x,y+dy*self.factor,z+5],5.6*self.factor,
                                         f"{i+1}  {stop['name']}",tint))
        state = self.state
        est = state.get('estimate') or {}
        if est:
            x,y,z = est['x'],est['y'],est.get('z',0)
            marks = shape('position',0,Marker.SPHERE,[x,y,z+1.5],[4,4,4],(.99,.43,.20))
            markers.markers.append(marks)
        status = 'PAUSED' if self.paused else 'DRIVING'
        if not self.client:
            status = 'NO CONTROL CLIENT'
        elif state.get('emergency'):
            status = 'STOPPED'
        else:
            status += '   MANUAL' if self.manual else '   AUTO'
        speed = float(est.get('speed',0))*3.6
        tracker = 'SLAM OK' if state.get('tracking') else 'ACQUIRING'
        markers.markers.append(label('status',0,[self.mx,self.my+122*self.factor,20],6.4*self.factor,
            f'{status}    {speed:.1f} km/h    {tracker}    {self.stops[self.goal]["name"]}',
            RED if state.get('emergency') else WHITE))
        self.markers.publish(markers)

    def refresh(self):
        self.background.publish(self.map)
        self.draw()

    def update(self,state,stamp):
        if state.get('camera_ns',0)>0:
            sec,nsec = divmod(int(state['camera_ns']),1_000_000_000)
            stamp = Time(sec=sec,nanosec=nsec)
        self.state = state
        self.goal = state.get('goal',self.goal)
        self.paused = state.get('paused',self.paused)
        self.manual = state.get('manual',self.manual)
        self.status.publish(String(data=json.dumps(state,separators=(',',':'))))
        self.out.publish(state,stamp)
        self.draw()

    def fallback(self,msg):
        if self.client:
            return
        data = json.loads(msg.data)
        self.update(data['state'],Time(sec=data['sec'],nanosec=data['nanosec']))

    def detach(self):
        self.client.close()
        self.client = None
        self.last_motion = None
        self.buffer.clear()
        self.draw()

    def poll(self):
        if not self.client:
            try:
                self.client,_ = self.listener.accept()
                self.client.setblocking(False)
            except BlockingIOError:
                return
        try:
            while True:
                chunk = self.client.recv(65536)
                if not chunk:
                    self.detach()
                    return
                self.buffer.extend(chunk)
                if len(self.buffer)>16*1024*1024:
                    raise ValueError('oversized telemetry')
                while (end:=self.buffer.find(b'\n'))>=0:
                    state = json.loads(self.buffer[:end])
                    del self.buffer[:end+1]
                    self.update(state,self.get_clock().now().to_msg())
        except BlockingIOError:
            pass
        except (OSError,ValueError,TypeError,KeyError,IndexError) as err:
            self.get_logger().warning(str(err))
            self.detach()
        if self.last_motion and time.monotonic()-self.last_motion[0]>.45:
            self.last_motion = None
            self.send('keys 0 0')


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--folder',default='/ws',type=Path)
    opt, ros_args = parser.parse_known_args()
    rclpy.init(args=ros_args)
    node = Native(opt.folder)
    try:
        rclpy.spin(node)
    except (ExternalShutdownException,KeyboardInterrupt):
        pass
    finally:
        node.socket_path.unlink(missing_ok=True)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
