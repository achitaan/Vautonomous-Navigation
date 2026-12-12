"""Exercise the complete Gazebo/ROS socket with a short low speed turn."""

import json
from math import cos, sin, hypot, remainder, tau
from pathlib import Path
import socket
import sys

s = socket.socket(socket.AF_UNIX,socket.SOCK_STREAM)
s.settimeout(30)
folder = Path(__file__).resolve().parents[2] / 'build/gazebo'
address = Path(sys.argv[1]) if len(sys.argv)>1 else folder/'drive.sock'
s.connect(str(address))
world = json.loads((address.parent/'active-world.json').read_text())
sx,sy,heading,sz = world.get('spawn',[-100,-81.8,0,0])


def at(forward, lateral=0, up=0):
    return [sx+forward*cos(heading)-lateral*sin(heading),
            sy+forward*sin(heading)+lateral*cos(heading),sz+up]


state = dict(tracking=True, estimate=dict(x=sx,y=sy,z=sz,yaw=heading,speed=0),
             landmarks=[at(13,-.2,1),at(11,-1.2,2)],path=[at(0),at(20)],
             occupied=[at(15,2.8)],plan=[at(0),at(5)],
             actors=[dict(kind='car',x=at(18)[0],y=at(18)[1],z=sz,yaw=heading)])
with s, s.makefile('rb') as stream:
    last = 0
    for frame in range(20):
        est = state['estimate']
        state['time'] = frame*.1
        s.sendall((json.dumps(dict(speed=2.5,steering=.1 if frame>=8 else 0,
                                  reset=frame==0,state=state))+'\n').encode())
        header = stream.readline().decode()
        print(header.strip(),flush=True)
        assert header.startswith('FRAME '),header
        _, ns, width, height, x, y, yaw, v = header.split()
        assert int(ns)>last and (int(width),int(height))==(960,540)
        last = int(ns)
        n = int(width)*int(height)*3
        left, right = stream.read(n),stream.read(n)
        assert len(left)==len(right)==n and left != right
        assert len(set(left[::31]))>50
        if not frame:
            assert hypot(float(x)-sx,float(y)-sy)<.3
        est.update(x=float(x),y=float(y),yaw=float(yaw),speed=float(v))
    assert hypot(float(x)-sx,float(y)-sy)>2 and remainder(float(yaw)-heading,tau)>.025
    # Leave the simulation at the application start, even after a turn.
    s.sendall(b'{"speed":0,"steering":0,"reset":true}\n')
    header = stream.readline().decode()
    print(header.strip())
    _, stamp, _, _, x, y, yaw, v = header.split()
    assert int(stamp)>last and hypot(float(x)-sx,float(y)-sy)<.05
    assert abs(remainder(float(yaw)-heading,tau))<.01 and abs(float(v))<.02
    assert len(stream.read(2*n))==2*n
    print('Paired RGB, position, steering and reset checks passed.')
