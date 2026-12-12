"""Generate offline Fortress assets from the same road network as the simulator.

Combine triangles by material to keep Ogre draw calls bounded. Terrain collision
uses the same fine height grid as the rendered valley, including the grades.
"""

import argparse
from collections import defaultdict
import json
from math import atan2, ceil, cos, hypot, isfinite, pi, sin
from pathlib import Path
from random import Random

from vehicle import actor, appearance, box, car
from architecture import access, building, power_line
from assets import automotive, obj, texture
from landscape import lake_radius, mountains, plant, shore

CAR_COUNT, PERSON_COUNT = 12, 6


def height(x, y):
    # Same analytic terrain as vd::elevation in simulation/world.cpp.
    u = min(1, max(0, (y+65)/170))
    return u*u*(3-2*u)*(5.8+2.9*sin(.026*x)) + .85*sin(.064*y)*u


def point(x, y, lift=0):
    return (x, y, height(x, y)+lift)


def color(hexcode):
    if hexcode=='ffffff':
        return '1 1 1'
    return ' '.join(f'{(c/255)**2.0:.4f}' for c in bytes.fromhex(hexcode))


class Scene:
    def __init__(self, world):
        self.bounds = world.get('bounds',[-190,-170,190,170])
        x0,y0,x1,y1 = self.bounds
        if not all(map(isfinite,self.bounds)) or x0>=x1 or y0>=y1:
            raise ValueError("Expected increasing finite map bounds")
        self.theme = world.get('theme','cedar')
        if self.theme not in ('cedar','plain'):
            raise ValueError("Unknown world theme")
        self.faces = defaultdict(list)
        self.blocks = []
        self.lights = []
        self.driveways = []

    def face(self, paint, a, b, c, d=None):
        self.faces[paint].append((a,b,c))
        if d is not None:
            self.faces[paint].append((a,c,d))

    def block(self, paint, x, y, z, w, d, h, angle=0, solid=False):
        c, s = cos(angle), sin(angle)
        corners = [(x + a*w*c/2 - b*d*s/2, y + a*w*s/2 + b*d*c/2, z)
                   for a,b in [(-1,-1),(1,-1),(1,1),(-1,1)]]
        top = [(i,j,k+h) for i,j,k in corners]
        for i in range(4):
            self.face(paint, corners[i-1], corners[i], top[i], top[i-1])
        self.face(paint, *top)
        if solid:
            self.blocks.append(f"""<collision name="solid{len(self.blocks)}">
              <pose>{x} {y} {z+h/2} 0 0 {angle}</pose>
              <geometry><box><size>{w} {d} {h}</size></box></geometry></collision>""")

    def ground(self):
        x0,y0,x1,y1 = self.bounds
        # A single watertight shared grid for rendering and contact. Avoid
        # T-junctions by selecting uniform spacing per axis on larger maps.
        step=4. if max(x1-x0,y1-y0)>500 else 2.
        nx,ny=ceil((x1-x0)/step),ceil((y1-y0)/step)
        def terrain(i,j):
            x,y=x0+(x1-x0)*i/nx, y0+(y1-y0)*j/ny
            if self.theme=='cedar':
                # Only the off-road lake bed departs from the analytic road
                # elevation. The road and all spawn poses retain the same z.
                r=lake_radius(x,y)
                if r<1.04:
                    return x,y,1.14+max(0,r-.94)*8
            return point(x,y)
        prev=[terrain(i,0) for i in range(nx+1)]
        for j in range(1,ny+1):
            row=[terrain(i,j) for i in range(nx+1)]
            for i in range(nx):
                self.face('89a25b',prev[i],prev[i+1],row[i+1],row[i])
            prev=row
        mountains(self,self.bounds)
        if self.theme=='cedar':
            shore(self,point)

    def roads(self, roads):
        rng = Random(113)
        for rid, road in enumerate(roads):
            length = 0
            total = sum(hypot(a[0]-b[0],a[1]-b[1]) for a,b in zip(road['points'],road['points'][1:]))
            for a,b in zip(road['points'],road['points'][1:]):
                dx,dy = b[0]-a[0], b[1]-a[1]
                dist = hypot(dx,dy)
                theta = atan2(dy,dx)
                def at(f,y,z):
                    return point(a[0]+cos(theta)*f-sin(theta)*y,
                                 a[1]+sin(theta)*f+cos(theta)*y, z)
                def strip(paint,x,w,y,d,z):
                    if w>.002:
                        self.face(paint, at(x,y-d/2,z),at(x+w,y-d/2,z),
                                  at(x+w,y+d/2,z),at(x,y+d/2,z))
                # The camber is low. Use offset layers for the gravel verge,
                # bitumen and thermoplastic paint, trimming lines at junctions.
                strip('acaa91',-.40,dist+.8,0,8.1,.020)
                strip('52575c',-.34,dist+.68,0,7.2,.039+.0003*(rid%21))
                lo,hi=max(0,4.18-length),min(dist,total-4.18-length)
                circle = road.get('oneWay',False)
                if circle:
                    strip('f2c357',-.12,dist+.24,3.31,.153,.066)
                    if lo<hi:
                        strip('eae5d4',lo,hi-lo,-3.37,.13,.060)
                elif lo<hi:
                    for side in [-1,1]:
                        strip('eae5d4',lo-.07,hi-lo+.14,side*3.37,.13,.062)
                    if min(length,total-length)<21:
                        for side in [-1,1]:
                            strip('f2c357',lo-.04,hi-lo+.08,side*.116,.098,.061)
                    elif int(length/3)%2==0:
                        strip('f2c357',lo,min(2.4,hi-lo),0,.13,.061)
                # Low-contrast repair patches break up the repeating texture
                # and supply static subpixel support as the car turns.
                for _ in range(8):
                    strip(rng.choice(['42484c','74777a','666a70']),
                          rng.random()*dist,rng.uniform(.055,.4),rng.uniform(-3.1,3.1),
                          rng.uniform(.054,.165),.051)
                length += dist

    def crosswalk(self,p):
        # Sign foundations are 4.6 m to the right of the approach centerline.
        # Place the transverse bar in the incoming lane only.
        c,s = cos(p['yaw']),sin(p['yaw'])
        def pt(a,b):
            b+=4.6
            return point(p['x']+a*c-b*s,p['y']+a*s+b*c,.087)
        def mark(a,b,w,d):
            self.face('eae5d4',pt(a,b),pt(a+w,b),pt(a+w,b+d),pt(a,b+d))
        if p['kind']=='yield':
            for i in range(6):
                y = -3.25+.515*i
                self.face('eae5d4',pt(-.51,y+.19),pt(0,y+.39),pt(0,y))
                self.face('eae5d4',pt(-.51,y+.19),pt(0,y),pt(0,y+.39))
        else:
            mark(-.36,-3.32,.34,3.08)
            for i in range(10):
                mark(.46,-3.26+i*.68,1.46,.36)

    def prop(self, kind, x, y, z, w, d, h, yaw):
        def part(paint,a,b,l,width,depth,ht,solid=False):
            self.block(paint,x+a*cos(yaw)-b*sin(yaw),y+a*sin(yaw)+b*cos(yaw),
                       z+l,width,depth,ht,yaw,solid)
        if kind in ('pine','rock'):
            plant(self,x,y,z,w,d,h,yaw,kind=='rock')
        elif kind in ('barn','house'):
            building(self,kind,x,y,z,w,d,h,yaw)
        elif kind=='fence':
            part('886341',-w*.49,0,-.2,.16,.15,h+.2,True)
            for u in [.36,.84]:
                part('b58e61',0,0,h*u,w,d,.105)
            part('d1b183',-w*.49,0,h,.205,.192,.053)
        elif kind=='post':
            part('eceadc',0,0,-.16,w,d,h+.16)
            part('282c32',0,0,h-.3,w+.02,d+.02,.21)
            part('ecac3b',0,0,h-.23,w+.035,d+.03,.07)
        elif kind=='barrier':
            part('ffffff',0,0,0,w,d,h,True)
            for s in [-1,0,1]:
                part('ff8010',0,s*.78,.02,w+.05,.43,h-.04)
        else:
            part('6f787c',0,0,-.17,.1,.1,h+.17,True)
            if kind=='signal':
                part('20242c',0,0,h-1.38,.23,.65,1.38)
                self.lights.append((x,y,z+h,yaw))
                return
            if kind.startswith('speed'):
                part('ffffff',-.09,0,h-1.2,.04,w,1.2)
                for i,digit in enumerate(kind[-2:]):
                    for k,(b,v) in enumerate([(0,.237),(.12,.12),(.12,-.12),(0,-.237),(-.12,-.12),(-.12,.12),(0,0)]):
                        if k in {'3':[0,1,2,3,6],'4':[1,2,5,6],'0':[0,1,2,3,4,5]}[digit]:
                            part('22282c',-.13,-b+.42*(.5-i),h-.6+v-(.035 if k in [0,3,6] else .12),
                                 .018,.297 if k in [0,3,6] else .062,.070 if k in [0,3,6] else .24)
                return
            # Retroreflective red ring, white insert, distinct regulatory silhouettes.
            sides = 8 if kind=='stop' else (3 if kind=='yield' else 24)
            for layer,rgb in enumerate(['ffffff','ff2118'] if kind=='stop' else ['ff2118','ffffff']):
                def sign(i):
                    t = 2*pi*(i+.5)/sides + (pi/2 if sides==3 else 0)
                    a, b = -.1-.01*layer, (.5-.052*layer)*cos(t)
                    return x+a*cos(yaw)-b*sin(yaw),y+a*sin(yaw)+b*cos(yaw),z+h-.5+(.5-.052*layer)*sin(t)
                for i in range(1,sides-1):
                    self.face(rgb,sign(0),sign(i+1),sign(i))
            if kind=='stop':
                # Actual lettering on the octagon, front face only.
                font = [(7,4,7,1,7),(7,2,2,2,2),(7,5,5,5,7),(6,5,6,4,4)]
                def stroke(a,b):
                    v=(7.5-a)*.036
                    return x-.131*cos(yaw)-v*sin(yaw),y-.131*sin(yaw)+v*cos(yaw),z+h-.404-b*.038
                for j,letter in enumerate(font):
                    for row,bits in enumerate(letter):
                        for k in range(3):
                            if bits & (4 >> k):
                                a=j*4+k
                                self.face('ffffff',stroke(a,row),stroke(a,row+1),stroke(a+1,row+1),stroke(a+1,row))

    def write(self, out):
        sdf = []
        meshes = out / 'meshes'
        meshes.mkdir(exist_ok=True)
        automotive(meshes)
        textures={'52575c':('asphalt',7.3),'89a25b':('meadow',12.7)}
        for stem,_ in textures.values():
            texture(meshes/(stem+'.png'),stem)
        with (meshes/'valley.mtl').open('w') as materials:
            for paint in self.faces:
                materials.write(f'newmtl m{paint}\nKa {color(paint)}\nKd {color(paint)}\nKs 0 0 0\n')
                if paint in textures:
                    materials.write(f'map_Kd {textures[paint][0]}.png\n')
        for paint, faces in self.faces.items():
            filename = meshes / f'{paint}.obj'
            stem,scale = textures.get(paint,('',0))
            obj(filename,faces,paint,scale)
            mesh = f'<geometry><mesh><uri>file:///ws/meshes/{filename.name}</uri></mesh></geometry>'
            material = appearance(color(paint))
            if stem:
                material = (f'<material><ambient>{color(paint)} 1</ambient>'
                            '<diffuse>1 1 1 1</diffuse><pbr><metal>'
                            f'<albedo_map>file:///ws/meshes/{stem}.png</albedo_map>'
                            '<metalness>0</metalness><roughness>.96</roughness>'
                            '</metal></pbr></material>')
            sdf.append(f'<visual name="m{paint}">{mesh}{material}</visual>')
            if paint=='89a25b':
                sdf.append(f'<collision name="terrain">{mesh}</collision>')
        return ''.join(sdf+self.blocks)


def generate(world, out):
    scene = Scene(world)
    spawn_x,spawn_y,spawn_yaw,spawn_z = world.get('spawn',[-100,-81.8,0,0])
    if not all(map(isfinite,(spawn_x,spawn_y,spawn_yaw,spawn_z))):
        raise ValueError('Nonfinite launch pose')
    scene.ground()
    scene.roads(world['roads'])
    scene.driveways = access(scene,world,point)
    if scene.theme=='cedar':
        power_line(scene,point)
    lots = [p for p in world['props'] if p['kind'] in ('barn','house')]
    for p in world['props']:
        x,y = p['x'],p['y']
        if p['kind'] in ('rock','pine'):
            radius = .57*max(p['w'],p['d'])
            if any(abs(x-b['x']) < b['w']*.54+radius and
                   abs(y-b['y']) < b['d']*.54+radius+1.15 for b in lots):
                continue
            if scene.theme=='cedar' and lake_radius(x,y)<1.085:
                continue
            if any(abs(x-c)<w+radius and a-radius<y<b+radius for c,a,b,w in scene.driveways):
                continue
            if scene.theme=='cedar' and -111 < x < -10 and abs(y+74.95)<radius+1:
                continue
        if p['kind'] in ('fence','post'):
            if any(abs(x-c)<w+.5*p['w'] and a-.4<y<b+.4 for c,a,b,w in scene.driveways):
                continue
        if p['kind'] in ('signal','stop','yield'):
            scene.crosswalk(p)
        scene.prop(**p)
    (out / 'lights.json').write_text(json.dumps(scene.lights))
    actors = ''.join(actor(f'{kind}{i}', kind=='person', i)
                     for kind,n in [('car',CAR_COUNT), ('person',PERSON_COUNT)] for i in range(n))
    lights = ''
    for i in range(len(scene.lights)):
        for kind, rgb in [('red','1 0.01 0'),('yellow','1 .64 0'),('green','.01 1 .018')]:
            lamp = box('lamp','0 0 0 0 0 0','.065 .37 .35',rgb)
            lights += f'<model name="{kind}{i}"><static>true</static><pose>0 0 -80 0 0 0</pose><link name="lamp">{lamp}</link></model>'
    return f"""<?xml version="1.0"?>
    <sdf version="1.8"><world name="cedar_valley">
      <physics name="road" type="ignored"><max_step_size>.002</max_step_size><real_time_factor>1</real_time_factor></physics>
      <plugin filename="ignition-gazebo-physics-system" name="gz::sim::systems::Physics"/>
      <plugin filename="ignition-gazebo-user-commands-system" name="gz::sim::systems::UserCommands"/>
      <plugin filename="ignition-gazebo-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
      <plugin filename="ignition-gazebo-sensors-system" name="gz::sim::systems::Sensors"><render_engine>ogre2</render_engine></plugin>
      <scene><ambient>.68 .69 .71 1</ambient><background>.49 .72 .89 1</background><shadows>false</shadows></scene>
      <light name="sun" type="directional"><cast_shadows>false</cast_shadows>
      <diffuse>.68 .65 .57 1</diffuse><specular>.02 .02 .02 1</specular><direction>.43 .28 -.86</direction></light>
      <model name="valley"><static>true</static><link name="valley">{scene.write(out)}</link></model>
      {actors}{lights}{car(spawn_x,spawn_y,spawn_z,spawn_yaw)}
    </world></sdf>"""


if __name__ == '__main__':
    args = argparse.ArgumentParser()
    args.add_argument('world', type=Path)
    args.add_argument('out', type=Path)
    args.add_argument('--asset-root',type=Path,
                      help='Override the /ws mesh root for a native host export')
    opt = args.parse_args()
    opt.out.mkdir(parents=True, exist_ok=True)
    data=generate(json.loads(opt.world.read_text()),opt.out)
    if opt.asset_root:
        data=data.replace('file:///ws/',opt.asset_root.resolve().as_uri()+'/')
    (opt.out/'cedar.sdf').write_text(data)
