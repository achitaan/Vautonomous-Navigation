"""Distant ridges and stands of cedar, spruce, birch, and field stone."""
from math import pi, sin, cos, hypot
from random import Random


def mountains(scene,bounds):
    x0,y0,x1,y1=bounds
    cx,cy=(x0+x1)/2,(y0+y1)/2
    rng = Random(81)
    n = 128
    for layer in [0,1]:
        # A continuous folded ridge, with a separate far chain visible in
        # the saddles. All surfaces face the center of the valley.
        terrain = []
        for i in range(n):
            a = (i+layer*.47)*2*pi/n
            extent = min((x1-x0)/max(.001,2*abs(cos(a))),
                         (y1-y0)/max(.001,2*abs(sin(a))))
            r = max(222,extent+34)+layer*64+8*sin(a*9)
            summit = 29+11*sin(a*6)+8*sin(a*13)+rng.uniform(-4,6)
            summit += layer*(25+16*sin(a*7+1.5))
            levels = []
            for k,alt in enumerate([-8,summit*.64,summit]):
                dist = r-(2-k)*16+rng.uniform(-7,7)
                levels.append((cx+dist*cos(a),cy+dist*sin(a),alt))
            terrain.append(levels)
        for i in range(n):
            a,b = terrain[i-1],terrain[i]
            base = ['627f77','537465','5a7568'] if not layer else ['899ea1','8797a0','a6b6b7']
            scene.face(rng.choice(base),b[0],a[0],a[1],b[1])
            col = 'e3e8e1' if a[2][2]>66 else rng.choice(base)
            scene.face(col,b[1],a[1],a[2])
            scene.face(col if b[2][2]>66 else rng.choice(base),b[1],a[2],b[2])


def lake_radius(x,y):
    return hypot((x+76)/25,(y-41)/30)


def shore(scene, point):
    # A shallow irregular basin with a narrow sand rim. Topology and water
    # level agree at the shore so terrain cannot poke through the lake.
    for i in range(72):
        def edge(j,r):
            a = j*pi/36
            return (-76+25*r*cos(a),41+30*r*sin(a),1.42)
        scene.face('558fa0',(-76,41,1.42),edge(i,.94),edge(i+1,.94))
        a,b = edge(i,1.045),edge(i+1,1.045)
        scene.face('cbbb93',edge(i,.936),point(*a[:2],.063),point(*b[:2],.063),edge(i+1,.936))
    for i in range(24):
        scene.block('987353',-102.5+i*.34,41,1.9,.324,2.22,.104)
    for i in range(3):
        for side in [-1,1]:
            scene.block('74503a',-101+i*3,41+side*.98,.23,.142,.15,1.97)


def plant(scene, x, y, z, w, d, h, yaw, rock):
    rng = Random(round(x*317+y*253))
    deciduous = not rock and rng.random()<.24
    if rock:
        trunk = ['7b7f78','9b9a8a','878278']
        scene.block(trunk[0],x,y,z-.2,w*.41,d*.41,h*.5,yaw,True)
        profile = [(.43,-.23),(.51,.32),(.32,.84),(.12,.98)]
    else:
        scene.block('705240' if not deciduous else 'ab9471',x,y,z-.24,.25,.25,h*.64,yaw,True)
        if deciduous:
            trunk = rng.choice([['799049','8da14d','94aa55'],['b58938','c49c46','a07332']])
            profile = [(.12,.32),(.49,.52),(.54,.72),(.29,.93)]
        else:
            trunk = rng.choice([['3b6244','487553','355844'],['375a49','406e56','2c5045'],
                                ['516c40','60814a','46663e']])
            profile = [(.49,.19),(.18,.48),(.40,.415),(.095,.737),(.275,.66)]
    last = None
    for k,(r,lift) in enumerate(profile):
        ring = []
        for i in range(7):
            a = yaw+2*pi*i/7+k*.23
            m = rng.uniform(.83,1.12)
            ring.append((x+w*r*cos(a)*m,y+d*r*sin(a)*m,z+h*(lift+rng.uniform(-.022,.022))))
        if last:
            for i in range(7):
                scene.face(trunk[(k+i//2)%3],last[i-1],last[i],ring[i],ring[i-1])
        else:
            for i in range(7):
                scene.face(trunk[0],ring[i],ring[i-1],(x,y,z+h*lift))
        last=ring
    for i in range(7):
        scene.face(trunk[i//3],last[i-1],last[i],(x+.035*w,y+.02*d,z+h))
