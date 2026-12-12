"""Cedar Valley facades, farm access and utility details, in local metric frames."""
from math import cos, sin, hypot
from random import Random

TRIM = 'f3ead7'
SLATE = '354b56'
WOOD = '806048'
BRICK = '904734'
SHADOW = '293d48'
GLASS = '618494'
METAL = '9ca7a5'


def building(scene, kind, x, y, z, w, d, h, yaw):
    farm = kind == 'barn'
    village = scene.theme=='cedar' and 24<x<95 and abs(y)<30
    rng = Random(int(x*5+y))
    wall = ('aa422e' if farm else
            rng.choice(['e5c38e','e7ddbc','c3cbb9','d69878','92acaa']))
    roof = SLATE if farm else rng.choice(['854634','5d5750','4b575c'])
    trim = TRIM
    eaves = h*(.625 if farm else .72)
    ca, sa = cos(yaw), sin(yaw)

    def at(a,b,k):
        return (x+a*ca-b*sa,y+a*sa+b*ca,z+k)

    def block(c,a,b,k,dx,dy,dz,collision=False):
        scene.block(c,*at(a,b,k),dx,dy,dz,yaw,collision)

    block(wall,0,0,-.86,w,d,eaves+.86,True)
    block('777671',0,0,-.9,w+.07,d+.07,1.14)
    # Continuous gambrel on agricultural sheds, pitched terracotta roofs on
    # houses. Barge boards trace both ends of each roof section.
    profile = [(d*.545,eaves-.065)]
    if farm:
        profile.append((d*.335,eaves+(h-eaves)*.70))
    profile.append((0,h))
    for s in [-1,1]:
        for (b0,k0),(b1,k1) in zip(profile,profile[1:]):
            def slope(a,b,k,lift=0):
                return at(a*w*.53,s*b,k+lift)
            scene.face(roof,slope(s,b0,k0),slope(-s,b0,k0),
                       slope(-s,b1,k1),slope(s,b1,k1))
            for t in [-1,1]:
                scene.face(wall,at(t*w/2,0,eaves-.1),at(t*w/2,t*s*b0,k0),
                           at(t*w/2,t*s*b1,k1))
                scene.face(trim,slope(t,b0,k0),slope(t,b1,k1),
                           slope(t,b1,k1,-.135),slope(t,b0,k0,-.135))
                # Visible from below the deep eaves.
                scene.face(trim,slope(t,b0,k0,-.135),slope(t,b1,k1,-.135),
                           slope(t,b1,k1),slope(t,b0,k0))
            if farm:
                for j in range(-int(w),int(w)+1):
                    a = j*.5
                    scene.face('596e77',at(a,s*b0,k0+.021),at(a+.029,s*b0,k0+.021),
                               at(a+.029,s*b1,k1+.021),at(a,s*b1,k1+.021))
        block(trim,0,s*d*.541,eaves-.2,w*1.06,.093,.18)
        block(METAL,0,s*d*.546,eaves-.2,w*1.06,.063,.072)
        for t in [-1,1]:
            block(trim,t*(w*.5-.065),s*d*.5,.15,.174,.16,eaves-.16)
    block(roof,0,0,h-.038,1.08*w,.18,.14)

    # Thin decor is drawn as front-facing quads, grouped by material. The
    # same recipe rotates onto gable ends so every approach sees detail.
    for face in range(4):
        end = face>=2
        side = 1 if face%2 else -1
        span = d if end else w
        def panel(u,v,r=.02):
            if end:
                return at(side*(w*.5+r),side*u,v)
            return at(-side*u,side*(d*.5+r),v)

        def rect(c,u,v,width,ht,r=.02):
            a,b = u-width*.5,u+width*.5
            scene.face(c,panel(a,v,r),panel(b,v,r),panel(b,v+ht,r),panel(a,v+ht,r))

        def brace(c,a,b,v0,v1,thickness=.067,r=.076):
            scene.face(c,panel(a,v0,r),panel(b,v1,r),panel(b,v1+thickness,r),panel(a,v0+thickness,r))

        def window(u,v,width=1.32,ht=1.33):
            rect(trim,u,v-.065,width+.16,ht+.14,.052)
            rect(SHADOW,u,v,width,ht,.066)
            for col in [-1,1]:
                a=u+col*width*.244
                rect(GLASS,a,v+ht*.48,width*.41,ht*.46,.072)
                rect(SLATE,a,v+.055,width*.41,ht*.37,.072)
                brace('8faab1',a-width*.2,a+width*.2,v+ht*.59,v+ht*.77,.058,.079)
            rect(trim,u,v+ht*.44,width,.048,.083)
            rect(trim,u,v,.054,ht,.084)
            rect('ddd1b7',u,v-.105,width+.31,.105,.09)
            if not farm and not village:
                for t in [-1,1]:
                    rect(SLATE,u+t*(width*.5+.23),v,.25,ht,.045)
                    for j in range(5):
                        rect('577471',u+t*(width*.5+.23),v+.15+j*ht*.16,.236,.026,.054)

        if farm:
            for i in range(int(span/.29)):
                rect('883629',-span/2+.13+i*.29,.24,.027,eaves-.26,.026)
            door = 3.18 if end else 3.87
            cap = min(3.23,eaves-.49)
            rect(trim,0,-.2,door+.34,cap+.46,.037)
            rect('752f26',0,-.18,door,cap+.22,.045)
            for t in [-1,1]:
                u=t*door*.25
                rect('9a3929',u,.034,door*.48,cap-.035,.056)
                for k in [0,cap-.14]:
                    rect(trim,u,k,door*.49,.135,.07)
                lo,hi=u-door*.228,u+door*.228
                brace(trim,lo,hi,.09,cap-.20,.117,.081)
                brace(trim,lo,hi,cap-.20,.09,.117,.081)
                rect(trim,u-t*door*.23,0,.095,cap,.085)
                rect(SHADOW,t*.184,cap*.45,.062,.28,.096)
                window(t*span*.347,1.63,1.24,1.16)
                if span>15:
                    window(t*span*.206,1.63,1.24,1.16)
            if end:
                window(0,eaves+.18,1.42,1.18)
        else:
            rect(trim,0,-.16,1.37,2.59,.036)
            rect(SLATE,0,-.10,1.15,2.4,.052)
            rect(GLASS,0,1.22,.84,.89,.084)
            rect('daab54',.39,.97,.074,.11,.093)
            for t in [-1,1]:
                window(t*span*.298,.76,1.86 if village else 1.35,1.44)
            if eaves>=4.03:
                for i in [-1,0,1]:
                    window(i*span*.299,2.89,1.11,1.04)
            if end:
                for k in range(4):
                    rect(trim,0,eaves+.135+k*.109,.88-k*.066,.061,.063)
            if not end:
                block('b5ac92',0,side*(d/2+.33),-.20,1.66,.70,.40)
                if village:
                    # Alternating fabric panels on supported shop awnings.
                    for j in range(18):
                        a,b=span*(-.45+.05*j),span*(-.40+.05*j)
                        paint=trim if j%2 else ('4f7569' if x<55 else BRICK)
                        scene.face(paint,panel(a,2.43,1.04),panel(b,2.43,1.04),
                                   panel(b,2.81,.045),panel(a,2.81,.045))
                        rect(paint,(a+b)/2,2.29,b-a,.14,1.04)
                else:
                    block(roof,0,side*(d*.5+.48),2.48,2.46,1.08,.15)
                    for t in [-1,1]:
                        block(trim,t*1.04,side*(d*.5+.83),-.38,.118,.118,2.92)
    if farm:
        # Vented cupola with hipped roof.
        block(trim,0,0,h-.25,1.62,1.62,1.37)
        for j in range(4):
            block(SLATE,0,0,h+.22+j*.195,1.65,1.65,.108)
        ring=[at(i,j,h+1.12) for i,j in [(-1,-1),(1,-1),(1,1),(-1,1)]]
        for j in range(4):
            scene.face(roof,ring[j-1],ring[j],at(0,0,h+1.95))
    else:
        block(BRICK,-.29*w,.19*d,h*.62,.68,.75,h*.465)
        block('655950',-.29*w,.19*d,h*1.085,.83,.9,.17)


def access(scene, world, point):
    """Lay drive aprons to the nearest centerline, reserving their footprint."""
    cleared = []
    if not any(road['points'] for road in world['roads']):
        return cleared
    for p in world['props']:
        if p['kind'] not in ('barn','house'):
            continue
        x,y = p['x'],p['y']
        q = min((q for road in world['roads'] for q in road['points']),
                key=lambda q: hypot(x-q[0],y-q[1]))
        direction = 1 if q[1]>y else -1
        begin = y+direction*p['d']*.49
        end = q[1]-direction*3.52
        if abs(end-begin)>21 or abs(q[0]-x)>5:
            continue
        width = 2.12 if p['kind']=='barn' else 1.57
        cleared.append((x,min(begin,end),max(begin,end),width))
        k = max(1,int(abs(end-begin)))
        for i in range(k):
            a,b = sorted([begin+(end-begin)*j/k for j in [i,i+1]])
            for center,radius,paint,lift in [(0,width,'ad9f87',.029),
                                           (-.87,.24,'c1b29c',.039),(.87,.24,'c1b29c',.039)]:
                u,v=x+center-radius,x+center+radius
                scene.face(paint,point(u,a,lift),point(v,a,lift),point(v,b,lift),point(u,b,lift))
    return cleared


def power_line(scene, point):
    """A rural distribution line along the north shoulder of the farm road."""
    poles = [(-110,-74.95),(-98,-74.95),(-81,-74.95),(-62,-74.95),
             (-45,-74.95),(-28,-74.95),(-12,-74.95)]
    for x,y in poles:
        scene.block(WOOD,*point(x,y,-.1),.185,.185,7.96)
        scene.block(WOOD,*point(x,y,7.31),.14,2.04,.128)
        for t in [-1,1]:
            scene.block(METAL,*point(x,y+t*.83,7.43),.114,.114,.202)
            scene.block(GLASS,*point(x,y+t*.83,7.54),.17,.17,.063)
    for (x0,y),(x1,_) in zip(poles,poles[1:]):
        for offset in [-.83,.83]:
            for k in range(10):
                def line(j,z):
                    t=j/10
                    return point(x0+t*(x1-x0),y+offset,7.635-1.62*t*(1-t)+z)
                a,b,c,d = line(k,0),line(k+1,0),line(k+1,.027),line(k,.027)
                scene.face(SHADOW,a,b,c,d)
                scene.face(SHADOW,d,c,b,a)
