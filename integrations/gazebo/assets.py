"""Deterministic mesh and material authoring for the native Ogre2 scene."""
from math import cos, hypot, pi, sin
from random import Random
from struct import pack
from zlib import compress, crc32


def texture(path, kind, side=384):
    """Seamless, multiscale mineral aggregate or meadow albedo. No asset downloads."""
    rng = Random(318)
    road = kind == 'asphalt'
    base = (85, 89, 94) if road else (126, 151, 82)
    fields = []
    for n, gain in [(6, 11), (24, 13), (96, 21), (192, 14)]:
        fields.append((n, [rng.uniform(-gain, gain) for _ in range(n*n)]))

    def layer(x, y, n, values):
        u, v = x*n/side, y*n/side
        i, j = int(u), int(v)
        a, b = u-i, v-j
        ip, jp = (i+1) % n, (j+1) % n
        return ((values[j*n+i]*(1-a)+values[j*n+ip]*a)*(1-b)
                + (values[jp*n+i]*(1-a)+values[jp*n+ip]*a)*b)

    def chunk(name, data):
        return pack('>I',len(data))+name+data+pack('>I',crc32(name+data))

    raw = bytearray()
    for y in range(side):
        raw.append(0)
        for x in range(side):
            value = sum(layer(x,y,n,field) for n,field in fields) + rng.uniform(-13,13)
            for ch in base:
                raw.append(min(255,max(0,int(ch+value))))
    path.write_bytes(b'\x89PNG\r\n\x1a\n'
                     + chunk(b'IHDR',pack('>IIBBBBB',side,side,8,2,0,0,0))
                     + chunk(b'IDAT',compress(raw)) + chunk(b'IEND',b''))


def obj(path, faces, material=None, uv_scale=0):
    """Export flat normals, shared vertices and world-aligned planar UVs."""
    vertex = {}
    normals = {}
    triangles = []
    for polygon in faces:
        for i in range(1,len(polygon)-1):
            tri = (polygon[0],polygon[i],polygon[i+1])
            ax,ay,az = (b-a for a,b in zip(tri[0],tri[1]))
            bx,by,bz = (b-a for a,b in zip(tri[0],tri[2]))
            normal = (ay*bz-az*by,az*bx-ax*bz,ax*by-ay*bx)
            length = hypot(*normal)
            if length<1e-9:
                continue
            n = normals.setdefault(tuple(round(c/length,5) for c in normal),len(normals)+1)
            ids = [vertex.setdefault(p,len(vertex)+1) for p in tri]
            triangles.append((ids,n))
    with path.open('w') as stream:
        if material:
            stream.write('mtllib valley.mtl\n')
        stream.write('o shape'+path.stem+'\n')
        for p in vertex:
            stream.write('v %.5f %.5f %.5f\n'%p)
        if uv_scale:
            for x,y,_ in vertex:
                stream.write('vt %.5f %.5f\n'%(x/uv_scale,y/uv_scale))
        for normal in normals:
            stream.write('vn %.5f %.5f %.5f\n'%normal)
        if material:
            stream.write('usemtl m'+material+'\n')
        for ids,n in triangles:
            stream.write('f '+' '.join(f'{v}/{v if uv_scale else ""}/{n}' for v in ids)+'\n')


def automotive(meshes):
    """Loft transverse sections of a five-door wagon with inset greenhouse."""
    def loft(name, stations):
        rings = []
        for x,w,lo,hi in stations:
            lip = min(.09,(hi-lo)*.35)
            rings.append([(x,-w+.075,lo), (x,w-.075,lo), (x,w,lo+lip),
                          (x,w,hi-lip), (x,w-.075,hi), (x,-w+.075,hi),
                          (x,-w,hi-lip), (x,-w,lo+lip)])
        faces = [list(reversed(rings[0])),rings[-1]]
        for a,b in zip(rings,rings[1:]):
            for i in range(len(a)):
                faces.append((a[i-1],a[i],b[i],b[i-1]))
        obj(meshes/(name+'.obj'),faces)

    loft('coachwork',[(-.79,.73,.36,.79),(-.66,.85,.28,.91),
                       (-.28,.865,.27,.95),(1.78,.865,.27,.90),
                       (2.42,.84,.28,.88),(3.14,.80,.30,.78),
                       (3.35,.70,.36,.73)])
    loft('windows',[(-.57,.73,.82,.90),(-.32,.74,.83,1.24),
                    (-.10,.735,.84,1.38),(1.47,.725,.82,1.38),
                    (1.76,.735,.82,1.29),(2.39,.75,.80,.87)])
    loft('canopy',[(-.26,.70,1.30,1.34),(.05,.72,1.34,1.425),
                   (1.42,.70,1.34,1.405),(1.72,.66,1.29,1.34)])
    # Both wheel sides share the same low-poly alloy insert. Wheel links
    # rotate around local Z, so the spoke mesh spins with the physics joint.
    faces = []
    for side in [-1,1]:
        def p(i,r,z):
            return (r*cos(i*pi/16),r*sin(i*pi/16),z*side)
        for i in range(32):
            j = i+side
            faces.extend([(p(i,.18,.109),p(i,.215,.109),p(j,.215,.109),p(j,.18,.109)),
                          (p(i,.215,.109),p(i,.215,.091),p(j,.215,.091),p(j,.215,.109)),
                          ((0,0,.116*side),p(i,.069,.116),p(j,.069,.116))])
            if i%4==0:
                faces.append((p(i,.065,.116),p(i+.1,.19,.109),
                              p(i+.1+side*.8,.19,.109),p(i+side*2.4,.065,.116)))
    obj(meshes/'alloy.obj',faces)
