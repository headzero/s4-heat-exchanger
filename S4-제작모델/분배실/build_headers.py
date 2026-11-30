"""Build the S4 comb, two detachable plenums per header and outdoor collars.

uv run --no-project --with manifold3d --with numpy --with trimesh build_headers.py
U points out of the core, V runs across its 43.04 mm port and W is stack Z.
STL coordinates are print-ready; assembly.json maps them to the assembled core.
"""
from pathlib import Path
import json
import manifold3d as md
import numpy as np
import trimesh

ROOT = Path(__file__).resolve().parent
WIDTH = 43.04
DEPTH = 120.0
PITCH = 4.2
LAYERS = 40
SIDE_WALL = 4.0
PLENUM = 38.0
Z_MIN, Z_MAX = -8.0, 176.0
CORE_V = (8.0, WIDTH-8)
CORE_W = (-12.0, 180.0)
SCREW_U = (22.0, 98.0)
SCREW_W = (-17.0, 185.0)
EPS = 0.02
SCREW_R = 2.3
I = np.eye(4)

def box(x0, x1, y0, y1, z0, z1):
    return md.Manifold.cube((x1-x0, y1-y0, z1-z0)).translate((x0,y0,z0))

def cylinder(axis, start, length, radius, segments=48):
    solid = md.Manifold.cylinder(length, radius, circular_segments=segments)
    if axis == 'u':
        solid = solid.rotate((0,90,0))
    elif axis == 'v':
        solid = solid.rotate((-90,0,0))
    return solid.translate(start)

def union(shapes):
    return md.Manifold.batch_boolean(shapes, md.OpType.Add)

def without(solid, holes):
    return md.Manifold.batch_boolean([solid,*holes], md.OpType.Subtract)

def flange_features():
    """Four front screw ears with 45° printable roots and a full tool path."""
    additions, cuts = [], []
    for v in CORE_V:
        for w in CORE_W:
            low = w < 0
            root = Z_MIN + .25 if low else Z_MAX - .25
            tip = w - 6 if low else w + 6
            points=[(u,dy,z) for dy in (v-6,v+6)
                    for u,z in [(0,root),(0,tip),(4,tip),(4+abs(tip-root),root)]]
            additions.append(md.Manifold.hull_points(points))
            cuts.append(cylinder('u',(-EPS,v,w),4+2*EPS,SCREW_R))
            cuts.append(cylinder('u',(4,v,w),DEPTH-4+EPS,5.15))
    return additions,cuts

def side_features(on_comb):
    """Comb nuts face inward; plenum screw heads are approached from outside.

    Each half has a 4.5 mm ear at the dry perimeter. The comb prints along -U
    and the plenum along -V, so the root slopes in different directions.
    """
    solids, cuts = [], []
    for seam, s in ([(-SIDE_WALL,1),(WIDTH+SIDE_WALL,-1)] if on_comb else [(0,1)]):
        for u in SCREW_U:
            for w in SCREW_W:
                low = w < 0
                root = Z_MIN+.25 if low else Z_MAX-.25
                tip = w-6 if low else w+6
                reach = abs(tip-root)
                if on_comb:
                    points=[(x,y,z) for y in (seam,seam+s*4.5)
                            for x,z in [(u-7,root),(u-7,tip),(u+7,tip),(u+7+reach,root)]]
                else:
                    points=[(x,y,z) for x in (u-7,u+7)
                            for y,z in [(0,root),(0,tip),(4.5,tip),(4.5+reach,root)]]
                    cuts.append(cylinder('v',(u,4.5,w),PLENUM-4.5+EPS,5.6))
                solids.append(md.Manifold.hull_points(points))
                cuts.append(cylinder('v',(u,min(seam,seam+s*4.5)-EPS,w),
                                     4.5+2*EPS,SCREW_R))
    return solids,cuts

def fan_holes(v0, v1):
    return [cylinder('v',(60+du,v0-EPS,84+dz),v1-v0+2*EPS,2.25)
            for du in (-52.5,52.5) for dz in (-52.5,52.5)]

def comb():
    main = box(0,DEPTH,-SIDE_WALL,WIDTH+SIDE_WALL,Z_MIN,Z_MAX)
    front_lugs, front_holes = flange_features()
    side_lugs, side_holes = side_features(on_comb=True)
    bores = front_holes+side_holes
    for i in range(LAYERS):
        bottom = i*PITCH+.5
        top = i*PITCH+3.5
        # Slot opens to core, with the far U wall closed. The outlet branch
        # starts 4 mm back so both gasket lands run continuously along its sides.
        bores.append(box(-EPS,DEPTH-3,0,WIDTH,bottom,top))
        a,b = (-SIDE_WALL-EPS,1) if i%2==0 else (WIDTH-1,WIDTH+SIDE_WALL+EPS)
        bores.append(box(4,DEPTH-3,a,b,bottom,top))
    return without(union([main,*front_lugs,*side_lugs]),bores)

def plenum():
    """Local V=0 is the comb connection and V=38 is the fan mounting face."""
    body = box(0,DEPTH,0,PLENUM,Z_MIN,Z_MAX)
    side_lugs, side_holes = side_features(on_comb=False)
    body = union([body,*side_lugs])
    hollow = box(2.8,DEPTH-2.8,-EPS,PLENUM-3.2,-1.0,169.0)
    throat = cylinder('v',(60,PLENUM-4,84),5,56,128)
    return without(body,[hollow,throat,*fan_holes(PLENUM-4,PLENUM),
                          *side_holes])

def collar():
    """Outdoor OD 100 / ID 96 mm male hose spigot, adds 24 mm behind face."""
    flange = box(0,120,PLENUM,PLENUM+4,24,144)
    spigot = cylinder('v',(60,PLENUM+3,84),21,50,128)
    throat = cylinder('v',(60,PLENUM-EPS,84),24+2*EPS,48,128)
    return without(union([flange,spigot]),[throat,*fan_holes(PLENUM,PLENUM+4)])

def trans(x=0,y=0,z=0):
    out=I.copy()
    out[:3,3]=[x,y,z]
    return out

def rotate_z_180():
    return np.diag([-1.,-1.,1.,1.])

def matrix(rot):
    out=I.copy()
    out[:3,:3]=rot
    return out

def export(tag, shape, rotation):
    assert shape.status()==md.Error.NoError and len(shape.decompose())==1,tag
    raw=shape.to_mesh()
    mesh=trimesh.Trimesh(raw.vert_properties[:,:3], raw.tri_verts, process=True)
    assert mesh.is_watertight and mesh.is_winding_consistent and mesh.volume>0, tag
    mesh.apply_transform(rotation)
    to_print=trans(*(-mesh.bounds[0]))@rotation
    mesh.apply_translation(-mesh.bounds[0])
    assert np.max(mesh.extents)<=240.01,tag
    mesh.export(ROOT/f'{tag}.stl')
    return np.linalg.inv(to_print)

def main():
    # Comb prints on its solid closed U=120 rear wall: pitch and 1.2mm teeth
    # lie in XY, no 43 mm horizontal bridges. Plenum prints fan face down.
    reverse_u=matrix([[0,1,0],[0,0,-1],[-1,0,0]])
    reverse_v=matrix([[1,0,0],[0,0,1],[0,-1,0]])
    plus_v=matrix([[-1,0,0],[0,0,1],[0,1,0]])
    meshes={'comb':export('comb',comb(),reverse_u),
            'side-plenum':export('side-plenum',plenum(),reverse_v),
            'outdoor-100mm-collar':export('outdoor-100mm-collar',collar(),plus_v)}
    instances=[]
    for location,world in [('indoor',trans(228,176.96)),
                           ('outdoor',trans(-8,WIDTH)@rotate_z_180())]:
        def add(key,local,group):
            assembled=world@local@meshes[key]
            instances.append(dict(file=key+'.stl',transform=assembled.tolist(),
                                  group=group))
        add('comb',I,location+' comb')
        # Rotate about the center of the symmetrical side box so both air faces
        # can be produced from one STL (rotation, no mirrored mesh necessary).
        for stream,attach in [('supply',trans(120,-SIDE_WALL)@rotate_z_180()),
                              ('exhaust',trans(0,WIDTH+SIDE_WALL))]:
            add('side-plenum',attach,location+' '+stream+' plenum')
            if location=='outdoor':
                add('outdoor-100mm-collar',attach,location+' '+stream+' collar')
    (ROOT/'assembly.json').write_text(json.dumps({'units':'mm','instances':instances},indent=2)+'\n')

    # 1:1 cut contours in millimeters. An intact web seals every layer.
    gasket_w, gasket_h = WIDTH+6.4, 173
    drawing = [f'<svg xmlns="http://www.w3.org/2000/svg" width="{gasket_w}mm" height="{gasket_h}mm" viewBox="0 0 {gasket_w} {gasket_h}">',
               '<title>Core comb face gasket, bottom edge W=-2.5 mm</title>',
               '<g fill="none" stroke="black" stroke-width=".02">',
               f'<rect width="{gasket_w}" height="{gasket_h}"/>']
    for i in range(LAYERS):
        # SVG downward axis; keep the highest slot at the top.
        top = gasket_h-(2.5+i*PITCH+3.4)
        drawing.append(f'<rect x="3.3" y="{top:.3f}" width="{WIDTH-.2}" height="2.8"/>')
    drawing.extend(['</g>','</svg>'])
    (ROOT/'comb-face-gasket.svg').write_text('\n'.join(drawing)+'\n')

if __name__=='__main__':
    main()
