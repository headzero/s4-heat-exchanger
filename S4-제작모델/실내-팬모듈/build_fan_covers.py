# /// script
# dependencies = ["manifold3d", "numpy", "trimesh", "networkx"]
# ///
"""Indoor, serviceable eccentric fan cassette. All local dimensions are mm.

Local X runs away from the core, Y is across the other fan axis and Z points
from the original plenum mounting face toward the room. Part coordinates in
the assembly manifest already account for the print orientations.
"""
import json
from math import cos, pi
from pathlib import Path

import manifold3d as md
import numpy as np
import trimesh

ROOT = Path(__file__).resolve().parent
ROTOR = (70., 0.)
BASE_HOLES = [(60 + x, y) for x in (-52.5, 52.5) for y in (-52.5, 52.5)]
FAN_HOLES = [(70 + x, y) for x in (-52.5, 52.5) for y in (-52.5, 52.5)]
COVER_HOLES = [(x, y) for x in (29., 111.) for y in (-71.5, 71.5)]
SLOTS = [6.4 * (i - 8.5) for i in range(18)]


def box(x0, x1, y0, y1, z0, z1):
    return md.Manifold.cube((x1-x0, y1-y0, z1-z0)).translate((x0, y0, z0))


def bore(x, y, z0, z1, radius, sides=64):
    return md.Manifold.cylinder(z1-z0, radius, circular_segments=sides).translate((x, y, z0))


def add(solids):
    return md.Manifold.batch_boolean(solids, md.OpType.Add)


def cut(body, voids):
    return md.Manifold.batch_boolean([body, *voids], md.OpType.Subtract)


def captive_nut(x, y, top):
    return bore(x, y, -0.02, top, 7.35/(2*cos(pi/6)), 6)


def carrier():
    pads = []
    for x, y in COVER_HOLES:
        near, far = sorted((np.sign(y)*63, y+np.sign(y)*5.5))
        pads.append(box(x-8, x+8, near, far, 0, 10))
    body = add([box(0.6, 135, -65, 65, 0, 10), *pads])
    # The original 112 mm mouth moves 10 mm laterally over 10 mm of depth.
    # Extruding a circle then shearing preserves circular, constant-area sections.
    throat = bore(60, 0, -0.02, 10.02, 56, 192).transform(
        [[1, 0, 1, 0], [0, 1, 0, 0], [0, 0, 1, 0]])
    cuts = [throat]
    for x, y in BASE_HOLES:
        cuts.extend([bore(x, y, -0.02, 10.02, 2.25), bore(x, y, 5.0, 10.02, 4.0)])
    for x, y in FAN_HOLES + COVER_HOLES:
        cuts.extend([bore(x, y, -0.02, 10.02, 2.25), captive_nut(x, y, 7.5)])
    return cut(body, cuts)


def hood():
    # Closed face, core-facing side and 2.6 mm walls. The front face is the bed face.
    shell = box(5, 135, -65, 65, 10, 84) - box(7.6, 132.4, -62.4, 62.4, 9.98, 81.4)
    ears = []
    for x,y in COVER_HOLES:
        side = 1 if y > 0 else -1
        # 45-degree outer supports telescope down onto each screw-bearing ear.
        outline = [(64,10), (77,10), (77,14), (64,27)]
        ears.append(md.Manifold.hull_points([(xi,side*yi,zi) for xi in (x-8,x+8)
                                             for yi,zi in outline]))
    shell = add([shell, *ears])
    cuts = []
    for o in SLOTS:
        cuts.append(box(70+o-2.5,70+o+2.5,-65.1,-62.3,41,81))
        cuts.append(box(70+o-2.5,70+o+2.5,62.3,65.1,41,81))
        cuts.append(box(132.3,135.1,o-2.5,o+2.5,41,81))
    for x,y in COVER_HOLES:
        cuts.extend([bore(x,y,9.98,28,2.25), bore(x,y,14,28,5.05)])
    # This open-ended notch takes the bare leads sideways as the hood is fitted;
    # no need to feed either of the factory-crimped connectors through a small hole.
    cuts.append(box(115.5,122.5,62.3,65.1,9.98,36))
    return cut(shell,cuts)


def reference_fan():
    return cut(box(10,130,-60,60,10,35),
               [bore(*ROTOR,9.98,35.02,55.0,160),
                *[bore(x,y,9.98,35.02,2.25) for x,y in FAN_HOLES]])


def export_print(solid, filename, flip=False):
    assert solid.status()==md.Error.NoError and len(solid.decompose())==1, filename
    raw=solid.to_mesh()
    mesh=trimesh.Trimesh(raw.vert_properties[:,:3],raw.tri_verts)
    assert mesh.is_volume
    transform=np.diag([1.,-1.,-1.,1.]) if flip else np.eye(4)
    mesh.apply_transform(transform)
    dt=-mesh.bounds[0]
    mesh.apply_translation(dt)
    transform[:3,3]=dt
    mesh.export(ROOT/filename)
    return np.linalg.inv(transform)


def read_local(filename, placement):
    mesh=trimesh.load_mesh(ROOT/filename)
    mesh.apply_transform(placement)
    assert mesh.is_volume
    return md.Manifold(md.Mesh(mesh.vertices.astype(np.float32), mesh.faces.astype(np.uint32)))


def check_prints(car, cover, fan):
    for a,b in [(car,cover),(fan,cover),(car,fan)]:
        assert abs((a ^ b).volume()) < 0.001
    for z in (0.01,5,9.98):
        for angle in np.linspace(0,2*pi,24,endpoint=False):
            x=60+z+55.5*np.cos(angle)
            y=55.5*np.sin(angle)
            assert (car ^ bore(x,y,z,z+.005,.05)).volume()<1e-5
    for o in SLOTS:
        for window in [box(70+o-2.49,70+o+2.49,-65.01,-62.39,41.01,80.99),
                       box(70+o-2.49,70+o+2.49,62.39,65.01,41.01,80.99),
                       box(132.39,135.01,o-2.49,o+2.49,41.01,80.99)]:
            assert abs((cover ^ window).volume())<0.001
    for x,y in BASE_HOLES + FAN_HOLES + COVER_HOLES:
        assert abs((car ^ bore(x,y,-.01,10.01,2.02)).volume())<0.001
    for x,y in COVER_HOLES:
        assert abs((cover ^ bore(x,y,10.01,14.01,2.02)).volume())<0.001
        assert abs((cover ^ bore(x,y,14.01,84.1,4.6)).volume())<0.001
    for x,y in FAN_HOLES:
        assert abs((cover ^ bore(x,y,34.99,40.01,4.6)).volume())<0.001
        assert abs((fan ^ bore(x,y,9.99,35.01,2.02)).volume())<0.001


def main():
    names=['fan-carrier.stl','fan-hood.stl','reference/fan-120x25.stl']
    (ROOT/'reference').mkdir(exist_ok=True)
    poses=[export_print(carrier(),names[0]),export_print(hood(),names[1],flip=True),
           export_print(reference_fan(),names[2])]
    check_prints(*[read_local(name,pose) for name,pose in zip(names,poses)])
    instances=[]
    hardware=[]
    for stream,origin,sign in [('supply',(228,134.96,84),1),('exhaust',(228,262,84),-1)]:
        world=np.eye(4)
        world[:3,:3]=[[1,0,0],[0,0,-sign],[0,sign,0]]
        world[:3,3]=origin
        for name,pose in zip(names,poses):
            instances.append(dict(file=name,group=f'indoor {stream} {Path(name).stem}',
                                  transform=(world@pose).tolist()))
        # Offsets are measured from the original mounting face. All screw
        # shanks and washers run from the room towards the plenum.
        inward = np.diag([1., -1., -1., 1.])
        for holes, bearings in [
            (BASE_HOLES, [('M4x16', 5.), ('M4-washer', -3.2), ('M4-nut', -4.)]),
            (FAN_HOLES, [('M4x35', 35.8), ('M4-washer', 35.8), ('M4-nut', 7.5)]),
            (COVER_HOLES, [('M4x12', 14.8), ('M4-washer', 14.8), ('M4-nut', 7.5)]),
        ]:
            for x,y in holes:
                for kind,z in bearings:
                    local=inward.copy()
                    local[:3,3]=(x,y,z)
                    hardware.append(dict(kind=kind, transform=(world@local).tolist()))
    (ROOT/'fan-module-placements.json').write_text(
        json.dumps({'units':'mm','instances':instances,'hardware':hardware},indent=2)+'\n')
    print('2 carriers, 2 hoods, 2 bought fan envelopes; all mesh/section checks passed')
    area=3*len(SLOTS)*5*40
    print(f'Vent clear area {area} mm²; plenum throat {pi*56**2:.1f} mm²')


if __name__=='__main__':
    main()
