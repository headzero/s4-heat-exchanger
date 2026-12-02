# /// script
# requires-python = ">=3.10"
# dependencies = ["manifold3d>=3.2", "numpy", "shapely>=2", "trimesh>=4"]
# ///
"""Generate and check the PLA membrane variant; preserve the original foil-frame STLs.

Run uv run src/pla_frames.py from the model directory. All dimensions are mm.
The complete membrane prints directly onto the bed before the open channel walls.
"""
import json
from pathlib import Path

import manifold3d as mf
import numpy as np
from shapely.geometry import GeometryCollection, LineString, Polygon, box
from shapely.ops import unary_union
import trimesh

import frames as shared

ROOT = Path(__file__).resolve().parents[1]
VARIANT = ROOT / 'PLA-일체형'
OUT = VARIANT / 'stl'
FLOOR = 0.6
SUPPORT_WIDTH = 1.2
SUPPORT_END = 0.55
TAPER_LENGTH = 4.0
TURN_CLEARANCE = 5.0
PORT_ROOF = 3.5


def support(y):
    """Short symmetric splitter with printable blunt, rounded ends."""
    x0 = shared.bank + TURN_CLEARANCE
    x1 = shared.CORE - x0
    half = SUPPORT_WIDTH / 2
    nose = SUPPORT_END / 2
    # Buffer grows the narrower spine into two round ends; x0/x1 remain
    # the final extreme x coordinates. The middle remains exactly 1.2 mm.
    taper = Polygon([
        (x0+nose,y), (x0+TAPER_LENGTH,y-half+nose),
        (x1-TAPER_LENGTH,y-half+nose), (x1-nose,y),
        (x1-TAPER_LENGTH,y+half-nose), (x0+TAPER_LENGTH,y+half-nose)
    ])
    return taper.buffer(nose,quad_segs=10)


def frame(parity, *, upper_key=None):
    walls, _ = shared.serpentine()
    ribs = [support(shared.lane/2+i*(shared.lane+shared.DIVIDER)) for i in range(shared.TURNS+1)]
    all_walls = unary_union([walls,*ribs])
    solid = shared.slab(shared.OUTLINE,0,FLOOR) + shared.slab(all_walls,FLOOR,shared.PITCH)
    # Existing port lands still match the mating comb. A uniform low roof
    # replaces the former lap/groove for foil across the short port throat.
    for left in (True,False):
        y = 0 if left else shared.CORE-shared.lane
        a,b = (-shared.PAD,-2.) if left else (shared.CORE+2.,shared.CORE+shared.PAD)
        roof = box(a,y-.25,b,y+shared.lane+.25)
        solid += shared.slab(roof,PORT_ROOF,shared.PITCH)
        for f in (1/3,2/3):
            centre = y + shared.lane*f
            solid += shared.slab(box(a,centre-.6,b,centre+.6),FLOOR,PORT_ROOF)
    # Original notch convention, outside the sealed air boundary.
    for x in ([110] if parity=='odd' else [107,113]):
        notch = shared.disks([(x,-shared.PAD)],.9)
        solid -= shared.slab(notch,.8,2.8)
    return shared.stacked_keys(solid,shared.NEXT[parity],upper_key or parity,0,shared.PITCH)


def write_stl(path,solid):
    assert solid.status() == mf.Error.NoError and len(solid.decompose()) == 1
    data = solid.to_mesh()
    mesh = trimesh.Trimesh(data.vert_properties[:,:3], data.tri_verts)
    assert mesh.is_volume
    path.write_bytes(mesh.export(file_type='stl'))


def read_stl(path):
    mesh = trimesh.load_mesh(path)
    assert mesh.is_volume
    data = mf.Mesh(mesh.vertices.astype('float32'),mesh.faces.astype('uint32'))
    solid = mf.Manifold(data)
    assert solid.status() == mf.Error.NoError and len(solid.decompose()) == 1
    return solid


def xy_section(solid,z):
    result = GeometryCollection()
    for loop in solid.slice(z).to_polygons():
        result = result.symmetric_difference(Polygon(loop))
    return result


def check_geometry(solid):
    active = box(0,0,shared.CORE,shared.CORE)
    # Also test the entire active plate slab just inside its boundary, not
    # only a grid of rays: there must be no hidden path through the membrane.
    membrane = shared.slab(active,0,FLOOR-.00001)
    assert (membrane-solid).volume() < 1e-4
    for z in (.1,.3,.599):
        assert xy_section(solid,z).covers(active)
    for z in (.601,2.,4.199):
        section = xy_section(solid,z)
        line = LineString([(110,0),(110,220)]).difference(section)
        widths = [leg.length for leg in line.geoms]
        assert len(widths)==10 and np.allclose(widths,(shared.lane-SUPPORT_WIDTH)/2,atol=.001)
    channel = box(-7.99,0,227.99,220).difference(xy_section(solid,2))
    assert channel.geom_type=='Polygon' and channel.is_valid
    for x,lo in [(-7.99,0),(227.99,220-shared.lane)]:
        face = LineString([(x,0),(x,220)])
        for z in (.599,.601,1.2,3.499,3.501,4.199):
            open_lines = face.difference(xy_section(solid,z))
            if FLOOR<z<PORT_ROOF:
                assert len(open_lines.geoms)==3
                assert np.isclose(open_lines.length,shared.lane-2*1.2,atol=.001)
                assert all(lo-.001<=y<=lo+shared.lane+.001
                           for line in open_lines.geoms for _,y in line.coords)
            else:
                assert open_lines.is_empty


def check_joints(odd,even):
    base = read_stl(ROOT/'stl/base.stl').translate((0,0,-shared.BASE_HEIGHT))
    lid = read_stl(ROOT/'stl/lid.stl')
    for below,above,dz in [(base,odd,0),(odd,even,shared.PITCH),
                            (even,odd,shared.PITCH),(even,lid,shared.PITCH)]:
        assert abs((below ^ above.translate((0,0,dz))).volume()) < .01
    for same in (odd,even):
        assert (same ^ same.translate((0,0,shared.PITCH))).volume() > 4
    # Check area, not just intersection volume: every divider, vane and support
    # must butt against solid plastic on the immediately following tray/lid.
    for below,above,keys in [(odd,even,'odd'),(even,odd,'even'),(even,lid,'even')]:
        walls = xy_section(below,shared.PITCH-.001)
        # Two pockets intentionally accept the registration pins outside the airway.
        required_contact = walls.difference(shared.disks(shared.KEYS[keys],1.401))
        assert required_contact.difference(xy_section(above,.001)).area < .03


def placements():
    table = json.loads((ROOT/'frames_assembly.json').read_text())
    for piece in table:
        tag = piece['group']
        if tag in ('frame_odd','frame_even'):
            piece['group'] = tag+'_pla'
            piece['file'] = 'stl/'+tag+'_pla.stl'
        else:
            piece['file'] = '../'+piece['file']
        assert (VARIANT / piece['file']).is_file()
    return table


if __name__ == '__main__':
    OUT.mkdir(exist_ok=True,parents=True)
    parts = []
    for parity in ('odd','even'):
        path = OUT / f'frame_{parity}_pla.stl'
        write_stl(path,frame(parity))
        solid = read_stl(path)
        check_geometry(solid)
        parts.append(solid)
        print(f'{path.name}: {solid.num_tri()} triangles, {solid.volume()/1000:.3f} cm3')
    check_joints(*parts)
    table = placements()
    (VARIANT/'frames_assembly.json').write_text(json.dumps(table,indent=2)+'\n')
    print(f'{len(table)} placements. Active membrane, face slots, central supports and joints verified.')
