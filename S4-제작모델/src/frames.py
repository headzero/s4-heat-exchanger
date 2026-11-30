# /// script
# requires-python = ">=3.10"
# dependencies = ["manifold3d>=3.2", "numpy", "shapely>=2", "trimesh>=4"]
# ///
"""Generate a four-turn spacer and end plates. Dimensions in millimetres.
Run with "uv run src/frames.py" from the model directory.
"""
from pathlib import Path
import math
import json

import manifold3d as mf
import numpy as np
from shapely.geometry import LineString, Point, box
from shapely.geometry.polygon import orient
from shapely.ops import unary_union
import trimesh

OUT = Path(__file__).resolve().parents[1] / "stl"
CORE = 220.0
PAD = 8.0
DIVIDER = 1.2
TURNS = 4
GAP = 4.0
FOIL = 0.2
PITCH = GAP + FOIL
SHEET = 228.0
PLAY = 0.3  # clearance per edge
BASE_HEIGHT = 3.2
LID_HEIGHT = 3.2
OUTLINE = box(-PAD, -PAD, CORE + PAD, CORE + PAD)
s = (CORE - SHEET)/2 - PLAY
POCKET = box(s, s, CORE-s, CORE-s)
lane = (CORE - TURNS * DIVIDER) / (TURNS + 1)
turn_radius = (lane + DIVIDER) / 2
bank = turn_radius + lane / 2
RODS = [(x, y) for x in (-5.75, 225.75) for y in (-5.75, 225.75)]
# Staggered XY positions prevent two successive spacers of the same parity
# from seating. Each key lies away from the foil perimeter.
KEYS = {'odd': [(52,-6.1), (149,226.1)], 'even': [(70,-6.1),(167,226.1)]}
NEXT = {'odd':'even', 'even':'odd'}


def slab(region, bottom, top):
    """Extrude a Shapely polygon or multipolygon with holes."""
    shapes = [region] if region.geom_type == 'Polygon' else region.geoms
    contours = []
    for poly in shapes:
        p = orient(poly, sign=1.0)
        contours.append(np.array(p.exterior.coords[:-1]))
        contours.extend(np.array(h.coords[:-1]) for h in p.interiors)
    return mf.CrossSection(contours).extrude(top-bottom).translate((0,0,bottom))


def disks(points, radius):
    return unary_union([Point(x,y).buffer(radius, quad_segs=18) for x,y in points])


def semicircle(x, y, right):
    # Arc starts at the smaller Y coordinate, finishes at the larger.
    direction = 1 if right else -1
    return [(x + direction*turn_radius*math.sin(theta), y-turn_radius*math.cos(theta))
            for theta in np.linspace(0, math.pi, 101)]


def serpentine():
    y = lane/2
    path = [(-PAD-2, y)]
    vanes, tabs = [], []
    for i in range(TURNS):
        right = i % 2 == 0
        x = CORE-bank if right else bank
        yc = y+turn_radius
        arc = semicircle(x, yc, right)
        path.extend(arc)
        vanes.append(LineString(arc).buffer(.5, quad_segs=8))
        # Two low radial anchors join each vane to the curved outer wall.
        # These print directly on the bed and leave 3.6 mm above each anchor.
        for theta in (math.pi/3, 2*math.pi/3):
            dx = (1 if right else -1)*math.sin(theta)
            dy = -math.cos(theta)
            a = (x+dx*(turn_radius-0.1), yc+dy*(turn_radius-0.1))
            b = (x+dx*(bank+0.5), yc+dy*(bank+0.5))
            tabs.append(LineString([a,b]).buffer(.85, quad_segs=8))
        y += lane+DIVIDER
    path.append((CORE+PAD+2,y))
    channel = LineString(path).buffer(lane/2, cap_style='flat', join_style='round', quad_segs=22)
    return OUTLINE.difference(channel).union(unary_union(vanes)), unary_union(tabs)


def stacked_keys(solid, incoming, outgoing, bottom, top):
    solid = solid - slab(disks(RODS,1.2), bottom-.1,top+1.2)
    if incoming:
        solid = solid - slab(disks(KEYS[incoming],1.4),bottom-.1,bottom+1.05)
    if outgoing:
        # Locating posts are clearance-fit, held by the axial tie rods.
        for x,y in KEYS[outgoing]:
            stem = mf.Manifold.cylinder(.55,1.0,1.0,circular_segments=36).translate((x,y,top))
            lead = mf.Manifold.cylinder(.25,1.0,.78,circular_segments=36).translate((x,y,top+.55))
            solid = solid + stem + lead
    return solid


def frame(parity):
    walls, tabs = serpentine()
    solid = slab(walls,0,GAP) + slab(tabs,0,.4)
    # The upper rim captures the 228 mm square foil. The two ledges underneath
    # the edge of each foil support a continuous sealed lap to the comb header.
    solid = solid + slab(OUTLINE.difference(POCKET),GAP,PITCH)
    for left in (True,False):
        y = 0 if left else CORE-lane
        a,b = (-PAD,-2) if left else (CORE+2,CORE+PAD)
        lip = box(a,y-.25,b,y+lane+.25)
        solid = solid + slab(lip,0,.5) + slab(lip,3.5,GAP)
        # Two narrow columns at each port reduce the 43 mm roof bridge into
        # three spans of approximately 14 mm. Specify bridge lines across Y.
        for fraction in (1/3,2/3):
            cy=y+lane*fraction
            solid = solid + slab(box(a,cy-.6,b,cy+.6),0,GAP)
    # Visible side notches distinguish supply and exhaust frames under clamp.
    for x in ([110] if parity=='odd' else [107,113]):
        solid = solid - slab(Point(x,-PAD).buffer(.9, quad_segs=12),.8,2.8)
    return stacked_keys(solid,NEXT[parity],parity,0,PITCH)


def covers():
    base = slab(OUTLINE,0,BASE_HEIGHT-FOIL) + slab(OUTLINE.difference(POCKET),BASE_HEIGHT-FOIL,BASE_HEIGHT)
    return (stacked_keys(base,None,'even',0,BASE_HEIGHT),
            stacked_keys(slab(OUTLINE,0,LID_HEIGHT),'even',None,0,LID_HEIGHT))


def export(name, solid):
    assert solid.status() == mf.Error.NoError
    data = solid.to_mesh()
    mesh = trimesh.Trimesh(vertices=data.vert_properties[:,:3],faces=data.tri_verts)
    assert mesh.is_watertight and mesh.is_winding_consistent and mesh.volume>0, name
    assert len(solid.decompose()) == 1, name
    path = OUT / (name+'.stl')
    path.write_bytes(mesh.export(file_type="stl"))
    print(f"{path.name} {len(mesh.faces)} faces, {mesh.volume/1000:.2f} cm³, {mesh.bounds.tolist()}")


if __name__ == '__main__':
    OUT.mkdir(parents=True, exist_ok=True)
    for parity in ('odd','even'):
        export('frame_'+parity,frame(parity))
    base,lid=covers()
    export('base',base)
    export('lid',lid)
    instances = []
    parts = [('base',-BASE_HEIGHT)] + [
        ('frame_'+('odd' if i%2==0 else 'even'),round(i*PITCH,2)) for i in range(40)
    ] + [('lid',round(PITCH*40,2))]
    for name,z in parts:
        transform = np.eye(4)
        transform[2,3] = z
        instances.append(dict(file=f"stl/{name}.stl", transform=transform.tolist(), group=name))
    (OUT.parent/'frames_assembly.json').write_text(json.dumps(instances,indent=2)+'\n')
