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
from shapely.geometry import LineString, Point, box, Polygon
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
BASE_HEIGHT = 19.2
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
        # Locating posts are clearance-fit. The two side jackets clamp the stack.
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


# Global datums for the removable jackets. The opposite jacket is an exact
# 180-degree rotation around the centre of the foil. Each is printed on its
# exterior Y face; the long load-bearing uprights lie in the build plane.
MIRROR_SIDE = np.array([[-1,0,0,220],[0,-1,0,220],[0,0,1,0]],dtype=float)
JACKET_TO_BED = np.array([[1,0,0,8],[0,0,-1,186.5],[0,1,0,15]],dtype=float)
JACK_X = (32.,188.)
LOCK_X = (64.,156.)
PORT_Y = (8.,35.04)
TONGUE_X = [c+d for c in (28,110,192) for d in (-7.5,7.5)]


def block(x1,y1,z1,x2,y2,z2):
    return mf.Manifold.cube((x2-x1,y2-y1,z2-z1)).translate((x1,y1,z1))


def axis_prism(axis,profile,a,b):
    """Extrude a 2D profile in axis-normal coordinates: XY, XZ or YZ."""
    piece=slab(profile,a,b)
    if axis=="x":
        return piece.transform([[0,0,1,0],[1,0,0,0],[0,1,0,0]])
    if axis=="y":
        # A Y-directed prism has planar X,Z coordinates. Manifold adjusts
        # winding for this handedness-changing matrix.
        return piece.transform([[1,0,0,0],[0,0,1,0],[0,1,0,0]])
    return piece


def bore(axis,a,b,p,q,r=2.3):
    return axis_prism(axis,Point(p,q).buffer(r,quad_segs=16),a,b)


def nut_slot(axis,a,b,p,q,entry):
    """Side-insert 7 AF M4 nut; p is normal to a pair of flats.
    The open feed track terminates at the hex pocket's far corner.
    """
    half=3.72
    R=half*2/math.sqrt(3)
    hexagon=Polygon([(p,q-R),(p+half,q-R/2),(p+half,q+R/2),
                     (p,q+R),(p-half,q+R/2),(p-half,q-R/2)])
    track=box(p-half,min(entry,q),p+half,max(entry,q))
    return axis_prism(axis,hexagon.union(track),a,b)


def mirrored(shape):
    return shape + shape.transform(MIRROR_SIDE)


def end_receivers(z,entry):
    # Left end face at X=-8. Nut's loaded face X=-3.2 (4.8 mm setback);
    # axial slot play toward the unloaded side. Shaft can protrude beyond nut.
    bits=[]
    for y in PORT_Y:
        bits.append(bore("x",-8.2,5.0,y,z))
        bits.append(nut_slot("x",-3.2,.35,y,z,entry))
    return mf.Manifold.batch_boolean(bits,mf.OpType.Add)


def shoe():
    pad=mf.Manifold.cylinder(2.9,8,8,circular_segments=72)
    return pad - bore("z",2.3,3.1,0,0,2.4)


def covers():
    # Print a single broad-footed base. Its skins/infill are supplied by the
    # slicer. All bottom nut loading tracks open on the bed side deliberately.
    base=slab(OUTLINE,-BASE_HEIGHT,-FOIL) + slab(OUTLINE.difference(POCKET),-FOIL,0)
    base=stacked_keys(base,None,'even',-BASE_HEIGHT,0)
    cuts=end_receivers(-12,-20)
    for x in TONGUE_X:
        # Upper bearing land at Z=-8, with insertion play below the tongue.
        cuts=cuts+block(x-5.3,-8.2,-14.35,x+5.3,9.4,-8.)
    for x in LOCK_X:
        cuts=cuts+bore('y',-8.2,3.0,x,-10)
        cuts=cuts+nut_slot('y',-4.5,-.95,x,-10,-20)
    base=base-mirrored(cuts)

    lid=stacked_keys(slab(OUTLINE,0,LID_HEIGHT),'even',None,0,LID_HEIGHT)
    pad_seats=slab(disks([(x,5.) for x in JACK_X],8.3),LID_HEIGHT-.5,LID_HEIGHT+.1)
    lid=lid-mirrored(pad_seats)
    return base.translate((0,0,BASE_HEIGHT)),lid


def jacket():
    # Two side rails carry the lock screws and the keyed lower hooks.
    pieces=[block(-8,-15,-16.5,228,-8.35,-3.8),
            block(-8,-15,174.8,228,-8.35,186.5)]
    for x in JACK_X:
        pieces += [block(x-10,-15,-4.1,x+10,-8.35,175.1),
                   block(x-10,-15,176,x+10,15,186.5)]
    for x in LOCK_X:
        pieces.append(block(x-7,-15,-16.5,x+7,-8.,-3.8))
    for x in TONGUE_X:
        pieces.append(block(x-5,-9,-14.,x+5,9.,-8.))
    # The upper port connection pulls on this one-piece cantilever. Its face
    # U=0 is flush with the base face, independent of jack adjustment.
    pieces.append(block(-8,-15,173.5,8,42.5,186.5))
    solid=mf.Manifold.batch_boolean(pieces,mf.OpType.Add)
    cuts=end_receivers(180,187)
    for x in LOCK_X:
        cuts=cuts+bore('y',-15.2,-7.8,x,-10.)
    for x in JACK_X:
        cuts=cuts+bore('z',175.8,186.7,x,5.)
        cuts=cuts+nut_slot('z',179.25,182.8,x,5.,-16)
    return solid-cuts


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
    export('side_jacket',jacket().transform(JACKET_TO_BED))
    export('pressure_shoe',shoe())
    instances = []

    def place(name,transform):
        instances.append(dict(file=f"stl/{name}.stl", transform=transform.tolist(), group=name))

    def translation(dx=0,dy=0,dz=0):
        T=np.eye(4)
        T[:3,3]=dx,dy,dz
        return T

    place('base',translation(dz=-BASE_HEIGHT))
    for i in range(40):
        place('frame_'+('odd' if i%2==0 else 'even'),translation(dz=round(i*PITCH,2)))
    place('lid',translation(dz=40*PITCH))
    bed_to_assembly=np.linalg.inv(np.vstack([JACKET_TO_BED,[0,0,0,1]]))
    other_side=np.vstack([MIRROR_SIDE,[0,0,0,1]])
    for T in (np.eye(4),other_side):
        place('side_jacket',T@bed_to_assembly)
        for x in JACK_X:
            place('pressure_shoe',T@translation(x,5.,170.7))
    (OUT.parent/'frames_assembly.json').write_text(json.dumps(instances,indent=2)+'\n')
