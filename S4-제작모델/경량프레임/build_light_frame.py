# /// script
# requires-python = ">=3.10"
# dependencies = ["manifold3d>=3.2", "numpy", "shapely>=2", "trimesh>=4"]
# ///
"""Remove vertical windows only in dry stock; dimensions and STL units are mm."""
import json
from pathlib import Path
import sys

from shapely.geometry import Point, box
from shapely.ops import unary_union

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
sys.path.insert(0, str(ROOT / 'src'))
import frames as core
import pla_frames as pla

BASELINE = ROOT / '공용프레임/stl/frame_common_pla04.stl'
OUT = HERE / 'stl/frame_light_pla04.stl'
LAND = 1.8
CORNER_RADIUS = 1.2


def relief_windows(old):
    # At mid-height only the solid frame, ports, ribs and vane walls remain.
    # Erosion eliminates narrow members and reserves a land on *both* the
    # airway side and the outside edge. No window can enter the channel.
    stock = pla.xy_section(old, 2.0)
    safe = stock.buffer(-LAND, quad_segs=12)
    keep = [Point(x,y).buffer(3.7) for x,y in core.KEYS['even']]
    keep += [Point(x,y).buffer(3.5) for x,y in core.RODS]
    # Keep the entire seating strip for the front gasket on each end.
    keep += [box(-8.1,-3.3,0,core.lane+3.3),
             box(220,220-core.lane-3.3,228.1,223.3)]
    # Preserve the compression shoe lands and tie the long outer rails down
    # at intervals; support ties reach only into the dry stock.
    for x in core.JACK_X:
        for cx,cy in [(x,5), (220-x,215)]:
            keep.append(Point(cx,cy).buffer(8.3))
    for x in (54,110,166):
        keep += [box(x-1.2,-8,x+1.2,1),box(x-1.2,219,x+1.2,228)]
    for y in (51,110,169):
        keep += [box(-8,y-1.2,45,y+1.2),box(175,y-1.2,228,y+1.2)]
    possible = safe.difference(unary_union(keep))
    # Rounded window ends; reject isolated pinpricks that add travel moves.
    possible = possible.buffer(-CORNER_RADIUS,quad_segs=8).buffer(CORNER_RADIUS,quad_segs=8)
    return unary_union([p for p in possible.geoms if p.area >= 18])


def verify(old, new, windows):
    removed = old-new
    assert abs((new-old).volume()) < .01
    assert abs(removed.volume() - core.PITCH*windows.area) < .03
    assert len(new.decompose()) == 1
    for z in (.001,.399,.401,.599,.601,1.049,1.051,2,3.499,3.501,4.199):
        before = pla.xy_section(old,z)
        after = pla.xy_section(new,z)
        assert before.difference(windows).symmetric_difference(after).area < .04
        # Every relief is a distinct island of void inside old dry material.
    assert windows.buffer(LAND-.01).difference(pla.xy_section(old,2)).area < .03
    # Confirm the air domains themselves through the full ranges of heights.
    # The baseline air and all new reliefs must be disjoint with a solid land.
    airbox = box(-7.99,0,227.99,220)
    for z in (.5,1.5,3.49,4.19):
        old_air = airbox.difference(pla.xy_section(old,z))
        new_air = airbox.difference(pla.xy_section(new,z))
        for region in getattr(old_air,'geoms',[old_air]):
            if region.area < .01:
                continue
            joined = next(piece for piece in getattr(new_air,'geoms',[new_air])
                          if piece.covers(region.representative_point()))
            assert joined.symmetric_difference(region).area < .02
    base = pla.read_stl(ROOT/'stl/base.stl').translate((0,0,-core.BASE_HEIGHT))
    lid = pla.read_stl(ROOT/'stl/lid.stl')
    key_holes = core.disks(core.KEYS['even'],1.401)
    for lower,upper,h in [(base,new,0),(new,new,core.PITCH),(old,new,core.PITCH),
                          (new,old,core.PITCH),(new,lid,core.PITCH)]:
        assert abs((lower ^ upper.translate((0,0,h))).volume()) < .01
        # All original load-bearing walls outside the deliberately open windows
        # contact the next frame or lid. The base's rail is checked similarly.
        contact = pla.xy_section(lower,h-.001).difference(windows.union(key_holes))
        assert contact.difference(pla.xy_section(upper,.001)).area < .04



def check_stacked_air(old,new,windows):
    # Cap the ports at the outer cut faces to label closed fluid volumes.
    # Include the legacy base's 0.2 mm foil seat under tray 1. That recess
    # may join dry windows behind the plate, but must not access a flow port.
    base = pla.read_stl(ROOT/'stl/base.stl').translate((0,0,-core.BASE_HEIGHT))
    lid = pla.read_stl(ROOT/'stl/lid.stl').translate((0,0,2*core.PITCH))
    envelope = core.block(-7.99,-7.99,-.5,227.99,227.99,2*core.PITCH+.5)
    test_windows = []
    for w in windows.geoms:
        x,y = w.representative_point().coords[0]
        test_windows.append((x,y))
    for bottom,top in [(old,new),(new,old),(new,new)]:
        # Exported pitch 4.2 is float32; snap the vertical seating planes
        # within 1 micron so numerical slits cannot connect fluid domains.
        inner = envelope - (base + bottom + top.translate((0,0,core.PITCH-.000001)) +
                             lid.translate((0,0,-.000002)))
        components = [p for p in inner.decompose() if p.volume() > .01]
        channel_ids = []
        for i in (0,1):
            z = i*core.PITCH+2
            left = core.block(-7.9,6,z,-7.5,7,z+.2)
            right = core.block(227.5,182,z,227.9,183,z+.2)
            ids = [j for j,part in enumerate(components) if (part^left).volume()>.05]
            assert len(ids) == 1
            channel = components[ids[0]]
            assert (channel^right).volume() > .05
            for x,y in test_windows:
                probe = core.block(x-.025,y-.025,z-.025,x+.025,y+.025,z+.025)
                assert (channel^probe).volume() < .00001
            channel_ids.extend(ids)
        assert len(set(channel_ids)) == 2


def main():
    original = pla.read_stl(BASELINE)
    windows = relief_windows(original)
    part = original - core.slab(windows,-.01,core.PITCH+.01)
    OUT.parent.mkdir(exist_ok=True, parents=True)
    pla.write_stl(OUT,part)
    part = pla.read_stl(OUT)
    verify(original,part,windows)
    check_stacked_air(original,part,windows)
    print(json.dumps({'window_count':len(windows.geoms),'relief_mm2':round(windows.area,1),
          'old_cm3':round(original.volume()/1000,3),'new_cm3':round(part.volume()/1000,3),
          'volume_saving_percent':round(100*(1-part.volume()/original.volume()),2)}, indent=2))


if __name__ == '__main__':
    main()
