# /// script
# requires-python = ">=3.10"
# dependencies = ["manifold3d>=3.2", "numpy", "shapely>=2", "trimesh>=4"]
# ///
"""Generate 0.40 mm PLA trays with a continuous reinforced S-shaped foot, in mm.

Run uv run src/pla_rib_frames.py from the model directory. Shared bases, lids and
headers are not regenerated. The STL checks run on the re-imported deliverables.
"""
import json
from math import isclose

import numpy as np
from shapely.geometry import LineString, Point, box

import frames as core
import pla_frames as previous

VARIANT = previous.ROOT / 'PLA-리브보강'
OUT = VARIANT / 'stl'
FLOOR = 0.40
FOOT_TOP = 0.60
FOOT_WIDTH = 5.20
ACTIVE = box(0, 0, core.CORE, core.CORE)


def centerline():
    """Start under the first splitter, follow all reversals, end under the last."""
    y = core.lane / 2
    setback = core.bank + previous.TURN_CLEARANCE
    points = [(setback, y)]
    for turn in range(core.TURNS):
        right = turn % 2 == 0
        x = core.CORE-core.bank if right else core.bank
        points.extend(core.semicircle(x, y+core.turn_radius, right))
        y += core.lane + core.DIVIDER
    points.append((core.CORE-setback, y))
    return LineString(points)


def make_frame(parity, foot, *, upper_key=None):
    # Preserve the original lugs, keys, full-height central ribs, perimeter and
    # entire 8 mm-long port sill. Thin only the air-exposed active region,
    # on its upper side so every point of the underside retains bed support.
    walls, _ = core.serpentine()
    thinning = ACTIVE.difference(walls.union(foot))
    cut = core.slab(thinning, FLOOR, FOOT_TOP)
    return previous.frame(parity, upper_key=upper_key) - cut


def measure_tray(solid, foot):
    thin_solid = core.slab(ACTIVE, 0, FLOOR-1e-5)
    assert (thin_solid-solid).volume() < .0001
    for z in (.10, .30, .3999):
        assert previous.xy_section(solid, z).covers(ACTIVE)
    low = previous.xy_section(solid, .5).intersection(ACTIVE)
    high = previous.xy_section(solid, .8).intersection(ACTIVE)
    assert foot.geom_type == 'Polygon'
    assert foot.difference(low).area < .02
    # Shoulder is exposed to air, full-height ribs/vanes are not part of
    # the directly exposed projected floor. All areas are XY, per layer.
    shoulder = low.difference(high)
    assert shoulder.symmetric_difference(foot.difference(high)).area < .02
    thin = ACTIVE.difference(low)
    assert abs(thin.area + shoulder.area - ACTIVE.difference(high).area) < .02
    for z, member_width in [(.401, FOOT_WIDTH), (.599, FOOT_WIDTH),
                            (.601, previous.SUPPORT_WIDTH), (4.199, previous.SUPPORT_WIDTH)]:
        sec = previous.xy_section(solid, z)
        passages = LineString([(110, 0),(110,220)]).difference(sec)
        widths = [leg.length for leg in passages.geoms]
        expected = (core.lane-member_width)/2
        assert len(widths) == 10 and np.allclose(widths,expected,atol=.001)
    # The four bends remain connected to the low band within the 5 mm-long
    # openings between the upper vanes and straight ribs; above each opening
    # is air. The separation of the two upper members therefore remains intact.
    gap_mid = previous.TURN_CLEARANCE/2
    for i in range(core.TURNS):
        right = i%2 == 0
        x = core.CORE-core.bank-gap_mid if right else core.bank+gap_mid
        for lane_i in (i,i+1):
            tip_gap = Point(x,core.lane/2+lane_i*(core.lane+core.DIVIDER))
            assert low.contains(tip_gap) and not high.contains(tip_gap)
    fluid = box(-7.99,0,227.99,220).difference(previous.xy_section(solid,2.))
    assert fluid.geom_type == 'Polygon' and fluid.is_valid
    for x,lo in [(-7.99,0),(227.99,core.CORE-core.lane)]:
        face = LineString([(x,0),(x,core.CORE)])
        for z in (.399, .499, .599, .601, 3.499, 3.501, 4.199):
            passages = face.difference(previous.xy_section(solid,z))
            if FOOT_TOP < z < previous.PORT_ROOF:
                assert len(passages.geoms)==3 and isclose(passages.length,core.lane-2.4,abs_tol=.001)
                assert all(lo-.001<=y<=lo+core.lane+.001 for p in passages.geoms for _,y in p.coords)
            else:
                assert passages.is_empty
    # Permute (X,Y,Z) -> (Y,Z,X) so the STL can be sectioned exactly at X=110.
    yz_mesh = solid.transform([[0,1,0,0],[0,0,1,0],[1,0,0,0]])
    central = previous.xy_section(yz_mesh,110.)
    total = box(0,0,core.lane,core.PITCH).difference(central).area
    expected = ((FOOT_TOP-FLOOR)*(core.lane-FOOT_WIDTH)
                +(core.PITCH-FOOT_TOP)*(core.lane-previous.SUPPORT_WIDTH))
    assert isclose(total,expected,abs_tol=.001)
    return {'foot_gross_mm2':foot.area, 'thin_floor_exposed_mm2':thin.area,
            'foot_shoulder_exposed_mm2':shoulder.area, 'middle_pass_air_mm2':total}


def placements():
    table = json.loads((previous.ROOT/'frames_assembly.json').read_text())
    for item in table:
        if item['group'] in ('frame_odd','frame_even'):
            item['group'] += '_pla04'
            item['file'] = 'stl/'+item['group']+'.stl'
        else:
            item['file'] = '../'+item['file']
        assert (VARIANT/item['file']).is_file()
    return table


if __name__ == '__main__':
    OUT.mkdir(exist_ok=True,parents=True)
    foot = centerline().buffer(FOOT_WIDTH/2,quad_segs=24,cap_style='round')
    parts = []
    for parity in ('odd','even'):
        path = OUT/f'frame_{parity}_pla04.stl'
        previous.write_stl(path,make_frame(parity,foot))
        solid = previous.read_stl(path)
        areas = measure_tray(solid,foot)
        parts.append(solid)
        print(f'{path.name}: {solid.num_tri()} triangles, volume {solid.volume()/1000:.3f} cm3')
        print({name:round(value,3) for name,value in areas.items()})
    previous.check_joints(*parts)
    table = placements()
    (VARIANT/'frames_assembly.json').write_text(json.dumps(table,indent=2)+'\n')
    print(f'{len(table)} placements. Membrane, shoulder, passages, port apertures and mating faces verified.')
