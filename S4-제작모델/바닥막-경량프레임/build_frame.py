# /// script
# requires-python = ">=3.10"
# dependencies = ["manifold3d>=3.2", "numpy", "shapely>=2", "trimesh>=4"]
# ///
"""Keep the first two membrane layers under all the lightweight tray's dry pockets."""
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
sys.path[:0] = [str(ROOT / "src"), str(ROOT / "경량프레임")]
import build_light_frame as light
import frames as core
import pla_frames as pla
from pla_rib_frames import FLOOR

OUT = HERE / "stl/frame_light_floor_pla04.stl"


def check_geometry(original, open_tray, tray, pockets):
    # Volume differences over each entire half verify ports, key bores, rib
    # roots and the thin active membrane as well as the fifteen dry pockets.
    for ref, normal, offset in [(original, (0, 0, -1), -FLOOR),
                                (open_tray, (0, 0, 1), FLOOR)]:
        for diff in (ref - tray, tray - ref):
            assert abs(diff.trim_by_plane(normal, offset).volume()) < .03
    assert abs(tray.volume() - open_tray.volume() - FLOOR * pockets.area) < .03
    lower = pla.xy_section(tray, FLOOR - .001)
    upper = pla.xy_section(tray, FLOOR + .001)
    assert pockets.difference(lower).area < .01
    assert pockets.intersection(upper).area < .01


def check_mixed_stack(original, open_tray, tray, pockets):
    base = pla.read_stl(ROOT / "stl/base.stl").translate((0, 0, -core.BASE_HEIGHT))
    lid = pla.read_stl(ROOT / "stl/lid.stl")
    joints = [(base, tray, 0), (tray, lid, core.PITCH), (tray, tray, core.PITCH)]
    for other in [original, open_tray]:
        joints.extend([(other, tray, core.PITCH), (tray, other, core.PITCH)])
        light.check_stacked_air(other, tray, pockets)
    key_seats = core.disks(core.KEYS["even"], 1.401)
    for below, above, height in joints:
        assert abs((below ^ above.translate((0, 0, height))).volume()) < .01
        # Dry-pocket floors may bridge the empty space above an open tray.
        # Check contact at the load-bearing and sealing lands around them.
        land = pla.xy_section(below, height - .001).difference(key_seats.union(pockets))
        assert land.difference(pla.xy_section(above, .001)).area < .04


def check_closed_pockets(tray, pockets):
    # Isolate two stacked trays between planar caps. Each dry pocket must
    # form its own finite volume; none may communicate with its neighbour
    # above/below or the supply/exhaust channels through a seating face.
    envelope = core.block(-7.99, -7.99, 0, 227.99, 227.99, 2 * core.PITCH - .000002)
    capped = tray + tray.translate((0, 0, core.PITCH - .000001))
    volumes = (envelope - capped).decompose()
    pocket_ids = set()
    for z in [2, core.PITCH + 2]:
        for pocket in pockets.geoms:
            x, y = pocket.representative_point().coords[0]
            point = core.block(x-.05, y-.05, z, x+.05, y+.05, z+.1)
            matches = [i for i, cell in enumerate(volumes) if (cell ^ point).volume() > .0009]
            assert len(matches) == 1 and matches[0] not in pocket_ids
            pocket_ids.add(matches[0])
            expected = pocket.area * (core.PITCH - FLOOR)
            assert abs(volumes[matches[0]].volume() - expected) < .02


def main():
    original = pla.read_stl(light.BASELINE)
    open_tray = pla.read_stl(light.OUT)
    pockets = light.relief_windows(original)
    assert len(pockets.geoms) == 15
    solid = original - core.slab(pockets, FLOOR, core.PITCH + .01)
    OUT.parent.mkdir(parents=True, exist_ok=True)
    pla.write_stl(OUT, solid)
    tray = pla.read_stl(OUT)
    check_geometry(original, open_tray, tray, pockets)
    check_closed_pockets(tray, pockets)
    check_mixed_stack(original, open_tray, tray, pockets)
    print(f"{OUT.name}: {len(pockets.geoms)} blind pockets, {pockets.area:.1f} mm² "
          f"of restored {FLOOR:.2f} mm floor; CAD volume {tray.volume()/1000:.3f} cm³")
    print("Closed floors, original lower half, lightweight upper half, "
          "two independent air circuits and mixed mating verified on the STL.")


if __name__ == "__main__":
    main()
