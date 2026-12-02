# /// script
# requires-python = ">=3.10"
# dependencies = ["manifold3d>=3.2", "numpy", "shapely>=2", "trimesh>=4"]
# ///
"""Build a common stackable PLA tray. Use the same STL 40 times, floor down."""
import json
from pathlib import Path
import sys

import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
sys.path.insert(0, str(ROOT / "src"))
import frames as core
import pla_frames as pla
import pla_rib_frames as reinforced

NAME = "frame_common_pla04"


def check_mating(tray):
    base = pla.read_stl(ROOT / "stl/base.stl").translate((0, 0, -core.BASE_HEIGHT))
    lid = pla.read_stl(ROOT / "stl/lid.stl")
    pin_land = core.disks(core.KEYS["even"], 1.401)
    for lower, upper, height in [(base, tray, 0), (tray, tray, core.PITCH),
                                 (tray, lid, core.PITCH)]:
        assert abs((lower ^ upper.translate((0, 0, height))).volume()) < .01
        contact = pla.xy_section(lower, height - .001).difference(pin_land)
        assert contact.difference(pla.xy_section(upper, .001)).area < .03
    wrong_orientation = tray.transform(core.MIRROR_SIDE).translate((0, 0, core.PITCH))
    assert (tray ^ wrong_orientation).volume() > 4
    # Both pin centers sit at the same coordinates as the existing base and lid.
    assert pla.xy_section(tray, core.PITCH + .3).symmetric_difference(
        pla.xy_section(base, .3)).area < .001
    assert pin_land.difference(pla.xy_section(tray, 1.051)).area < .001


def placements():
    table = json.loads((ROOT / "frames_assembly.json").read_text())
    heights = []
    for part in table:
        if part["group"] in ("frame_odd", "frame_even"):
            pose = np.array(part["transform"])
            assert np.allclose(pose[:3,:3], np.eye(3))
            assert np.allclose(pose[:2,3], 0)
            heights.append(pose[2,3])
            part["group"] = NAME
            part["file"] = "stl/" + NAME + ".stl"
        else:
            part["file"] = "../" + part["file"]
        assert (HERE / part["file"]).is_file()
    assert np.allclose(heights, np.arange(40) * core.PITCH)
    return table


def main():
    path = HERE / "stl" / (NAME + ".stl")
    path.parent.mkdir(exist_ok=True)
    foot = reinforced.centerline().buffer(reinforced.FOOT_WIDTH / 2, quad_segs=24,
                                          cap_style="round")
    # The old odd lower face accepts the base's even pins. Matching those same
    # XY positions on top also seats the old lid after any number of trays.
    shape = reinforced.make_frame("odd", foot, upper_key="even")
    pla.write_stl(path, shape)
    tray = pla.read_stl(path)
    dimensions = reinforced.measure_tray(tray, foot)
    check_mating(tray)
    # Crop only the external key/identification margins. Both old streams and
    # the common tray must match throughout the channel and the complete ports.
    airway = core.block(-core.PAD, -.25, -.1, core.CORE + core.PAD,
                        core.CORE + .25, core.PITCH + .1)
    for kind in ("odd", "even"):
        old = pla.read_stl(reinforced.OUT / f"frame_{kind}_pla04.stl")
        assert abs(((tray - old) ^ airway).volume()) < .001
        assert abs(((old - tray) ^ airway).volume()) < .001
    (HERE / "frames_assembly.json").write_text(json.dumps(placements(), indent=2) + "\n")
    print(path.name, tray.num_tri(), "triangles;", dimensions)
    print("40 equal trays; ports, base, lid, support contact and orientation checked.")


if __name__ == "__main__":
    main()
