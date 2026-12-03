# /// script
# dependencies = ["manifold3d", "numpy", "trimesh", "shapely", "networkx"]
# ///
"""Make the 30-tray assembly from the v0.4 mating datums; all units in mm."""
import json
import os
from pathlib import Path
import sys

import numpy as np
import trimesh

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
OUT = HERE / "30층"
HEADERS = ROOT / "분배실"
FANS = ROOT / "실내-팬모듈"
sys.path.insert(0, str(ROOT / "src"))
sys.path.insert(0, str(HEADERS))
import build_headers as h
import fasteners
sys.path.insert(0, str(FANS))
from build_vaned_comb import load_solid
from pla_frames import read_stl, write_stl

LAYERS = 30
HEIGHT = LAYERS * h.PITCH
DROP = (h.LAYERS - LAYERS) * h.PITCH
LIGHT = HERE / "stl/frame_light_pla04.stl"
assert (h.LAYERS - LAYERS) % 2 == 0  # both combs must retain port parity


def close_band(solid, bottom, top):
    """Excise a horizontal band whose ends have the same solid section."""
    lo = solid.slice(bottom)
    hi = solid.slice(top)
    assert abs((lo - hi).area()) + abs((hi - lo).area()) < .002, (bottom, top)
    # The overlap lies entirely in the identical constant-section walls.
    # It avoids a floating-point crack without moving either mating datum.
    below = solid.trim_by_plane((0, 0, -1), -(bottom + .001))
    above = solid.trim_by_plane((0, 0, 1), top)
    return below + above.translate((0, 0, bottom - top))


def shorten(path, pose):
    # All instances of each custom part share the same vertical axis and datum.
    world = read_stl(path).transform(pose[:3])
    if path.stem == "side-plenum":
        # Leave the 112 mm fan opening and all four bearing faces as drawn.
        # Close equal lengths of straight wall above and below the fan.
        half = DROP / 2
        world = close_band(world, 144, 144 + half)
        world = close_band(world, 3, 3 + half)
    else:
        # Through a solid tooth in both combs, or straight jacket uprights.
        z = 55.0  # z=54.6..55.1 is solid; integer planes weld exactly in STL
        world = close_band(world, z, z + DROP)
    printable = world.transform(np.linalg.inv(pose)[:3])
    origin = np.array(printable.bounding_box()[:3])
    target = OUT / (path.stem + "-30.stl")
    write_stl(target, printable.translate(-origin))
    checked = read_stl(target)
    assert max(trimesh.load_mesh(target).extents) <= 240
    assert abs(checked.volume() - world.volume()) < .2
    return target, h.trans(*origin)


def check_headers(instances):
    # Re-import both short headers. Flood-fill their actual air volume by
    # connected manifold components and probe each slot on the core face.
    for end, world in [("indoor", h.trans(228, 176.96)),
                       ("outdoor", h.trans(-8, h.WIDTH) @ h.rotate_z_180())]:
        pieces = [i for i in instances if i["group"].startswith(end+" ")
                  and (i["group"].endswith(" plenum") or i["group"].endswith(" comb"))]
        assert len(pieces) == 3
        header = h.union([load_solid(OUT/i["file"], np.linalg.inv(world) @ i["transform"])
                          for i in pieces])
        # Bolt up the comb to the core first. Check the side screw/screwdriver
        # line with the fan adapter fitted (hood comes on after attachment).
        extras = [i for i in instances if i["group"].startswith(end+" ") and
                  (i["group"].endswith(" collar") or i["group"].endswith(" fan-carrier"))]
        mounted = h.union([header]+[load_solid(OUT/i["file"], np.linalg.inv(world) @ i["transform"])
                                   for i in extras])
        for face, sign in [(-4,-1),(h.WIDTH+4,1)]:
            for u in h.SCREW_U:
                for w in (h.SCREW_W[0], h.SCREW_W[1]-DROP):
                    start = min(face+sign*5.301, face+sign*65)
                    tool = h.cylinder("v", (u,start,w), 65-5.301, 1.85)
                    assert (mounted ^ tool).volume() < .002, (end, "hex access", u,w)
        for channel, (face, sign) in enumerate([(-42,-1),(h.WIDTH+42,1)]):
            z = HEIGHT / 2
            start = min(face-sign*3.5,face+sign*3)
            throat = h.cylinder("v", (60,start,z), 6.5, 46)
            assert (mounted ^ throat).volume() < .002, (end, "fan or collar", channel)
        domain = h.box(0, 120, -42, h.WIDTH+42, 0, HEIGHT)
        air = sorted((domain-header).decompose(), key=lambda a: a.bounding_box()[1])
        assert len(air) == 2, (end, len(air))
        for layer in range(LAYERS):
            z = layer*h.PITCH + 1.1
            probe = h.box(.1,1.1,20,21,z,z+1)
            assert abs((air[layer%2] ^ probe).volume()-1) < .001
            assert (air[1-layer%2] ^ probe).volume() < .001
            web = h.box(.1,1.1,20,21,z-1.0,z-.8)
            assert abs((header ^ web).volume()-.2) < .001


def main():
    OUT.mkdir(exist_ok=True)
    shared = ROOT/"공용프레임/frames_assembly.json"
    fan_data = json.loads((FANS/"fan-module-placements.json").read_text())
    sources = [(shared.parent, json.loads(shared.read_text())),
               (HEADERS, json.loads((HEADERS/"assembly.json").read_text())["instances"]),
               (FANS, fan_data["instances"])]
    variants, instances = {}, []
    for folder, table in sources:
        for item in table:
            path = (folder/item["file"]).resolve()
            pose = np.array(item["transform"], dtype=float)
            group = item["group"]
            if group == "indoor comb":
                path = FANS/"indoor-comb-vaned.stl"
            if group == "frame_common_pla04":
                if pose[2,3] >= HEIGHT-.001:
                    continue
                path = LIGHT
            elif path.stem in ("side_jacket","comb","indoor-comb-vaned","side-plenum"):
                if path not in variants:
                    variants[path] = shorten(path, pose)
                path, register = variants[path]
                pose = pose @ register
            elif group in ("pressure_shoe","lid"):
                pose[2,3] -= DROP
            elif folder == FANS or path.stem == "outdoor-100mm-collar":
                pose[2,3] -= DROP/2
            assert path.exists(), path
            instances.append(dict(group=group,file=os.path.relpath(path,OUT),
                                  transform=pose.tolist()))
    hardware = []
    for kind, pose in fasteners.placements():
        # The structural fasteners are all on the end faces, above or below the stack.
        if pose[2,3] > 0:
            assert pose[2,3] > 160
            pose = h.trans(z=-DROP) @ pose
        hardware.append(dict(kind=kind,transform=pose.tolist()))
    for item in fan_data["hardware"]:
        pose = h.trans(z=-DROP/2) @ item["transform"]
        hardware.append(dict(kind=item["kind"],transform=pose.tolist()))
    check_headers(instances)
    assert sum(Path(p["file"]).name == LIGHT.name for p in instances) == LAYERS
    (OUT/"assembly.json").write_text(json.dumps(dict(units="mm",instances=instances,
                                                     hardware=hardware), indent=2)+"\n")
    gasket_h = HEIGHT+5
    svg = [f'<svg xmlns="http://www.w3.org/2000/svg" width="49.44mm" height="{gasket_h}mm" viewBox="0 0 49.44 {gasket_h}">',
           '<title>30-slot comb gasket at 1:1 scale</title>',
           '<g fill="none" stroke="black" stroke-width=".02">',
           f'<rect width="49.44" height="{gasket_h}"/>']
    for i in range(LAYERS):
        svg.append(f'<rect x="3.3" y="{gasket_h-(2.5+i*h.PITCH+3.4):.3f}" width="42.84" height="2.8"/>')
    (OUT/"comb-face-gasket-30.svg").write_text("\n".join(svg+["</g></svg>"])+"\n")
    print(f"{LAYERS} trays, {HEIGHT} mm pitch stack. Both regenerated headers have two distinct circuits of 15 ports each.")


if __name__ == "__main__":
    main()
