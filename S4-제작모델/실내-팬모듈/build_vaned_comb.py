# /// script
# dependencies = ["manifold3d", "numpy", "trimesh", "networkx"]
# ///
"""Print-ready indoor comb with one turning vane in each positive-pressure slot."""
import json
from pathlib import Path
import sys

import manifold3d as md
import numpy as np
import trimesh

HERE = Path(__file__).resolve().parent
HEADERS = HERE.parent / "분배실"
sys.path.insert(0, str(HEADERS))
import build_headers as h

OUT = HERE / "indoor-comb-vaned.stl"
RADIUS = 19.0
WIDTH = 1.2
CENTER = (54.0, 39.0)


def load_solid(path, transform):
    mesh = trimesh.load_mesh(path)
    assert mesh.is_watertight and mesh.is_winding_consistent, path
    mesh.apply_transform(transform)
    # Snap single-precision STL vertices to 0.1 micron at the mating planes.
    vertices = np.round(mesh.vertices, 4).astype(np.float32)
    solid = md.Manifold(md.Mesh(vertices, mesh.faces.astype(np.uint32)))
    assert solid.status() == md.Error.NoError and len(solid.decompose()) == 1, path
    return solid


def vane_section():
    # Exhaust air enters from +V. Rounded ends avoid thin knife edges.
    angles = np.linspace(0, -np.pi / 2, 49)
    unit = np.column_stack((np.cos(angles), np.sin(angles)))
    outer = CENTER + (RADIUS + WIDTH / 2) * unit
    inner = CENTER + (RADIUS - WIDTH / 2) * unit[::-1]
    body = md.CrossSection([np.vstack((outer, inner))[::-1]])
    for point in [CENTER + RADIUS * unit[0], CENTER + RADIUS * unit[-1]]:
        body += md.CrossSection.circle(WIDTH / 2, 36).translate(point)
    return body


def check(before, after, parts, world):
    added = after - before
    assert (before - after).volume() < .002
    # Before/after hard geometry differs only at twenty 3 mm tall vanes.
    sections = sorted(added.decompose(), key=lambda obj: obj.bounding_box()[2])
    assert len(sections) == 20, len(sections)
    for i, piece in enumerate(sections):
        z0 = (2 * i + 1) * h.PITCH + .5
        np.testing.assert_allclose(piece.bounding_box(),
                                   (53.4, 19.4, z0, 73.6, 39.6, z0 + 3),
                                   atol=.001)
        assert abs(piece.volume() - vane_section().area() * 3) < .004
        # STL print Z is -U. At every printed height the material spanning
        # the 3 mm slot is joined on both W edges to the existing vertical teeth.
        skin = vane_section().extrude(.10)
        for plane in [z0 - .1, z0 + 3]:
            skin_at_wall = skin.translate((0, 0, plane))
            assert (skin_at_wall - before).volume() < .001
    # The swept L-key (20 mm short leg + 1.85 mm radius at a 6.8 mm
    # socket) is entirely inside U < 30 at all 0–60° sweep angles.
    assert added.bounding_box()[0] > 30.0
    for v in h.CORE_V:
        for w in h.CORE_W:
            driver = h.cylinder('u', (4.001, v, w), 132, 5.0)
            assert (after ^ driver).volume() < .002
    for u in h.SCREW_U:
        for w in h.SCREW_W:
            # Generous side fastener + spanner corridor around the dry ears.
            hole = h.box(u - 8, u + 8, -16, h.WIDTH + 16, w - 24, w + 24)
            assert (added ^ hole).volume() < .002
    # A single-turn vane must leave both sides connected to the same slot.
    for item in parts:
        if item['group'].startswith('indoor ') and item['group'].endswith(' plenum'):
            pose = np.linalg.inv(world) @ item['transform']
            after += load_solid(HEADERS / item['file'], pose)
    domain = h.box(0, 120, -42, h.WIDTH + 42, 0, 168)
    air = sorted((domain - after).decompose(), key=lambda s: s.bounding_box()[1])
    assert len(air) == 2
    for i in range(h.LAYERS):
        z = i * h.PITCH + 1.1
        probes = [h.box(.1, 1.1, 20, 21, z, z+1)]
        if i % 2:
            probes += [h.box(55, 56, 18, 19, z, z+1),
                       h.box(55, 56, 22, 23, z, z+1)]
        for probe in probes:
            assert abs((air[i % 2] ^ probe).volume() - 1.0) < 1e-4
            assert (air[1-i % 2] ^ probe).volume() < 1e-4


def main():
    parts = json.loads((HEADERS / "assembly.json").read_text())['instances']
    indoor = next(p for p in parts if p['group'] == 'indoor comb')
    world = h.trans(228, 176.96)
    to_local = np.linalg.inv(world) @ indoor['transform']
    original = load_solid(HEADERS / indoor['file'], to_local)
    # Overlap the floor and ceiling by 0.12 mm; each opening is 3 mm high.
    vane = vane_section().extrude(3.24)
    extra = [vane.translate((0, 0, i*h.PITCH + .38)) for i in range(1, h.LAYERS, 2)]
    raw = h.union([original, *extra]).to_mesh()
    mesh = trimesh.Trimesh(raw.vert_properties[:, :3], raw.tri_verts)
    mesh.apply_transform(np.linalg.inv(to_local))
    np.testing.assert_allclose(mesh.bounds, trimesh.load_mesh(HEADERS/indoor['file']).bounds,
                               atol=.0001)
    assert np.max(mesh.extents) < 240 and np.all(mesh.bounds[0] > -.0001)
    mesh.export(OUT)
    check(original, load_solid(OUT, to_local), parts, world)
    print(f"{OUT.name} {mesh.extents.round(2)} mm. Reload verified: 20 rounded vanes; "
          "all 40 slots correctly routed; original mating and bolt geometry retained.")


if __name__ == '__main__':
    main()
