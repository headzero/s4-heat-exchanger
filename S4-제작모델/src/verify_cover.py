# /// script
# dependencies = ["trimesh", "numpy", "manifold3d", "shapely"]
# ///
"""Verify insertion and bearing of the printed side jacket and M4 nut pockets."""
import math
import numpy as np
import manifold3d as mf
import trimesh
from shapely.geometry import Polygon
import frames


def solid_from_stl(name):
    mesh = trimesh.load_mesh(frames.OUT / f"{name}.stl")
    assert mesh.is_volume, name
    return mf.Manifold(mf.Mesh(mesh.vertices.astype("float32"), mesh.faces.astype("uint32")))


def check_feed(stationary, moving, offset, samples):
    for t in np.linspace(0, 1, samples):
        position = np.asarray(offset) * t
        collision = (stationary ^ moving.translate(position)).volume()
        assert abs(collision) < .003, (position,collision)


def nut_envelope(axis, start, p, q):
    half = 3.5
    radius = 2*half/math.sqrt(3)
    profile = Polygon([(p,q-radius),(p+half,q-radius/2),(p+half,q+radius/2),
                       (p,q+radius),(p-half,q+radius/2),(p-half,q-radius/2)])
    return frames.axis_prism(axis, profile, start, start+3.2)


def main():
    base = solid_from_stl("base").translate((0,0,-frames.BASE_HEIGHT))
    transform = np.vstack([frames.JACKET_TO_BED,[0,0,0,1]])
    jacket = solid_from_stl("side_jacket").transform(np.linalg.inv(transform)[:3])
    lid = solid_from_stl("lid").translate((0,0,168))
    obstacles = base + lid + solid_from_stl("frame_odd") + solid_from_stl("frame_even").translate((0,0,163.8))
    for x in frames.JACK_X:
        obstacles += solid_from_stl("pressure_shoe").translate((x,5,170.7))
    check_feed(obstacles, jacket, (0,-65,0), 131)
    for offset in [(0.4,0,0),(-0.4,0,0),(0,0,0.2)]:
        assert (jacket.translate(offset) ^ base).volume() > 1, offset
    for y in frames.PORT_Y:
        check_feed(base,nut_envelope("x",-3.2,y,-12),(0,0,-20),16)
        check_feed(jacket,nut_envelope("x",-3.2,y,180),(0,0,20),16)
    for x in frames.LOCK_X:
        check_feed(base,nut_envelope("y",-4.5,x,-10),(0,0,-20),16)
    for x in frames.JACK_X:
        check_feed(jacket,nut_envelope("z",179.6,x,5),(0,-28,0),16)
    print("Verified 131 jacket positions, keyed restraint and M4 nut loading paths.")


if __name__ == "__main__":
    main()
