"""Purchased clamp hardware. The shank envelopes omit the helical thread (mm).

Local z points from the underside of the screw head toward the tip. A nut
placement starts at the near bearing face; hex_angle is the first corner.
"""
from collections import namedtuple
from math import cos, pi
import manifold3d as mf
import numpy as np
import trimesh

Item = namedtuple("Item", "kind pose")


def pose(origin, direction, spin=0):
    z = np.array(direction, dtype=float)
    z /= np.linalg.norm(z)
    x = np.array([1., 0., 0.]) if abs(z[0]) < .9 else np.array([0., 1., 0.])
    y = np.cross(z, x)
    axes = np.column_stack([x, y, z])
    rot = trimesh.transformations.rotation_matrix(np.radians(spin), [0,0,1])[:3,:3]
    result = np.eye(4)
    result[:3,:3] = axes @ rot
    result[:3,3] = origin
    return result


def hex_prism(height, flats):
    radius = flats / (2*cos(pi/6))
    return mf.Manifold.cylinder(height, radius, radius, circular_segments=6)


def mesh(kind):
    """Nominal ISO socket head, flat washer and hex nut outside envelopes."""
    if kind == "M4-nut":
        solid = hex_prism(3.2, 7.0) - mf.Manifold.cylinder(3.4, 2.02, circular_segments=48).translate((0,0,-.1))
    elif kind == "M4-washer":
        solid = mf.Manifold.cylinder(.8, 4.5, circular_segments=48) - mf.Manifold.cylinder(1, 2.15, circular_segments=48).translate((0,0,-.1))
    else:
        size, length = kind.split("x")
        assert size == "M4"
        head = mf.Manifold.cylinder(4, 3.5, circular_segments=48).translate((0,0,-4))
        shank = mf.Manifold.cylinder(float(length), 2, circular_segments=48)
        socket = hex_prism(2.1, 3).translate((0,0,-4.1))
        solid = head + shank - socket
    m = solid.to_mesh()
    result = trimesh.Trimesh(m.vert_properties[:,:3], m.tri_verts)
    assert result.is_volume, kind
    return result


def header_placements():
    world = np.eye(4)
    world[:3,3] = (228,176.96,0)
    opposite = np.diag([-1.,-1.,1.,1.]); opposite[:3,3] = (-8,43.04,0)
    for base in (world,opposite):
        for seam,s in [(-4,-1),(47.04,1)]:
            for u in [22,98]:
                for w in [-17,185]:
                    direction = (0,-s,0)
                    for kind, offset in [("M4x16",5.3),("M4-washer",5.3),
                                         ("M4-washer",-4.5),("M4-nut",-5.3)]:
                        yield Item(kind, base @ pose((u,seam+s*offset,w),direction))
        for v in [8,35.04]:
            for w in [-12,180]:
                for kind,u in [("M4x16",4.8),("M4-washer",4.8),("M4-nut",-4.8)]:
                    yield Item(kind,base @ pose((u,v,w),(-1,0,0),90))


def placements():
    """Structural fixings only, at the nominal gasket-free assembly datum."""
    yield from header_placements()
    other = np.diag([-1.,-1.,1.,1.])
    other[:3,3] = (220,220,0)
    for base in [np.eye(4), other]:
        for x in [32,188]:
            for kind,z in [("M4x16",189),("M4-nut",182.8)]:
                yield Item(kind,base @ pose((x,5,z),(0,0,-1),90))
        for x in [64,156]:
            for kind,y in [("M4x16",-15.8),("M4-washer",-15.8),("M4-nut",-4.5)]:
                yield Item(kind,base @ pose((x,y,-10),(0,1,0),90))
