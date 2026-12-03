# /// script
# dependencies = ["trimesh", "numpy", "lxml", "networkx", "manifold3d"]
# ///
"""Check rigid interference in the delivered assembly including screw envelopes."""
import argparse
from itertools import combinations
from pathlib import Path

import manifold3d as mf
import numpy as np
import trimesh

ROOT = Path(__file__).resolve().parents[1]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    options = parser.add_mutually_exclusive_group()
    options.add_argument("--pla", action="store_true", help="Check the uniform 0.60 mm floor")
    options.add_argument("--pla04", action="store_true", help="Check the reinforced 0.40 mm floor")
    options.add_argument("--enclosed", action="store_true", help="Check the common PLA frame and enclosed indoor fans")
    options.add_argument("--light30", action="store_true", help="Check the 30-layer lightweight assembly")
    options.add_argument("--floor40", action="store_true", help="Check the 40-layer closed-floor assembly")
    args = parser.parse_args()
    name = "S4-전체조립.3mf"
    if args.pla:
        name = "PLA-일체형/S4-PLA-전체조립.3mf"
    if args.pla04:
        name = "PLA-리브보강/S4-PLA04-전체조립.3mf"
    if args.enclosed:
        name = "실내-팬모듈/S4-공용프레임-팬커버-전체조립.3mf"
    if args.light30:
        name = "경량프레임/30층/S4-light-30.3mf"
    if args.floor40:
        name = "바닥막-경량프레임/S4-light-floor-40.3mf"
    assembly = trimesh.load_scene(ROOT / name)
    solids = {}
    bounds = {}
    for name, mesh in assembly.geometry.items():
        assert mesh.is_volume, name
        data = mf.Mesh(mesh.vertices.astype(np.float32),mesh.faces.astype(np.uint32))
        solids[name] = mf.Manifold(data)
        assert solids[name].status() == mf.Error.NoError, name
        bounds[name] = trimesh.bounds.corners(mesh.bounds)
    instances = []
    for node in assembly.graph.nodes_geometry:
        transform, name = assembly.graph[node]
        pts = trimesh.transform_points(bounds[name], transform)
        instances.append((name, transform, pts.min(axis=0), pts.max(axis=0)))
    checked = {}
    for (a, a_pose, amin, amax), (b, b_pose, bmin, bmax) in combinations(instances, 2):
        if np.any(np.minimum(amax,bmax)-np.maximum(amin,bmin) <= .00001):
            continue
        relative = np.round(np.linalg.inv(a_pose) @ b_pose, 7)
        key = (a,b,tuple(relative.ravel()))
        if key not in checked:
            intersection = solids[a] ^ solids[b].transform(relative[:3])
            checked[key] = intersection.volume()
    bad = [(k[:2],round(v,4)) for k,v in checked.items() if v > .025]
    if bad:
        raise ValueError(f"Rigid interferences (mm3): {bad}")
    print(f"{len(instances)} parts, {len(checked)} distinct candidate intersections, "
          f"maximum {max(checked.values(), default=0):.6f} mm3")


if __name__ == "__main__":
    main()
