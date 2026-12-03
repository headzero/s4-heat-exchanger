# /// script
# dependencies = ["trimesh", "numpy", "lxml", "networkx", "manifold3d"]
# ///
"""Build the millimetre-scale reference assembly from each part family's placements."""
import argparse
import json
from pathlib import Path
from xml.etree import ElementTree as ET
from zipfile import ZIP_DEFLATED, ZipFile

import numpy as np
import trimesh

import fasteners


ROOT = Path(__file__).resolve().parents[1]
FILE = ROOT / "S4-전체조립.3mf"
MESH_NS = "http://schemas.microsoft.com/3dmanufacturing/core/2015/02"


def add_mesh(resources, mesh, name, identifier, color_index):
    assert mesh.is_watertight and mesh.is_winding_consistent and mesh.volume > 0, name
    obj = ET.SubElement(resources, "object", id=str(identifier), type="model", name=name,
                        pid="1", pindex=str(color_index))
    data = ET.SubElement(obj, "mesh")
    vertices = ET.SubElement(data, "vertices")
    for x, y, z in mesh.vertices:
        ET.SubElement(vertices, "vertex", x=f"{x:.6f}", y=f"{y:.6f}", z=f"{z:.6f}")
    triangles = ET.SubElement(data, "triangles")
    for a, b, c in mesh.faces:
        ET.SubElement(triangles, "triangle", v1=str(a), v2=str(b), v3=str(c))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    options = parser.add_mutually_exclusive_group()
    options.add_argument("--pla", action="store_true", help="Use the uniform 0.60 mm floor")
    options.add_argument("--pla04", action="store_true", help="Use the 0.40 mm floor with reinforced rib feet")
    options.add_argument("--enclosed", action="store_true", help="Use the common PLA frame and enclosed indoor fans")
    options.add_argument("--light30", action="store_true", help="Use the 30-layer lightweight stack and matched headers")
    options.add_argument("--floor40", action="store_true", help="Use 40 lightweight trays with closed pocket floors")
    args = parser.parse_args()
    enclosed40 = args.enclosed or args.floor40
    use_pla = args.pla or args.pla04 or enclosed40 or args.light30
    output = FILE
    if args.pla:
        output = ROOT / "PLA-일체형/S4-PLA-전체조립.3mf"
    if args.pla04:
        output = ROOT / "PLA-리브보강/S4-PLA04-전체조립.3mf"
    core_dir = output.parent
    indoor_dir = ROOT / "실내-팬모듈"
    floor_dir = ROOT / "바닥막-경량프레임"
    if enclosed40:
        core_dir = ROOT / "공용프레임"
        output = indoor_dir / "S4-공용프레임-팬커버-전체조립.3mf"
    if args.floor40:
        output = floor_dir / "S4-light-floor-40.3mf"
    sources = [core_dir / "frames_assembly.json", ROOT / "분배실" / "assembly.json"]
    if enclosed40:
        sources.append(indoor_dir / "fan-module-placements.json")
    if args.light30:
        short_dir = ROOT / "경량프레임/30층"
        output = short_dir / "S4-light-30.3mf"
        sources = [short_dir / "assembly.json"]
    model = ET.Element("model", xmlns=MESH_NS, unit="millimeter")
    ET.SubElement(model, "metadata", name="Title").text = "S4 counterflow exchanger assembly"
    resources = ET.SubElement(model, "resources")
    materials = ET.SubElement(resources, "basematerials", id="1")
    for label, color in [("Aluminium", "#BCC9D4FF"), ("Spacer", "#648584FF"),
                         ("Manifold", "#A78565FF"), ("Cap", "#405966FF"), ("Hardware", "#CEAC63FF")]:
        ET.SubElement(materials, "base", name=label, displaycolor=color)
    placements = []
    if not use_pla:
        foil = trimesh.creation.box(extents=(228, 228, 0.2))
        foil.apply_translation((110, 110, 0.1))
        add_mesh(resources, foil, "Al sheet 228 x 228 x 0.20 mm", 2, 0)
        for i in range(41):
            pose = np.eye(4)
            pose[2, 3] = i * 4.2 - 0.2
            placements.append((2, pose))
    parts = {}
    hardware = [] if args.light30 else list(fasteners.placements())
    for source in sources:
        table = json.loads(source.read_text())
        if isinstance(table, dict):
            hardware.extend((item["kind"], np.array(item["transform"]))
                            for item in table.get("hardware", []))
        for item in table if isinstance(table, list) else table["instances"]:
            path = (source.parent / item["file"]).resolve()
            if enclosed40 and item["group"] == "indoor comb":
                path = indoor_dir / "indoor-comb-vaned.stl"
            if args.floor40 and item["group"] == "frame_common_pla04":
                path = floor_dir / "stl/frame_light_floor_pla04.stl"
            pose = np.array(item["transform"], dtype=float)
            assert pose.shape == (4,4) and np.allclose(pose[3], [0,0,0,1])
            assert np.isclose(np.linalg.det(pose[:3,:3]), 1), (path, pose)
            assert np.allclose(pose[:3,:3].T @ pose[:3,:3], np.eye(3))
            if path not in parts:
                identifier = len(parts) + 3
                mesh = trimesh.load_mesh(path)
                palette = 2 if path.parent in (ROOT / "분배실", indoor_dir) else 1
                if path.parent == indoor_dir / "reference":
                    palette = 3
                if any(word in path.stem.lower() for word in ("base","cap","retainer","jacket","shoe")):
                    palette = 3
                add_mesh(resources, mesh, path.stem, identifier, palette)
                parts[path] = identifier
            placements.append((parts[path], pose))
    next_id = len(parts) + 3
    hardware_ids = {}
    for kind, pose in hardware:
        if kind not in hardware_ids:
            hardware_ids[kind] = next_id
            add_mesh(resources, fasteners.mesh(kind), kind, next_id, 4)
            next_id += 1
        placements.append((hardware_ids[kind], pose))
    assembly_id = str(next_id)
    assembly = ET.SubElement(resources, "object", id=assembly_id, type="model", name="S4 reference")
    components = ET.SubElement(assembly, "components")
    for identifier, pose in placements:
        transform = " ".join(f"{x:.8g}" for x in pose[:3,:].T.ravel())
        ET.SubElement(components, "component", objectid=str(identifier), transform=transform)
    ET.SubElement(ET.SubElement(model, "build"), "item", objectid=assembly_id)
    with ZipFile(output, "w", ZIP_DEFLATED) as archive:
        archive.writestr("[Content_Types].xml", '<Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types"><Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/><Default Extension="model" ContentType="application/vnd.ms-package.3dmanufacturing-3dmodel+xml"/></Types>')
        archive.writestr("_rels/.rels", '<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships"><Relationship Target="/3D/3dmodel.model" Id="r1" Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"/></Relationships>')
        archive.writestr("3D/3dmodel.model", ET.tostring(model, encoding="utf-8", xml_declaration=True))
    checked = trimesh.load_scene(output)
    assert len(checked.graph.nodes_geometry) == len(placements)
    print(f"{output.name}: {len(placements)} instances; dimensions {checked.extents.round(2)} mm")


if __name__ == "__main__":
    main()
