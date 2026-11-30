"""Check the actual exported header STLs against their assembled cavities."""
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import manifold3d as md
import numpy as np
import trimesh
from build_headers import WIDTH, PITCH, LAYERS, box, trans, union

ROOT=Path(__file__).resolve().parent
instances=json.loads((ROOT/'assembly.json').read_text())['instances']
for end in ['indoor','outdoor']:
    world=trans(228,176.96) if end=='indoor' else trans(-8,WIDTH)@np.diag([-1,-1,1,1])
    parts=[]
    for entry in instances:
        if entry['group'] not in [end+' comb',end+' supply plenum',end+' exhaust plenum']:
            continue
        mesh=trimesh.load_mesh(ROOT/entry['file'])
        assert mesh.is_watertight and mesh.is_winding_consistent
        mesh.apply_transform(np.linalg.inv(world)@entry['transform'])
        # Round source STL floats to 0.1 microns so coplanar mating faces meet.
        parts.append(md.Manifold(md.Mesh(np.round(mesh.vertices,4).astype(np.float32),
                                         np.asarray(mesh.faces,dtype=np.uint32))))
    domain=box(0,120,-42,WIDTH+42,0,168)
    air=(domain-union(parts)).decompose()
    assert len(air)==2,(end,len(air))
    air.sort(key=lambda c:c.bounding_box()[1])
    assert air[0].bounding_box()[1]==-42 and abs(air[1].bounding_box()[4]-(WIDTH+42))<.001
    for i in range(LAYERS):
        probe=box(0,1,20,21,i*PITCH+1.5,i*PITCH+2.5)
        connected=[round((c^probe).volume(),4) for c in air]
        assert connected==([1.,0.] if i%2==0 else [0.,1.]),(end,i,connected)
    for i,c in enumerate(air):
        v=-41.5 if i==0 else WIDTH+41
        probe=box(60,61,v,v+.4,84,85)
        assert abs((c^probe).volume()-.4)<1e-4
    print(f'{end}: 2 distinct air chambers, 40/40 front slots routed, both fan-face throats open')
root=ET.parse(ROOT/'comb-face-gasket.svg').getroot()
rects=root.findall('.//{*}rect')
assert len(rects)==41 and all(float(r.attrib['height'])==2.8 for r in rects[1:])
print('gasket: 40 apertures and outer cut contour')
