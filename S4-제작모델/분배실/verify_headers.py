"""Check the actual exported header STLs against their assembled cavities."""
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import manifold3d as md
import numpy as np
import trimesh
from build_headers import WIDTH, PITCH, LAYERS, CORE_V, CORE_W, SCREW_U, SCREW_W, box, trans, union, cylinder

ROOT=Path(__file__).resolve().parent
instances=json.loads((ROOT/'assembly.json').read_text())['instances']
def clear(solid, envelope, description):
    assert (solid^envelope).volume()<.002,description

def bearing(solid,axis,origin):
    # A 0.15 mm sliver immediately behind each washer seat must be solid.
    ring=cylinder(axis,origin,.15,4.15)-cylinder(axis,origin,.15,2.45)
    assert (ring-solid).volume()<.002,('bearing',axis,origin)

def check_mounts(solid):
    for v in CORE_V:
        for w in CORE_W:
            clear(solid,cylinder('u',(-1,v,w),5,2.05),'core M4 shank')
            clear(solid,cylinder('u',(4.001,v,w),132,5.0),'core straight driver, head and washer')
            bearing(solid,'u',(3.8,v,w))
    for seam,s in [(-4,-1),(WIDTH+4,1)]:
        for u in SCREW_U:
            for w in SCREW_W:
                v0=min(seam-11*s,seam+5.3*s)
                clear(solid,cylinder('v',(u,v0,w),16.3,2.05),'side M4 shank and tip')
                head=min(seam+s*4.501,seam+s*68)
                clear(solid,cylinder('v',(u,head,w),63.499,5.0),'side driver, head and washer')
                for sign in (1,-1):
                    a,b=seam+sign*4.5,seam+sign*4.26
                    bearing(solid,'v',(u,min(a,b)+.02,w))
                # Space for an 8.4 OD washer, positioned nut and a 7mm spanner.
                nut_back=min(seam-s*8.6,seam-s*4.501)
                clear(solid,cylinder('v',(u,nut_back,w),4.099,4.3),'nut and washer')
                a,b=sorted((seam-s*5.35,seam-s*8.45))
                z0,z1=(w-22,w+6.7) if w<0 else (w-6.7,w+22)
                clear(solid,box(u-7.25,u+7.25,a,b,z0,z1),'spanner insertion from perimeter')

for end in ['indoor','outdoor']:
    world=trans(228,176.96) if end=='indoor' else trans(-8,WIDTH)@np.diag([-1,-1,1,1])
    parts=[]
    collars=[]
    for entry in instances:
        if not entry['group'].startswith(end+' '):
            continue
        mesh=trimesh.load_mesh(ROOT/entry['file'])
        assert mesh.is_watertight and mesh.is_winding_consistent
        mesh.apply_transform(np.linalg.inv(world)@entry['transform'])
        # Round source STL floats to 0.1 microns so coplanar mating faces meet.
        bucket=collars if entry['group'].endswith('collar') else parts
        bucket.append(md.Manifold(md.Mesh(np.round(mesh.vertices,4).astype(np.float32),
                                         np.asarray(mesh.faces,dtype=np.uint32))))
    solid=union(parts)
    check_mounts(solid)
    all_parts=union([solid,*collars])
    for face,s in [(-42,-1),(WIDTH+42,1)]:
        for u in [7.5,112.5]:
            for w in [31.5,136.5]:
                va,vb=sorted((face-s*8,face+s*31))
                clear(all_parts,cylinder('v',(u,va,w),vb-va,2.05),'fan M4 / collar shank')
                bearing(all_parts,'v',(u,min(face,face-.25*s)+.03,w))
                if collars:
                    outer=face+s*4
                    bearing(all_parts,'v',(u,min(outer,outer-.25*s)+.03,w))
                    va,vb=sorted((outer+s*.001,outer+s*29))
                    clear(all_parts,cylinder('v',(u,va,w),vb-va,5),'collar tool access')
        va,vb=sorted((face-s*6,face+s*25))
        clear(all_parts,cylinder('v',(60,va,84),vb-va,47.5),'fan and collar throat')
    domain=box(0,120,-42,WIDTH+42,0,168)
    air=(domain-solid).decompose()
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
    mount_type='fan interfaces + collars' if collars else 'fan interfaces'
    print(f'{end}: 2 distinct air chambers, 40/40 front slots routed, both fan-face throats open; 4 core and 8 chamber screw paths/seats/driver/wrench checked, {mount_type} verified')
root=ET.parse(ROOT/'comb-face-gasket.svg').getroot()
rects=root.findall('.//{*}rect')
assert len(rects)==41 and all(float(r.attrib['height'])==2.8 for r in rects[1:])
print('gasket: 40 apertures and outer cut contour')
