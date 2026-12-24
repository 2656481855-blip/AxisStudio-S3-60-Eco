"""Embed unchanged original binary STL triangles and original SRDF pair rules."""
from pathlib import Path
import sys,struct,json,hashlib,xml.etree.ElementTree as ET
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'vision'))
from vendor_collision_model import REFERENCE
from grasp_geometry import FrozenModel
model=FrozenModel()
description=REFERENCE/'src/s360eco_description'
r=ET.parse(description/'urdf/xacro/s360eco.xacro').getroot()
semantic=ET.parse(REFERENCE/'src/s360eco_moveit/config/s360eco.srdf').getroot()
out=ROOT/'build/vendor';out.mkdir(parents=True,exist_ok=True)
blob=bytearray();entries=[];hashes={}
names=[]
for i,name in enumerate(model.names):
    link=r.find(f"link[@name='{name}']")
    if link.find('collision') is None:continue
    assert len(link.findall('collision'))==1
    c=link.find('collision');m=c.find('geometry/mesh')
    assert m is not None and all(float(n)==0 for s in c.find('origin').attrib.values() for n in s.split())
    p=description/'meshes'/Path(m.get('filename')).name
    data=p.read_bytes();count=struct.unpack_from('<I',data,80)[0]
    assert len(data)==84+50*count
    entries.append((i,len(blob),count));names.append(name);blob.extend(data)
    hashes[str(p.relative_to(REFERENCE))]=hashlib.sha256(data).hexdigest()
ignored={frozenset((x.get('link1'),x.get('link2'))) for x in semantic.findall('disable_collisions')}
names.append('table')
names.append('calibrated_work_table')
pairs=[(i,j) for i,a in enumerate(names) for j,b in enumerate(names[:i])
       if j<len(entries) and frozenset((a,b)) not in ignored]
table=r.find("link[@name='table']/collision/geometry/box").get('size')
table_pos=r.find("joint[@name='table-base_link']/origin").get('xyz')
header='// Generated from unchanged reference STL/SRDF; lengths in metres.\n'
header+='struct MeshSource {int link; unsigned offset, triangles;};\n'
header+='constexpr MeshSource mesh_sources[]={'+','.join('{%d,%d,%d}'%x for x in entries)+'};\n'
header+='constexpr int mesh_pairs[][2]={'+','.join('{%d,%d}'%x for x in pairs)+'};\n'
header+='constexpr double table_size[]={'+','.join(table.split())+'};\n'
header+='constexpr double table_position[]={'+','.join(table_pos.split())+'};\n'
center,half=model.boxes[0]
header+='constexpr double work_table_size[]={'+','.join(map(str,half*2))+'};\n'
header+='constexpr double work_table_position[]={'+','.join(map(str,center))+'};\n'
(out/'vendor_mesh.bin').write_bytes(blob)
(out/'vendor_mesh_data.hpp').write_text(header)
(out/'sources.json').write_text(json.dumps(hashes,indent=2))
print('Original STL assets:',len(entries),'meshes,',sum(x[2] for x in entries),'triangles,',len(pairs),'collision pairs')
