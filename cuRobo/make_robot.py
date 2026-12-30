"""Generate a planner-only URDF, conservative mesh covers and the two static fixtures."""
from pathlib import Path
import xml.etree.ElementTree as ET
import hashlib, json
import numpy as np
import trimesh, yaml
from scipy.spatial.transform import Rotation
from geometry import matrix, LIMITS

BUFFER=.001

W=Path.home()/'ESTUN_ros_ws'
SRC=W/'src/s360eco_description'
MOVE=W/'src/s360eco_moveit/config'
OUT=Path(__file__).resolve().parent/'config'
JOINTS=[f'Joint{i}' for i in range(1,7)]
DEFAULT=np.deg2rad([91.5635,53.32,-16.73,-37.82,87.25,84.35]).tolist() # test posture only
def load(p):
    return yaml.safe_load(p.read_text())
def write(p,obj):
    p.write_text(yaml.safe_dump(obj,sort_keys=False,allow_unicode=True))
def cover(mesh,capacity,sweep,base=False):
    # Partition whole triangles. The ball containing all vertices also contains
    # every point of the triangle and the linear sweep between both finger limits.
    verts,faces=trimesh.remesh.subdivide_to_size(mesh.vertices,mesh.faces,max_edge=.007,max_iter=9)
    polys=verts[faces]
    assert np.isfinite(polys).all() and np.max(np.abs(polys))<1.
    def score(chunk):
        points=chunk.reshape(-1,3)
        mid=(points.min(0)+points.max(0)+sweep)/2.
        if base:
            # Keep the cover above its support plane while enclosing every vertex.
            bottom=-.021
            z=points[:,2]
            assert z.min()>bottom
            horizontal=np.square(points[:,:2]-mid[:2]).sum(axis=1)
            needed=np.max(.5*(z+bottom+horizontal/(z-bottom)))
            mid[2]=max(mid[2],min(.055,needed))
        radius=max(np.max(np.linalg.norm(points+offset-mid,axis=1)) for offset in (0.,sweep))
        return radius,mid,chunk
    parts=[score(polys)]
    def split(i):
        _,_,t=parts[i]
        centers=t.mean(axis=1)
        span=np.ptp(centers,axis=0)
        a=span.argmax()
        mask=centers[:,a]<(centers[:,a].max()+centers[:,a].min())/2
        if mask.all() or not mask.any():return False
        parts[i:i+1]=[score(t[mask]),score(t[~mask])]
        return True
    while len(parts)<capacity:
        i=max(range(len(parts)),key=lambda k:parts[k][0])
        if parts[i][0]<.016 or not split(i):break
    assert sum(len(x[2]) for x in parts)==len(polys)
    def output():
        return [dict(center=np.round(v,7).tolist(),radius=round(float(r)+.0001,7)) for r,v,_ in parts]
    return output,split

def wrist_sweep(t):
    # Only J4 and J5 change the relative transform of link3 and link5.
    # Express link3 in the J5 frame at zero spin. A full J5 revolution
    # reduces the nearest centre distance to distance in (radius, z).
    def joint(n):
        j=t.find(f"joint[@name='Joint{n}']")
        assert np.allclose(np.fromstring(j.find('axis').get('xyz'),sep=' '),[0,0,1])
        return j
    j4,j5=joint(4),joint(5)
    limit=j4.find('limit')
    angles=np.linspace(float(limit.get('lower')),float(limit.get('upper')),251)
    spin=np.broadcast_to(np.eye(4),(len(angles),4,4)).copy()
    spin[:,:3,:3]=Rotation.from_euler('z',angles).as_matrix()
    return np.linalg.inv(matrix(j4.find('origin'))@spin@matrix(j5.find('origin')))

def refine_wrist(sweep,balls,divide):
    def centres(k):
        return np.array([x['center'] for x in balls[k]])
    def rz(x):
        return np.stack((np.linalg.norm(x[...,:2],axis=-1),x[...,2]),axis=-1)
    a=rz(centres('link3')@sweep[:,:3,:3].transpose(0,2,1)+sweep[:,None,:3,3])
    b=rz(centres('link5'))
    r,s=[np.array([x['radius'] for x in balls[k]])+BUFFER for k in ('link3','link5')]
    # Split whole triangle groups only. This target controls mesh refinement,
    # never the acceptance threshold for a planned trajectory.
    nearest=np.min(np.linalg.norm(a[:,:,None,:]-b,axis=-1),axis=0)
    for i,j in zip(*np.where(nearest-r[:,None]-s<.003)):
        # Bound GPU cost near fully folded wrists. Small spheres still
        # participate in every collision check, including real overlaps.
        if max(r[i],s[j])<=.015:continue
        if r[i]>s[j]:divide['link3'].add(i)
        else:divide['link5'].add(j)

def refine_cover(t,covers,ignore):
    sweep=wrist_sweep(t)
    # Refine coarse covers around close surfaces at the reference posture.
    # No triangles are dropped and no sphere is shrunk below the enclosing radius.
    tf={'base_link':np.eye(4)}
    for j in t.iter('joint'):
        origin=j.find('origin')
        m=matrix(origin)
        if j.get('name') in JOINTS:
            m[:3,:3]=m[:3,:3]@Rotation.from_euler('z',DEFAULT[JOINTS.index(j.get('name'))]).as_matrix()
        tf[j.find('child').get('link')]=tf[j.find('parent').get('link')]@m
    for _ in range(20):
        balls={k:fn() for k,(fn,_) in covers.items()}
        divide={k:set() for k in covers}
        refine_wrist(sweep,balls,divide)
        cloud={}
        for k,parts in balls.items():
            pts=np.array([x['center'] for x in parts])@tf[k][:3,:3].T+tf[k][:3,3]
            radii=np.array([x['radius'] for x in parts])+BUFFER
            for i in np.where(pts[:,2]-radii<-.023)[0]:divide[k].add(i)
            for other,(pos,r) in cloud.items():
                if other in ignore[k] or k in ignore[other]:continue
                d=np.linalg.norm(pts[:,None,:]-pos[None,:,:],axis=2)-r[None,:]-radii[:,None]
                for i,j in zip(*np.where(d<.005)):
                    if radii[i]>r[j]:divide[k].add(i)
                    else:divide[other].add(j)
            cloud[k]=pts,radii
        if not any(divide.values()):return balls
        for k,idx in divide.items():
            for i in sorted(idx,reverse=True):
                if not covers[k][1](i):raise RuntimeError('Unresolved geometry at '+k)
    raise RuntimeError('Sphere cover did not converge')
def build():
    OUT.mkdir(exist_ok=True)
    cfg=load(W/'grasp_pipeline/config/grasp_pipeline.yaml')
    table=cfg['table_and_workspace']
    tcp=cfg['calibration']['tcp_link6_to_link_e']
    assert tcp['xyz_m']==[.0282,.00834,.25627] and tcp['rpy_rad']==[0.,0.,0.]
    assert table['safe_grasp_z_min_m']==-.033
    t=ET.parse(SRC/'urdf/xacro/s360eco.xacro').getroot()
    limits=load(MOVE/'joint_limits.yaml')['joint_limits']
    sweeps={}
    for j in list(t.findall('joint')):
        name=j.get('name')
        if name in ('world_base','table-base_link'):
            t.remove(j); continue
        if name=='Joint_e':
            j.find('origin').set('xyz',' '.join(map(str,tcp['xyz_m'])))
            j.find('origin').set('rpy','0 0 0')
        if name in JOINTS:
            b=limits[name]; assert b['has_velocity_limits']
            bound=float(LIMITS[int(name[-1])-1])-.003-1e-9
            j.find('limit').set('lower',str(-bound))
            j.find('limit').set('upper',str(bound))
            j.find('limit').set('velocity',str(b['max_velocity']))
        elif j.get('type')=='prismatic':
            assert name in ('Joint_q','Joint_h1','Joint_h2')
            if name.startswith('Joint_h'):
                sweeps[j.find('child').get('link')]=-.025*np.fromstring(j.find('axis').get('xyz'),sep=' ')
            j.set('type','fixed')
        if j.get('type')=='fixed':
            for field in ('axis','limit','mimic','dynamics'):
                for item in j.findall(field):j.remove(item)
    balls={}
    counts={'base_link':28,'link1':12,'link2':22,'link3':24,'link4':12,'link5':12,
            'link6':10,'link_j':32,'link_q':12,'link_h1':6,'link_h2':6}
    for link in list(t.findall('link')):
        name=link.get('name')
        if name in ('world','table'):t.remove(link);continue
        if name=='link_e':continue
        mesh=SRC/'meshes'/(name+'.STL')
        assert link.find('collision/geometry/mesh').get('filename').endswith('/'+mesh.name)
        assert all(float(x)==0. for v in link.find('collision/origin').attrib.values() for x in v.split())
        for part in link.iter('mesh'):part.set('filename',str(mesh))
        geom=trimesh.load_mesh(str(mesh),process=False)
        balls[name]=cover(geom,counts[name],sweeps.get(name,np.zeros(3)),name=='base_link')
    ignore={k:[] for k in balls}
    for pair in ET.parse(MOVE/'s360eco.srdf').iter('disable_collisions'):
        a,b=pair.get('link1'),pair.get('link2')
        if a in balls and b in balls:ignore[a].append(b)
    balls=refine_cover(t,balls,ignore)
    ET.indent(t)
    ET.ElementTree(t).write(OUT/'s360eco.urdf',encoding='utf-8',xml_declaration=True)
    kin=dict(urdf_path=str(OUT/'s360eco.urdf'),asset_root_path=str(SRC),base_link='base_link',
             tool_frames=['link_e'],collision_link_names=list(balls),collision_spheres=balls,
             collision_sphere_buffer=BUFFER, self_collision_buffer={k:0. for k in balls},
             self_collision_ignore=ignore,mesh_link_names=list(balls),lock_joints=None,
             cspace=dict(joint_names=JOINTS,default_joint_position=DEFAULT,
                         cspace_distance_weight=[1.]*6,null_space_weight=[1.]*6,
                         max_acceleration=1.,max_jerk=10.,position_limit_clip=.003))
    write(OUT/'s360eco.yml',{'robot_cfg':{'kinematics':kin}})
    size=table['collision_box_size_m']
    assert size==[.8,.8,.04] and abs(table['table_z_avg_m']+.041915)<1e-8
    box=dict(dims=size,pose=[0.,.52,table['table_z_avg_m']-size[2]/2,1.,0.,0.,0.])
    support=dict(dims=[.6,.6,.6],pose=[0.,0.,-.33,1.,0.,0.,0.])
    write(OUT/'scene.yml',dict(cuboid=dict(calibrated_work_table=box,pedestal=support)))
    sources=[SRC/'urdf/xacro/s360eco.xacro',MOVE/'joint_limits.yaml',MOVE/'s360eco.srdf',
             W/'grasp_pipeline/config/grasp_pipeline.yaml',*[SRC/'meshes'/(k+'.STL') for k in balls]]
    hashes={str(f):hashlib.sha256(f.read_bytes()).hexdigest() for f in sources}
    (OUT/'sources.json').write_text(json.dumps(hashes,indent=2))
    print('Collision spheres:',sum(map(len,balls.values())),{k:len(v) for k,v in balls.items()})
if __name__=='__main__':build()
