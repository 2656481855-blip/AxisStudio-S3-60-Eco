"""Double-precision independent checks of the selected planner model, in SI units."""
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
from scipy.spatial.transform import Rotation
import yaml
import hashlib,json
DIR=Path(__file__).resolve().parent/'config'
NAMES=['Joint'+str(i) for i in range(1,7)]
LIMITS=np.array([2000.,2000.,2000.,2000.,2000.,2000.])  # int32-microrad headroom; not an angle stop
TCP=np.array([.0282,.00834,.25627])
def require(ok,reason):
    if not ok:raise ValueError(reason)
def matrix(origin):
    m=np.eye(4)
    m[:3,3]=np.fromstring(origin.get('xyz'),sep=' ')
    m[:3,:3]=Rotation.from_euler('xyz',np.fromstring(origin.get('rpy'),sep=' ')).as_matrix()
    return m

class Model:
    def __init__(self):
        self.config=yaml.safe_load((DIR/'s360eco.yml').read_text())['robot_cfg']['kinematics']
        self.scene=yaml.safe_load((DIR/'scene.yml').read_text())['cuboid']
        self.default=np.array(self.config['cspace']['default_joint_position'])
        self.parts=[]
        self.pairs=[]
        self.joints=[]
        tree=ET.parse(DIR/'s360eco.urdf')
        for j in tree.iter('joint'):
            i=NAMES.index(j.get('name')) if j.get('type')=='revolute' else None
            if i is not None:
                require(np.allclose(np.fromstring(j.find('axis').get('xyz'),sep=' '),[0,0,1]),'非预期关节轴')
            self.joints.append((j.find('parent').get('link'),j.find('child').get('link'),matrix(j.find('origin')),i))
        for name,balls in self.config['collision_spheres'].items():
            pts=np.array([b['center'] for b in balls])
            rad=np.array([b['radius'] for b in balls])+self.config['collision_sphere_buffer']
            ignore=self.config['self_collision_ignore']
            for other,_,_ in self.parts:
                if other not in ignore[name] and name not in ignore[other]:self.pairs.append((other,name))
            self.parts.append((name,pts,rad))
    def check_sources(self):
        for f,digest in json.loads((DIR/'sources.json').read_text()).items():
            require(hashlib.sha256(Path(f).read_bytes()).hexdigest()==digest,'模型或标定已更新，请重新生成规划配置')
    def transforms(self,path):
        p=np.atleast_2d(np.asarray(path,dtype=float))
        require(p.ndim==2 and p.shape[1]==6 and np.isfinite(p).all(),'轨迹包含无效关节数据')
        chain={'base_link':np.broadcast_to(np.eye(4),(len(p),4,4))}
        for parent,child,m,i in self.joints:
            f=chain[parent]@m
            if i is not None:
                rr=Rotation.from_euler('z',p[:,i]).as_matrix()
                f[:,:3,:3]=f[:,:3,:3]@rr
            chain[child]=f
        return chain
    def tcp(self,q):
        return self.transforms(q)['link_e'][0]
    def gaps(self,path):
        f=self.transforms(path)
        spheres={}
        for name,pts,r in self.parts:
            tr=f[name]
            w=pts@np.swapaxes(tr[:,:3,:3],1,2)+tr[:,None,:3,3]
            spheres[name]=(w,r)
            for k,box in self.scene.items():
                require(box['pose'][3:]==[1.,0.,0.,0.],'碰撞盒旋转未支持')
                d=np.maximum(np.abs(w-box['pose'][:3])-np.array(box['dims'])/2.,0.)
                yield (name,k),float(np.min(np.linalg.norm(d,axis=-1)-r))
        for a,b in self.pairs:
            u,ru=spheres[a];v,rv=spheres[b]
            dist=np.linalg.norm(u[:,:,None,:]-v[:,None,:,:],axis=-1)
            yield (a,b),float(np.min(dist-ru[:,None]-rv[None,:]))
    def validate(self,path):
        p=np.asarray(path,dtype=float)
        require(p.ndim==2 and 1<=p.shape[0]<=20000 and p.shape[1]==6 and np.isfinite(p).all()
                and np.all(np.abs(p)<LIMITS-.001),'关节数据无效或超限')
        tcps=self.transforms(p)['link_e']
        require(np.min(tcps[:,2,3])>=-.028,'TCP 接近桌面高度限制')
        worst=min((item for i in range(0,len(p),64) for item in self.gaps(p[i:i+64])),key=lambda g:g[1])
        require(worst[1]>.0001,'碰撞检查未通过 · '+' / '.join(worst[0]))
        return tcps,worst
if __name__=='__main__':
    m=Model()
    print(m.tcp(m.default))
    print(sorted(m.gaps([m.default]),key=lambda item:item[1])[:10])
