"""GPU integration checks. No ROS publisher, execution client, sockets or IPC access."""
from solver import GPU
from trajectory import plan,retime
from geometry import NAMES,TCP
from pathlib import Path
import json,sys,time
import numpy as np
from scipy.spatial.transform import Rotation
sys.path.insert(0,str(Path.home()/'ESTUN_ros_ws'))
from tcp_calibration.kinematics import RobotModel

def run():
    gpu=GPU()
    try:
        m=gpu.model
        q=m.default.copy()
        robot=RobotModel()
        rng=np.random.default_rng(22)
        fk=[]
        for joint in [q,*rng.uniform(-1.8,1.8,size=(30,6))]:
            f=robot.fk(joint,'base_link','link6')
            f[:3,3]+=f[:3,:3]@TCP
            assert np.allclose(f,m.tcp(joint),atol=1e-8)
            fk.append(gpu.check_fk(joint))
        print('FK cross-check, max metres',max(fk))
        tests=[]
        for axis in range(6):
            for sign in (-1,1):
                end=q.copy();end[axis]+=np.deg2rad(sign*(3 if axis!=4 else 1))
                tests.append(('J%d%+d'%(axis+1,sign),dict(goal=end)))
        p=m.tcp(q)
        for ref in ['base','tool']:
            for axis in range(6):
                for sign in (-1,1):
                    end=p.copy()
                    d=(p[:3,:3] if ref=='tool' else np.eye(3))[:,axis%3]*sign
                    if axis<3:end[:3,3]+=.002*d
                    else:end[:3,:3]=Rotation.from_rotvec(np.deg2rad(.4)*d).as_matrix()@p[:3,:3]
                    tests.append((ref+' '+['X','Y','Z','Rx','Ry','Rz'][axis]+'%+d'%sign,dict(poses=[end])))
        end=p.copy();end[1,3]-=.006
        far=p.copy();far[0,3]=1.19
        tests.append(('goalset',dict(poses=[far,end])))
        report=[];dur=[];fail=[]
        for name,args in tests:
            started=time.monotonic()
            try:
                tr=plan(gpu,q,speed=5,**args)
                assert tr['points']<=85 and tr['t_ms'][0]==0 and tr['names']==NAMES
                assert tr['source']=='trajopt' and tr['plan_only']
                assert all(np.allclose(np.array(tr[k])[[0,-1]],0.) for k in ('v','a'))
                assert np.allclose(tr['q'][0],q,atol=1e-6) and np.all(np.diff(tr['t_ms'])>0)
                assert tr['peak_rad_s']<=.05
                if name=='goalset':assert tr['goal_index']==1
                if 'goal' in args:assert np.max(np.abs(tr['q'][-1]-args['goal']))<1e-6
                else:
                    target=args['poses'][tr['goal_index']]
                    assert np.linalg.norm(m.tcp(tr['q'][-1])-target)<2e-5
                ms=round(1000*(time.monotonic()-started),1)
                print('PASS',name,tr['points'],tr['ms'],tr['gpu_ms'],ms,flush=True)
                report.append((name,tr))
                dur.append(ms)
            except (AssertionError,ValueError) as e:
                print('FAIL',name,str(e),flush=True)
                fail.append(name)
        print('Results',len(report),'/',len(tests),'p50 ms',np.median(dur),'failed',fail)
        if report:
            example=dict(report[0][1],test_only=True)
            (Path(__file__).parent.parent/'run/cu-sample.json').write_text(json.dumps(example))
        assert not fail
        end=q.copy();end[2]-=.04
        long=retime(m,q+(end-q)*np.linspace(0,1,401)[:,None],5)
        assert long['points']==85
        (Path(__file__).parent.parent/'run/cu-85.json').write_text(json.dumps(dict(long,test_only=True)))
        print('Resampled 401 ->',long['points'])
    finally:gpu.close()
if __name__=='__main__':run()
