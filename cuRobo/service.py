"""Private request pipe. Only supports planning. No network, ROS or hardware actions."""
import json,sys,traceback,time,resource
from solver import GPU
from trajectory import plan,preview

def emit(msg):
    print("AXGPU "+json.dumps(msg,allow_nan=False,separators=(',',':')),flush=True)
def main():
    resource.setrlimit(resource.RLIMIT_CORE,(0,0))
    engine=GPU()
    try:
        # Compile both fixed-shape graphs using the model's example posture. These
        # warm-up results stay in the CUDA child. They cannot become an operator goal.
        q=engine.model.default
        joint=q.copy()
        joint[0]+=.04
        tcp=engine.model.tcp(q)
        tcp[0,3]+=.002
        t=time.monotonic()
        if '--grasp' in sys.argv:
            # Vision supplies flange IK for the active TCP. Only warm the
            # joint-space graph, without the simulator's preset TCP goal.
            engine.check_fk(q)
            engine.joint_path(q,joint)
        else:
            engine.solve(q,joint=joint)
            engine.solve(q,goals=[tcp])
        print('GPU graphs ready in %.1f s'%(time.monotonic()-t),file=sys.stderr,flush=True)
        emit({'ready':True})
        for line in sys.stdin:
            req=json.loads(line)
            try:
                start=time.monotonic()
                if req['op']=='preview':
                    output=preview(engine,req['data'])
                elif req['op']=='grasp_joint':
                    from scipy.interpolate import CubicSpline
                    import numpy as np
                    d=req['data']
                    x,source=engine.joint_path(d['start'],d['goal'])
                    t=np.arange(len(x))*0.025
                    curve=CubicSpline(t,x,bc_type='clamped')
                    output=dict(q=x.tolist(),vel=curve(t,1).tolist(),t_ms=(t*1000).tolist(),
                                names=engine.m.joint_names,source=source,plan_only=True)
                elif req['op']=='targets':
                    d=req['data']
                    output=plan(engine,d['start'],poses=d['poses'],speed=d['speed'])
                else:raise ValueError('不支持的规划请求')
                output['compute_ms']=round((time.monotonic()-start)*1000,1)
                emit({'plan':output})
            except ValueError as exc:
                emit({'error':str(exc)[:150]})
            except Exception:
                traceback.print_exc(file=sys.stderr)
                emit({'error':'GPU 计算失败，未生成轨迹','failed':True})
                break
    finally:engine.close()
if __name__=='__main__':main()
