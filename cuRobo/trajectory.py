"""Resample, time-scale and review cuRobo trajectories. No outbound driver."""
import math
import numpy as np
from scipy.interpolate import BPoly, make_interp_spline
from scipy.spatial.transform import Rotation
from geometry import NAMES, LIMITS, require

def retime(model,path,speed):
    require(type(speed) is int and 1<=speed<=10,'预览速度必须在 1–10%')
    raw=np.asarray(path,dtype=float)
    require(raw.ndim==2 and 3<=len(raw)<=4096 and raw.shape[1]==6 and
            np.isfinite(raw).all() and (np.abs(raw)<LIMITS-.001).all(),'轨迹或关节范围无效')
    require(np.max(np.abs(raw[-1]-raw[0]))>1e-5,'目标与起点过近')
    # Preserve the timing ratios of the optimized shape, fit C2 rest-to-rest data
    # to the same six position / velocity / acceleration fields used by s360eco_comm.
    zero=np.zeros(6)
    limits=[(1,zero),(2,zero)]
    u0=np.linspace(0.,1.,len(raw))
    spline=make_interp_spline(u0,raw,k=5,bc_type=(limits,limits))
    count=min(max(12,len(raw)),85)
    u=np.linspace(0.,1.,count)
    q=spline(u); dq=spline(u,1); ddq=spline(u,2)
    q[[0,-1]]=raw[[0,-1]];dq[[0,-1]]=ddq[[0,-1]]=0.
    curve=BPoly.from_derivatives(u,np.stack([q,dq,ddq],axis=1))
    require(np.max(np.abs(curve(u0)-raw))<.0002,'85 点重采样偏差过大')
    # Derivative Bernstein coefficients bound each entire interval including extrema.
    v=float(np.max(np.abs(curve.derivative(1).c)))
    a=float(np.max(np.abs(curve.derivative(2).c)))
    j=float(np.max(np.abs(curve.derivative(3).c)))
    require(np.all(np.abs(curve.c)<LIMITS-.001),'插值可能超过关节限制')
    samples=max(4*(count-1),math.ceil(v/.003))
    require(samples<=1800,'这段轨迹过长，需缩小预演范围')
    dense=curve(np.linspace(0.,1.,samples+1))
    xyz=model.transforms(dense)['link_e'][:,:3,3]
    lin=np.max(np.linalg.norm(np.diff(xyz,axis=0),axis=1))*samples
    secs=1.02*max(.4,v/(.01*speed),math.sqrt(a/(.02*speed)),(j/(.2*speed))**(1/3),
                  lin/(.0025*speed))
    dt_ms=math.ceil(1000*secs/(count-1))
    span=dt_ms*(count-1)
    require(400<=span<=60000,'低速轨迹超过 60 秒，请缩小移动范围')
    t=np.arange(count)*dt_ms
    def f32(x):return x.astype(np.float32).astype(float)
    rows=np.stack([f32(q),f32(dq/(span*.001)),f32(ddq/(span*.001)**2)],axis=1)
    # Validate the actual rounded values. Sample points are spaced by <=0.003 rad.
    output=BPoly.from_derivatives(t*.001,rows)
    require(np.max(np.abs(output.derivative(1).c))<=speed*.010001 and
            np.max(np.abs(output.derivative(2).c))<=speed*.020001 and
            np.all(np.abs(output.c)<LIMITS-.001),'报文舍入后速度、加速度或位置越界')
    actual=output(np.linspace(0,span*.001,samples+1))
    require(np.max(np.abs(actual-dense))<1.e-5,'插值与原计划不一致')
    transforms,gap=model.validate(actual)
    return dict(names=NAMES,ms=span,t_ms=t.tolist(),q=rows[:,0].tolist(),v=rows[:,1].tolist(),
                a=rows[:,2].tolist(),speed=speed,points=count,min_gap_mm=round(gap[1]*1000,3),
                checked=len(actual),tcp_mm=np.round(transforms[-1,:3,3]*1000,4).tolist(),
                peak_rad_s=round(float(np.max(np.abs(output.derivative().c))),6))

def plan(gpu,start,*,goal=None,poses=None,speed=5):
    x,info=gpu.solve(start,joint=goal,goals=poses)
    result=retime(gpu.model,x,speed)
    return dict(result,**info,planner='NVIDIA cuRobo 0.9.0',plan_only=True)

def preview(gpu,data):
    require(isinstance(data,dict) and set(data)=={'start','goal','mode','speed'},'缺少预演条件')
    mode=data['mode']
    s,q=[np.asarray(data[k],dtype=float) for k in ('start','goal')]
    require(mode in ('joint','cart') and s.shape==q.shape==(6,) and np.isfinite([s,q]).all()
            and np.all(np.abs([s,q])<LIMITS-.001),'预演关节角度超限')
    require(np.max(np.abs(s-q))<=math.radians(35),'预演跨度超过 35°，请缩短距离')
    args={'goal':q} if mode=='joint' else {'poses':[gpu.model.tcp(q)]}
    result=plan(gpu,s,speed=data['speed'],**args)
    path=np.asarray(result['q'])
    require(np.max(np.abs(path[-1]-q))<.002,'逆解切换了关节构型，请缩小移动范围')
    require(np.all(path<=np.maximum(s,q)+.012) and np.all(path>=np.minimum(s,q)-.012),
            '规划轨迹偏离预演关节范围')
    return result
