"""cuRobo V2 GPU planner. No ROS client, robot socket, queue, or execution path."""
from geometry import DIR, Model, NAMES, LIMITS, require
import time
import numpy as np
import torch
from curobo.motion_planner import MotionPlanner, MotionPlannerCfg
from curobo.types import JointState, GoalToolPose, Pose
from scipy.spatial.transform import Rotation
from scipy.optimize import least_squares

def tensor(x):
    return torch.as_tensor(np.ascontiguousarray(x),device='cuda:0',dtype=torch.float32)
def numpy(x):
    return x.detach().cpu().numpy().astype(np.float64,copy=True)

class GPU:
    def __init__(self):
        self.model=Model()
        self.model.check_sources()
        cfg=MotionPlannerCfg.create(
            robot=str(DIR/'s360eco.yml'),scene_model=str(DIR/'scene.yml'),max_goalset=4,
            num_ik_seeds=32,num_trajopt_seeds=4,enable_timeopt=False,
            optimizer_collision_activation_distance=.002,
            position_tolerance=.0008,orientation_tolerance=.005,interpolation_dt=.025,
            # Collision authority is the manufacturer's mesh model used by the
            # controller validator and MoveIt vendor URDF.  cuRobo's coarse
            # sphere cover is not a second, stricter collision standard; its
            # world-obstacle checks remain active.  Every planned path is still
            # checked by controller_path_check and MoveIt before acceptance.
            self_collision_check=False,enable_trajopt=True,graph_planner_algorithm='rrt',
            # cuRobo preallocates the RRT direct-edge buffer from its own joint
            # range. Keep a wide +/-100 rad planning range (controller jogging
            # has no practical angle stop) and size that buffer accordingly.
            graph_planner_resources_config={'graph_planner_resources': {
                'steer_buffer_size': 12000, 'cspace_similarity_threshold': 0.005,
                'sample_rejection_ratio': 10, 'feasibility_buffer_size': 2000,
                'sampler_seed': 0}},
            use_cuda_graph=True,random_seed=42)
        # The flag above reaches only the optimizer rollouts.  cuRobo's final
        # metrics rollout otherwise still applies its own coarse self-collision
        # spheres and would reject the manufacturer-clear pose.  The vendor
        # mesh FCL (controller validator + MoveIt vendor URDF) is the single
        # self-collision authority; disables only the residual self metric.
        for cost_cfg in cfg.trajopt_solver_config.core_cfg.metrics_rollout_config.get_cost_manager_configs():
            cost_cfg.disable_self_collision()
        self.m=MotionPlanner(cfg)
        require(list(self.m.joint_names)==NAMES,'关节名称顺序与项目不符')
    def close(self):
        self.m.destroy()
    def joints(self,q):
        return JointState.from_position(tensor(np.atleast_2d(q)),joint_names=NAMES)
    def check_fk(self,q):
        ref=self.model.tcp(q)
        tool=self.m.compute_kinematics(self.joints(q)).tool_poses
        p=numpy(tool.position).reshape(3)
        quat=numpy(tool.quaternion).reshape(4)
        R=Rotation.from_quat(quat[[1,2,3,0]]).as_matrix()
        require(np.linalg.norm(p-ref[:3,3])<.000001 and np.max(np.abs(R-ref[:3,:3]))<.00001,
                'GPU 与原模型正运动学不一致')
        return float(np.linalg.norm(p-ref[:3,3]))
    def solve(self,start,*,joint=None,goals=None):
        require((joint is None)!=(goals is None),'目标类型错误')
        q=np.asarray(start,dtype=float)
        self.model.validate([q])
        self.check_fk(q)
        s=self.joints(q)
        t=time.monotonic()
        idx=0
        if goals is not None:
            g=np.asarray(goals,dtype=float)
            require(g.ndim==3 and 1<=len(g)<=4 and g.shape[1:]==(4,4)
                    and np.all(np.isfinite(g)) and np.allclose(g[:,3,:],[0.,0.,0.,1.])
                    and np.allclose(np.linalg.det(g[:,:3,:3]),1.,atol=1e-6)
                    and np.allclose(g[:,:3,:3]@g[:,:3,:3].transpose(0,2,1),np.eye(3),atol=1e-6)
                    and np.all(g[:,2,3]>=-.028) and np.max(np.abs(g[:,:3,3]))<1.3,'TCP 目标不合规')
            # Keep one fixed graph shape across joint, single-target and goalset requests.
            # Duplicates are identical alternatives. No new targets are introduced.
            padded=g[np.arange(4)%len(g)]
            qq=Rotation.from_matrix(padded[:,:3,:3]).as_quat()[:,[3,0,1,2]]
            pose=Pose(position=tensor(padded[:,:3,3]),quaternion=tensor(qq))
            goal=GoalToolPose.from_poses({'link_e':pose},num_goalset=4)
            ik=self.m.ik_solver.solve_pose(goal,current_state=s,return_seeds=8)
            solutions=numpy(ik.solution).reshape(-1,6)
            valid=solutions[numpy(ik.success).reshape(-1).astype(bool)]
            require(len(valid)>0,'cuRobo 逆解失败，请换方向或减小位移')
            seed=min(valid,key=lambda v:np.linalg.norm(v-q))
            approx=self.model.tcp(seed)
            distances=np.linalg.norm(g[:,:3,3]-approx[:3,3],axis=1)
            distances+=.2*Rotation.from_matrix(g[:,:3,:3]@approx[:3,:3].T).magnitude()
            idx=int(np.argmin(distances))
            def residual(v):
                p=self.model.tcp(v)
                r=Rotation.from_matrix(p[:3,:3]@g[idx,:3,:3].T).as_rotvec()
                return np.r_[p[:3,3]-g[idx,:3,3],.25*r]
            polish=least_squares(residual,seed,max_nfev=12,gtol=1e-11,
                bounds=(np.maximum(-LIMITS+.001,seed-.015),np.minimum(LIMITS-.001,seed+.015)))
            require(np.linalg.norm(polish.fun)<1.e-6,'候选逆解精度不足')
            joint=polish.x
        self.model.validate([joint])
        x,source=self.joint_path(q,joint)
        if goals is not None:
            end=self.model.tcp(x[-1])
            err_p=np.linalg.norm(g[:,:3,3]-end[:3,3],axis=1)
            err_r=Rotation.from_matrix(g[:,:3,:3]@end[:3,:3].T).magnitude()
            require(err_p[idx]<=.001 and err_r[idx]<=.006,'TCP 终点偏差超限')
        return x,dict(gpu_ms=round((time.monotonic()-t)*1000,2),source=source,
                      goal_index=idx,raw_points=len(x))

    def joint_path(self,q,joint):
        # Joint-only interface. The caller solves IK for its active tool and
        # validates the transmitted curves with the controller's STL model.
        q,joint=np.asarray(q,dtype=float),np.asarray(joint,dtype=float)
        require(q.shape==joint.shape==(6,) and np.isfinite([q,joint]).all()
                and (np.abs([q,joint])<LIMITS-.001).all(),'cuRobo 关节起点或终点无效')
        s=self.joints(q)
        # cuRobo numbers attempts from zero. Retry with RRT seeds on attempt 1.
        result=self.m.plan_cspace(self.joints(joint),s,max_attempts=2,enable_graph_attempt=1)
        require(result is not None and bool(result.success.reshape(-1)[0].item()),'cuRobo 未找到通过约束的轨迹')
        traj=result.get_interpolated_plan()
        require(list(traj.joint_names)==NAMES,'cuRobo 输出关节顺序错误')
        x=numpy(traj.position)
        require(x.ndim in (2,3,4) and x.shape[-1]==6 and np.prod(x.shape[:-2])==1,'返回了多条候选轨迹')
        x=x.reshape(-1,6)
        if result.interpolated_last_tstep is not None:
            n=int(result.interpolated_last_tstep.reshape(-1)[0].item())
            require(0<n<=len(x),'无效的轨迹长度')
            x=x[:n]
        require(len(x)>1 and np.isfinite(x).all() and (np.abs(x)<LIMITS-.001).all(),'GPU 轨迹无效')
        require(np.max(np.abs(q-x[0]))<.00002,'起始位置不一致')
        x[0]=q
        require(np.max(np.abs(x[-1]-joint))<.0005,'关节终点偏差超限')
        x[-1]=joint
        return x,str(result.trajectory_source)

if __name__=='__main__':
    import traceback
    gpu=GPU()
    try:
        q=gpu.model.default
        print('FK error (m)',gpu.check_fk(q))
        for case in ['joint','tcp','goalset','joint']:
            end=q.copy();end[0]+=.12
            p=gpu.model.tcp(q); p[0,3]+=.01
            args={'joint':dict(joint=end),'tcp':dict(goals=[p]),
                  'goalset':dict(goals=[p,gpu.model.tcp(end)])}[case]
            try:
                x,info=gpu.solve(q,**args)
                print('PASS',case,info,np.round(x[-1]-q,6),gpu.model.validate(x)[1],flush=True)
            except Exception:
                traceback.print_exc()
    finally:gpu.close()
