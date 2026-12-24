"""JSONL planning-only adapter for Heatmap-grasp v2.0.

Strategy source (unmodified checkout in ../Heatmap-grasp-reference):
https://github.com/ldy2310399435/Heatmap-grasp/blob/d746a4e7121e07c4361901240543d968248813e6/grasp_pipeline/estun_motion_interface.py

No robot execution action, controller connection, gripper publisher, or fallback
joint pose exists here. All starts come from the caller's measured q_rad.
ROS imports are lazy so strategy tests run without ROS or any network activity.
"""
from __future__ import annotations

import argparse
import contextlib
import copy
import importlib.util
import json
import math
import os
from pathlib import Path
import sys
import threading
import time

import numpy as np
import grasp_depth

WEB_DIR = str(Path(__file__).resolve().parents[1]/'web')
if WEB_DIR not in sys.path:
    sys.path.insert(0, WEB_DIR)
from grasp_orientations import orientations


SOURCE_COMMIT = "d746a4e7121e07c4361901240543d968248813e6"
REFERENCE = Path(__file__).resolve().parents[2] / "Heatmap-grasp-reference"
JOINT_ORDER = ("Joint1", "Joint2", "Joint3", "Joint4", "Joint5", "Joint6")
GRIPPER_DUMMY_JOINTS = ("Joint_q", "Joint_h1", "Joint_h2")
BIG_ARM_WEIGHTS = (3.0, 2.5, 2.0, 1.0, 1.0, 2.5)


def weighted_motion(q, start):
    return sum(abs(q[j]-start[j])*BIG_ARM_WEIGHTS[j] for j in range(6))


def six(value, name="q_rad"):
    a = np.asarray(value, dtype=float)
    if a.shape != (6,) or not np.isfinite(a).all():
        raise ValueError(f"{name}必须是6个有限弧度值")
    return a.tolist()


def load_original(source_root=REFERENCE):
    source_root = Path(source_root).resolve()
    sys.path.insert(0, str(source_root / "tcp_calibration"))
    spec = importlib.util.spec_from_file_location(
        "axis_hggd_original_core", source_root / "grasp_pipeline" / "grasp_core.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def reverse_path(points):
    """Exact time reversal of the FULL approach trajectory, without decimation.

Positions are unchanged; velocity changes sign and acceleration does not.
The sender may globally retime this path together with its derivatives.
"""
    if not points:
        return []
    end = float(points[-1]["time_ms"])
    return [dict(q=list(p["q"]), time_ms=end-float(p["time_ms"]),
                 vel=[-float(v) for v in p["vel"]], acc=list(p["acc"]))
            for p in reversed(points)]


def interpolated_nodes(nodes, sample_period_us=10000):
    """Sample the sender's actual cubic Hermite q/v, including every endpoint."""
    if not isinstance(nodes, list) or not nodes:
        raise ValueError("nodes不能为空")
    period = int(sample_period_us)
    if period <= 0:
        raise ValueError("sample_period_us必须大于0")
    checked = []
    for node in nodes:
        stamp = node.get("t_us")
        if isinstance(stamp, bool) or not isinstance(stamp, (int, float)) or not math.isfinite(stamp) or stamp < 0:
            raise ValueError("t_us必须是非负有限时间")
        if checked and stamp <= checked[-1][0]:
            raise ValueError("nodes时间必须严格递增")
        checked.append((float(stamp), np.asarray(six(node.get("q")), dtype=float),
                        np.asarray(six(node.get("v"), "v"), dtype=float)))
    yield checked[0][0], checked[0][1].tolist()
    for (t0, q0, v0), (t1, q1, v1) in zip(checked, checked[1:]):
        duration = (t1-t0)/1e6
        count = max(1, math.ceil((t1-t0)/period))
        for i in range(1, count+1):
            u = i/count
            q = ((2*u**3-3*u*u+1)*q0 + (u**3-2*u*u+u)*duration*v0 +
                 (-2*u**3+3*u*u)*q1 + (u**3-u*u)*duration*v1)
            yield t0+(t1-t0)*u, q.tolist()


class Planner:
    """Original candidate/tilt/symmetry strategy with an injectable ROS backend."""
    def __init__(self, backend, config, core):
        self.backend, self.cfg, self.core = backend, copy.deepcopy(config), core
        self.robot_model = core.RobotModel()
        self.tcp, _ = core.calibration_transforms(config)
        self.tcp_flange = np.linalg.inv(self.tcp)
        from controller_collision_model import model_description
        _, _, controller_model = model_description()
        self.boxes = controller_model.boxes
        self.bounds = [(-float(limit)+.003+1e-9, float(limit)-.003-1e-9)
                       for limit in controller_model.limits]

    def _surface(self, position, rotation):
        # The old plane belongs to a finite worktop. Include the open fingers
        # when deciding if a tilted tool still overhangs that worktop.
        reach = np.abs(rotation[:2, :2]) @ grasp_depth.TIP_HALF
        return max((float(center[2]+half[2]) for center, half in self.boxes
                    if np.all(np.abs(position[:2]-center[:2]) <= half[:2]+reach)),
                   default=None)

    def _surface_error(self, tcp, profile):
        table = self._surface(tcp[:3, 3], tcp[:3, :3])
        if table is not None:
            drop = np.abs(tcp[2,:2]) @ grasp_depth.TIP_HALF
            if tcp[2,3]-drop < table+.005:
                return '指尖与工作台或底座间隙不足'
        if grasp_depth.near_table(profile, tcp, table):
            return '指尖与实测支撑面间隙不足'
        return None

    def _nearest_periodic(self, q, anchor):
        """360-degree joint representations only; 180-degree tool symmetry needs IK."""
        result = []
        for value, start, (lo, hi) in zip(six(q), anchor, self.bounds):
            low = math.ceil((lo-value)/(2*math.pi))
            high = math.floor((hi-value)/(2*math.pi))
            options = [value+2*math.pi*k for k in range(low, high+1)]
            if not options:
                return None
            result.append(min(options, key=lambda x: abs(x-start)))
        return result

    def _seeds(self, start, related=()):
        """Bounded multistart, including the short wrist branch of a known solution."""
        seeds = []
        for base in [start, *related]:
            for offset in (0., -math.pi, math.pi):
                q = list(base)
                q[5] += offset
                seeds.append(q)
            for offset in (-math.pi, math.pi):
                q = list(base)
                q[3] += offset
                q[4] = -q[4]
                q[5] += offset
                seeds.append(q)
        unique = {}
        for q in seeds:
            q = self._nearest_periodic(q, start)
            if q is not None:
                unique.setdefault(tuple(round(x, 7) for x in q), q)
        return list(unique.values())

    def _solutions(self, seeds, pose, anchor, known=(), tried=None):
        # A numerical IK service does not enumerate all mathematical solutions.
        # Retain the lower weighted cost when merging near-identical solutions.
        solutions = {tuple(round(x, 7) for x in q): q for q in known}
        tried = set() if tried is None else tried
        for seed in seeds:
            key = tuple(round(x, 7) for x in seed)
            if key in tried:
                continue
            tried.add(key)
            raw = self.backend.solve_ik(seed, pose)
            if raw is None:
                continue
            q = self._nearest_periodic(raw, anchor)
            if q is None:
                continue
            if not np.allclose(raw, q, atol=1e-9, rtol=0):
                if not self.backend.state_valid(q)["valid"]:
                    continue
            near = next((key for key, other in solutions.items()
                         if max(abs(a-b) for a, b in zip(q, other)) < .005), None)
            if near is None:
                solutions[tuple(round(x, 7) for x in q)] = q
            elif weighted_motion(q, anchor) < weighted_motion(solutions[near], anchor):
                solutions[near] = q
        return list(solutions.values())

    def _pose(self, rotation, position):
        return self.core.pose_dict_from_matrix(self.core.make_transform(rotation, position))

    def _flange(self, rotation, position):
        return self.core.pose_dict_from_matrix(
            self.core.make_transform(rotation, position) @ self.tcp_flange)

    @staticmethod
    def _failed(message, stages=None):
        return dict(ok=False, message=message, stages=stages or [], segments=[], plan_only=True,
                    source_commit=SOURCE_COMMIT)

    def plan(self, q_rad, candidates, return_q=None, *, fixed_pose=False):
        q0 = six(q_rad)
        photo = six(return_q if return_q is not None else q0, "拍照位")
        if not isinstance(candidates, list) or not candidates:
            return self._failed("无有效抓姿候选")
        self.backend.prepare_scene(self.cfg, self.core)
        choices = []
        attempts = dict(pregrasp_ik_failed=0, pregrasp_wrist_rejected=0,
                        grasp_ik_failed=0, grasp_wrist_rejected=0, branch_jump_rejected=0)
        if hasattr(self.backend, "ik_failures"):
            self.backend.ik_failures.clear()
        for index, candidate in enumerate(candidates[:1] if fixed_pose else candidates[:8]):
            pos = np.asarray(candidate["tcp_grasp"]["xyz_m"], dtype=float)
            pre = np.asarray(candidate["tcp_pregrasp"]["xyz_m"], dtype=float)
            matrix = np.asarray(candidate["tcp_grasp"]["matrix"], dtype=float)
            if (pos.shape != (3,) or pre.shape != (3,) or matrix.shape != (4, 4) or
                    not all(np.isfinite(x).all() for x in (pos, pre, matrix))):
                raise ValueError("候选TCP必须含有限米制xyz_m和4×4 matrix")
            axes = list(orientations(matrix.tolist()))
            if fixed_pose:
                axes = axes[:1]
            backoff = float(np.linalg.norm(pre-pos))
            max_tilt = self.cfg.get('gripper_z_efg_c50', {}).get('max_tilt_from_down_deg', 55.)
            depths = []
            for tilt, basis in axes:
                if depths and tilt > max_tilt:
                    continue
                rotation = np.array(basis, dtype=float)
                table = self._surface(pos, rotation)
                options = list(grasp_depth.options(candidate, rotation, table))
                depths.append((tilt, rotation, options))
            # Compare all directions at the fitted depth before considering
            # backup depths. Otherwise shorter travel can reward missing the object.
            for depth_index in range(max(len(d[2]) for d in depths)):
                alternatives = []
                for tilt, rotation, options in depths:
                    if depth_index >= len(options):
                        continue
                    pos, fit = options[depth_index]
                    pre = pos-rotation[:, 2]*backoff
                    limit = math.radians(float(self.cfg["safety"].get("max_j6_delta_deg", 100.)))
                    variants = []
                    for flip in ((0,) if fixed_pose else (0, 180)):
                        rotated = rotation @ np.diag([-1., -1., 1.]) if flip else rotation
                        pre_flange = self._flange(rotated, pre)
                        tried = set()
                        solutions = self._solutions(self._seeds(q0), pre_flange, q0, tried=tried)
                        variants.append(dict(flip=flip, rotation=rotated, pose=pre_flange,
                                             solutions=solutions, tried=tried))
                    # Even an over-limit +160-degree solution supplies a -20-degree
                    # seed for the equivalent TCP orientation. Do this BEFORE filtering.
                    initial_solutions = [q for v in variants for q in v["solutions"]]
                    for variant in variants:
                        variant["solutions"] = self._solutions(
                            self._seeds(q0, initial_solutions), variant["pose"], q0,
                            variant["solutions"], variant["tried"])
                        flip, rotated = variant["flip"], variant["rotation"]
                        if not variant["solutions"]:
                            attempts["pregrasp_ik_failed"] += 1
                            continue
                        grasp_flange = self._flange(rotated, pos)
                        for q_pre in variant["solutions"]:
                            if abs(q_pre[5]-q0[5]) > limit:
                                attempts["pregrasp_wrist_rejected"] += 1
                                continue
                            grasp_solutions = self._solutions(self._seeds(q_pre), grasp_flange, q_pre)
                            if not grasp_solutions:
                                attempts["grasp_ik_failed"] += 1
                            for q_grasp in grasp_solutions:
                                if abs(q_grasp[5]-q0[5]) > limit:
                                    attempts["grasp_wrist_rejected"] += 1
                                    continue
                                if max(abs(q_grasp[j]-q_pre[j]) for j in range(6)) > .85:
                                    attempts["branch_jump_rejected"] += 1
                                    continue
                                cost = weighted_motion(q_pre, q0)
                                alternatives.append((cost, (dict(candidate, depth_fit=fit), index+1, tilt, flip, q_pre, grasp_flange, rotated, pos, pre)))
                                break
                best = None
                for _, choice in sorted(alternatives, key=lambda item: item[0]):
                    result = self._plan_choice(q0, choice, photo,
                                               best['motion_cost'] if best else math.inf)
                    if result is None:  # Full trajectory costs more than a verified one.
                        continue
                    if result['ok']:
                        best = result
                    else:
                        choices.append(result)
                if best:
                    return best
        if choices:
            result = choices[-1]
            result['message'] = '可达抓姿未形成可上传的完整路径：'+result['message']
            result['path_failures'] = [c['message'] for c in choices[:-1]]
        else:
            result = self._failed("候选的等效抓姿搜索未找到同时满足逆解、J6转角和接近连续性的解")
        if fixed_pose:
            result['message'] = ('所选抓姿保持原方向，仅沿工具 Z 轴调整深度。' +
                                 (result['message'] if choices else '未找到满足逆解、腕部转角和接近连续性的路径，请另选抓姿。'))
        result.update(attempts=attempts, ik_failures=getattr(self.backend, "ik_failures", []))
        return result

    def _plan_choice(self, q0, chosen, photo, best_cost=math.inf):
        candidate, rank, tilt, flip, q_pre, grasp_flange, rotation, pos, pre = chosen
        stages = []
        s1 = self.backend.plan_joint("1_PREGRASP", q0, q_pre)
        stages.append(s1)
        if not s1["ok"]:
            return self._failed("1_PREGRASP失败："+s1.get("error", "规划失败"), stages)
        s2 = self.backend.plan_cartesian("2_APPROACH", s1["end_q"], grasp_flange)
        stages.append(s2)
        if not s2["ok"]:
            return self._failed("2_APPROACH失败："+s2.get("error", "规划失败"), stages)
        # A partial Cartesian path must never be reported as reaching the grasp.
        # The original accepted fraction >= .90; require MoveIt's complete path.
        if not math.isfinite(s2.get("fraction", float("nan"))) or s2["fraction"] < 1.0:
            return self._failed("2_APPROACH未到终点：笛卡尔路径不完整", stages)
        lift = reverse_path(s2["raw_points"])
        if not lift:
            return self._failed("2_APPROACH未返回轨迹", stages)
        s3 = dict(stage="3_LIFT", ok=True, plan_ms=0., raw_waypoints=len(lift),
                  raw_points=lift, end_q=list(lift[-1]["q"]), note="接近完整轨迹原路反向抬起")
        stages.append(s3)
        s4 = self.backend.plan_joint("4_RETURN_CAPTURE", s3["end_q"], photo)
        stages.append(s4)
        if not s4["ok"]:
            return self._failed("返回拍照位失败："+s4.get("error", "规划失败"), stages)

        # Score actual joint travel including approach, reverse lift and return.
        # A detour can cost more than suggested by endpoint IK alone.
        previous = q0
        cost = 0.
        wrist_limit = math.radians(self.cfg['safety'].get('max_j6_delta_deg', 100.))
        for stage in stages:
            for point in stage["raw_points"]:
                q = point['q']
                if abs(q[5]-q0[5]) > wrist_limit:
                    return self._failed(stage['stage']+'轨迹超过 J6 转角范围', stages)
                cost += weighted_motion(q, previous)
                previous = q
        if cost >= best_cost-1e-9:
            return None

        # The deployed receiver additionally verifies every interpolated interval.
        profile = candidate.get('depth_profile')
        for stage in stages:
            if not stage["raw_points"]:
                return self._failed(stage["stage"]+"未返回轨迹", stages)
            for point in stage["raw_points"]:
                tcp = self.robot_model.fk(point["q"], "base_link", "link6") @ self.tcp
                error = self._surface_error(tcp, profile)
                if error:
                    return self._failed(stage['stage']+error, stages)
        if hasattr(self.backend, 'validate_native'):
            from hggd_trajectory import convert_segments
            for phase in (stages[:2], stages[2:]):
                try:
                    nodes = convert_segments(phase)
                except ValueError as exc:
                    return self._failed(phase[0]['stage']+'轨迹适配失败：'+str(exc), stages)
                check = self.backend.validate_native(nodes)
                if not check.get('valid'):
                    return self._failed(check['message'], stages)
                # Check the in-between positions before committing to this
                # candidate, so a poor fit can still fall back to its old Z.
                for _, q in interpolated_nodes(nodes):
                    tcp = self.robot_model.fk(q, "base_link", "link6") @ self.tcp
                    if abs(q[5]-q0[5]) > wrist_limit:
                        return self._failed('插值轨迹超过 J6 转角范围', stages)
                    error = self._surface_error(tcp, profile)
                    if error:
                        return self._failed('插值轨迹'+error, stages)
        selected = copy.deepcopy(candidate)
        selected.update(tcp_grasp=self._pose(rotation, pos), tcp_pregrasp=self._pose(rotation, pre),
                        tcp_lift=self._pose(rotation, pre), flange_lift=self._flange(rotation, pre),
                        tilt_from_down_deg=tilt,
                        flange_grasp=grasp_flange, flange_pregrasp=self._flange(rotation, pre))
        return dict(ok=True, plan_only=True, source_commit=SOURCE_COMMIT, start_q=q0,
                    selected_candidate_rank=rank, selected_candidate=selected, motion_cost=cost,
                    tilt_deg=tilt, flip_deg=flip, max_j6_delta_deg=self.cfg["safety"].get("max_j6_delta_deg", 100.),
                    target_tcp_mm=(pos*1000).tolist(), pregrasp_tcp_mm=(pre*1000).tolist(),
                    message=f"规划成功（候选#{rank}，前倾{tilt}°，{flip}°对称）",
                    stages=[{k: v for k, v in s.items() if k != "raw_points"} for s in stages],
                    segments=[dict(stage=s["stage"], raw_points=s["raw_points"]) for s in stages],
                    timing="cuRobo 关节路径与 MoveIt 直线接近；发送适配须保留空间路径并独立处理控制器点数/速度")

    def validate_nodes(self, nodes, sample_period_us=10000, depth_profile=None):
        if hasattr(self.backend, 'validate_native'):
            native = self.backend.validate_native(nodes)
            if not native.get('valid'):
                return dict(native, plan_only=True, checked_points=0, checker='controller Program::append')
        # Materialize/validate first, before querying a planning service.
        samples = list(interpolated_nodes(nodes, sample_period_us))
        self.backend.prepare_scene(self.cfg, self.core)
        for i, (stamp, q) in enumerate(samples):
            result = self.backend.state_valid(q)
            if not result["valid"]:
                return dict(valid=False, clear=False, plan_only=True, checked_points=i+1,
                            time_s=stamp/1e6, contacts=result.get("contacts", []),
                            message="最终插值轨迹未通过MoveIt碰撞/关节状态检查")
            tcp = self.robot_model.fk(q, "base_link", "link6") @ self.tcp
            error = self._surface_error(tcp, depth_profile)
            if error:
                return dict(valid=False, clear=False, plan_only=True, checked_points=i+1,
                            time_s=stamp/1e6, message="最终插值轨迹"+error)
        return dict(valid=True, clear=True, plan_only=True, source_commit=SOURCE_COMMIT,
                    checked_points=len(samples), input_nodes=len(nodes), sample_period_us=int(sample_period_us),
                    checker="controller Program::append + MoveIt controller-derived collision scene",
                    message="最终发送轨迹通过控制器同源校验和MoveIt碰撞检查")


class RosBackend:
    """cuRobo joint plans with MoveIt IK, Cartesian approach and scene validation."""
    def __init__(self, config):
        import rclpy
        sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
        from cuRobo.client import Planner as GPUPlanner
        from rclpy.executors import MultiThreadedExecutor
        from moveit_msgs.srv import ApplyPlanningScene, GetCartesianPath, GetPositionIK, GetStateValidity

        self.rclpy, self.cfg = rclpy, config
        self.ik_failures = []
        rclpy.init(args=[])
        self.node = rclpy.create_node("axis_hggd_plan_worker")
        self.gpu = GPUPlanner(grasp=True)
        self.gpu.start()
        self.ik = self.node.create_client(GetPositionIK, "/compute_ik")
        self.cart = self.node.create_client(GetCartesianPath, "/compute_cartesian_path")
        self.scene = self.node.create_client(ApplyPlanningScene, "/apply_planning_scene")
        self.validity = self.node.create_client(GetStateValidity, "/check_state_validity")
        self.executor = MultiThreadedExecutor(num_threads=2)
        self.executor.add_node(self.node)
        self.thread = threading.Thread(target=self.executor.spin, daemon=True)
        self.thread.start()

    @staticmethod
    def _wait(future, timeout):
        event = threading.Event()
        future.add_done_callback(lambda _future: event.set())
        if not event.wait(timeout):
            raise TimeoutError("MoveIt规划响应超时")
        return future.result()

    @staticmethod
    def _state(q):
        from moveit_msgs.msg import RobotState
        from sensor_msgs.msg import JointState
        return RobotState(joint_state=JointState(name=list(JOINT_ORDER)+list(GRIPPER_DUMMY_JOINTS),
                                                position=six(q)+[0.,0.,0.]))

    @staticmethod
    def _pose(value):
        from geometry_msgs.msg import Pose
        p = Pose()
        p.position.x, p.position.y, p.position.z = map(float, value["xyz_m"])
        p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w = map(float, value["quat_xyzw"])
        return p

    @staticmethod
    def _points(traj):
        names = list(traj.joint_names)
        if not all(name in names for name in JOINT_ORDER):
            raise ValueError("MoveIt轨迹缺少Joint1..Joint6")
        indexes = [names.index(name) for name in JOINT_ORDER]
        out = []
        for p in traj.points:
            q = six([p.positions[j] for j in indexes], "MoveIt关节角")
            v = [float(p.velocities[j]) for j in indexes] if len(p.velocities) > max(indexes) else [0.]*6
            a = [float(p.accelerations[j]) for j in indexes] if len(p.accelerations) > max(indexes) else [0.]*6
            t = p.time_from_start.sec*1000.+p.time_from_start.nanosec/1e6
            if not all(math.isfinite(x) for x in [t, *v, *a]):
                raise ValueError("MoveIt轨迹时间或导数不是有限值")
            if t < 0 or (out and t <= out[-1]["time_ms"]):
                raise ValueError("MoveIt未返回严格递增的轨迹时间；需要原MoveIt重新计时，未删点或伪造到达")
            out.append(dict(q=q, time_ms=t, vel=v, acc=a))
        return out

    def prepare_scene(self, config, core):
        from geometry_msgs.msg import Pose
        from moveit_msgs.msg import LinkPadding, CollisionObject
        from moveit_msgs.srv import ApplyPlanningScene
        from shape_msgs.msg import SolidPrimitive
        if not self.scene.wait_for_service(timeout_sec=15.):
            raise RuntimeError("MoveIt /apply_planning_scene未在线")
        from vendor_collision_model import model_description
        _, _, model = model_description()
        request = ApplyPlanningScene.Request()
        request.scene.is_diff = True
        # Original URDF contains the pedestal. Retain the existing calibrated
        # work table; replacing robot surfaces must not remove that obstacle.
        center,half=model.boxes[0]
        table=CollisionObject()
        table.header.frame_id=config['frames']['base_frame']
        table.id,table.operation='calibrated_work_table',CollisionObject.ADD
        pose=Pose();pose.position.x,pose.position.y,pose.position.z=map(float,center)
        pose.orientation.w=1.
        table.primitives=[SolidPrimitive(type=SolidPrimitive.BOX,dimensions=list(map(float,half*2)))]
        table.primitive_poses=[pose]
        request.scene.world.collision_objects=[table]
        request.scene.link_padding = [LinkPadding(link_name=name, padding=0.) for name in model.names]
        response = self._wait(self.scene.call_async(request), 3.)
        if not response.success:
            raise RuntimeError("MoveIt未应用原始网格碰撞场景")

    @staticmethod
    def validate_native(nodes):
        from controller_path_check import validate
        return validate(nodes)

    def state_valid(self, q):
        from moveit_msgs.srv import GetStateValidity
        if not self.validity.wait_for_service(timeout_sec=2.):
            raise RuntimeError("MoveIt /check_state_validity未在线")
        req = GetStateValidity.Request()
        req.robot_state = self._state(q)
        req.group_name = str(self.cfg["safety"]["planning_group"])
        response = self._wait(self.validity.call_async(req), 2.)
        return dict(valid=bool(response.valid), contacts=[dict(body1=c.contact_body_1, body2=c.contact_body_2,
                                                             depth_m=c.depth) for c in response.contacts])

    def solve_ik(self, seed, flange):
        from moveit_msgs.srv import GetPositionIK
        if not self.ik.wait_for_service(timeout_sec=2.):
            raise RuntimeError("MoveIt /compute_ik未在线")
        req = GetPositionIK.Request()
        req.ik_request.group_name = str(self.cfg["safety"]["planning_group"])
        req.ik_request.ik_link_name = "link6"
        req.ik_request.avoid_collisions = True
        req.ik_request.timeout.nanosec = 100_000_000
        req.ik_request.robot_state = self._state(seed)
        req.ik_request.pose_stamped.header.frame_id = self.cfg["frames"]["base_frame"]
        req.ik_request.pose_stamped.pose = self._pose(flange)
        response = self._wait(self.ik.call_async(req), 2.)
        if int(response.error_code.val) != 1:
            self.ik_failures.append(dict(error_code=int(response.error_code.val),
                                         flange_xyz_m=list(flange["xyz_m"])))
            return None
        state = response.solution.joint_state
        named = dict(zip(state.name, state.position))
        if not all(name in named for name in JOINT_ORDER):
            raise ValueError("MoveIt逆解缺少Joint1..Joint6")
        return six([named[name] for name in JOINT_ORDER], "MoveIt逆解")

    def plan_joint(self, stage, start, goal_q):
        from hggd_trajectory import _limits, BASE_SPEED, MAX_ACCEL
        before = time.monotonic()
        try:
            result = self.gpu.call('grasp_joint', dict(start=six(start), goal=six(goal_q)))
            if result.get('plan_only') is not True or tuple(result['names']) != JOINT_ORDER:
                raise ValueError('cuRobo 返回关节顺序或规划标记无效')
            times = result['t_ms']
            if (len(times) < 2 or len(times) != len(result['q']) or len(times) != len(result['vel'])
                    or times[0] != 0 or not np.isfinite(times).all()):
                raise ValueError('cuRobo 轨迹时间无效')
            nodes = [dict(q=six(q), v=six(v), t_us=round(t*1000))
                     for q, v, t in zip(result['q'], result['vel'], times)]
            if nodes[0]['q'] != list(start) or nodes[-1]['q'] != list(goal_q):
                raise ValueError('cuRobo 轨迹端点与逆解不符')
            nodes[0]['v'] = nodes[-1]['v'] = [0.]*6
            # Retime this segment separately so the GPU timing does not
            # unnecessarily stretch the straight Cartesian approach.
            speed, accel = _limits(nodes)
            scale = max(1., speed/BASE_SPEED, math.sqrt(accel/MAX_ACCEL))
            points = [dict(q=n['q'], vel=[v/scale for v in n['v']],
                           time_ms=n['t_us']*scale/1000) for n in nodes]
        except ValueError as exc:
            if self.gpu.status != 'ready':
                raise
            return dict(stage=stage, ok=False, error=str(exc))
        return dict(stage=stage, ok=True, planner='cuRobo', source=result['source'], gpu_ms=result['compute_ms'],
                    raw_points=points, end_q=points[-1]['q'], raw_waypoints=len(points),
                    plan_ms=round((time.monotonic()-before)*1000,1))

    def plan_cartesian(self, stage, start, flange):
        from moveit_msgs.srv import GetCartesianPath
        before = time.monotonic()
        if not self.cart.wait_for_service(timeout_sec=2.):
            return dict(stage=stage, ok=False, error="MoveIt /compute_cartesian_path未在线")
        req = GetCartesianPath.Request()
        req.header.frame_id = self.cfg["frames"]["base_frame"]
        req.header.stamp = self.node.get_clock().now().to_msg()
        req.group_name = str(self.cfg["safety"]["planning_group"])
        req.link_name, req.max_step, req.jump_threshold = "link6", .005, 5.
        req.avoid_collisions, req.start_state = True, self._state(start)
        # Jazzy's Cartesian service performs its own time parametrization.
        # Use the original configuration factors, rather than its zero=>1 default.
        req.max_velocity_scaling_factor = float(self.cfg["safety"]["velocity_scaling"])
        req.max_acceleration_scaling_factor = float(self.cfg["safety"]["acceleration_scaling"])
        req.waypoints = [self._pose(flange)]
        response = self._wait(self.cart.call_async(req), 8.)
        fraction = float(response.fraction)
        if int(response.error_code.val) != 1 or not math.isfinite(fraction) or fraction < 1.0:
            return dict(stage=stage, ok=False, fraction=fraction,
                        error=f"笛卡尔路径仅达成{fraction*100:.2f}%，未到抓取终点")
        points = self._points(response.solution.joint_trajectory)
        if not points:
            return dict(stage=stage, ok=False, error="MoveIt返回空笛卡尔轨迹")
        return dict(stage=stage, ok=True, raw_points=points, end_q=points[-1]["q"], fraction=fraction,
                    raw_waypoints=len(points), plan_ms=round((time.monotonic()-before)*1000, 1))

    def close(self):
        self.executor.shutdown()
        self.thread.join(timeout=5.)
        self.gpu.close()
        self.node.destroy_node()
        self.rclpy.shutdown()


class Worker:
    def __init__(self, source_root=REFERENCE, config_path=None, backend_factory=RosBackend):
        self.core = load_original(source_root)
        from tcp_profile import load_profile
        self.config = (self.core.load_simple_yaml(Path(config_path)) if config_path
                       else load_profile(self.core, source_root))
        self.backend_factory, self.backend, self.planner = backend_factory, None, None

    def dispatch(self, request):
        if request.get("cmd") == "status":
            return dict(plan_only=True, source_commit=SOURCE_COMMIT, ros_initialized=self.backend is not None,
                        ros_domain_id=os.environ.get("ROS_DOMAIN_ID"), source="Heatmap-grasp v2.0")
        command = request.get("cmd")
        if command not in ("plan", "validate_nodes"):
            raise ValueError("只支持plan/validate_nodes/status；此worker没有执行接口")
        if command == "plan":
            q = six(request.get("q_rad"))  # No start fallback; validate before ROS.
            candidates = request.get("candidates")
            if not isinstance(candidates, list) or not candidates:
                raise ValueError("需要原版adapt结构的candidates")
        else:
            list(interpolated_nodes(request.get("nodes"), request.get("sample_period_us", 10000)))
        if self.backend is None:
            self.backend = self.backend_factory(self.config)
        tool = request.get('tool_m')
        if self.planner is None or getattr(self,'active_tool',None)!=tool:
            from tcp_profile import with_tool
            self.planner = Planner(self.backend, with_tool(self.config,tool), self.core)
            self.active_tool = copy.deepcopy(tool)
        if command == "validate_nodes":
            return self.planner.validate_nodes(request["nodes"], request.get("sample_period_us", 10000), request.get("depth_profile"))
        return self.planner.plan(q, candidates, six(request["return_q"],"拍照位") if "return_q" in request else q,
                                 fixed_pose=request.get("fixed_pose") is True)

    def close(self):
        if self.backend is not None:
            self.backend.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source-root", type=Path, default=REFERENCE)
    parser.add_argument("--config", type=Path)
    parser.add_argument("--ros-domain-id", type=int, default=52)
    args = parser.parse_args()
    os.environ["ROS_DOMAIN_ID"] = str(args.ros_domain_id)
    # Both this worker and the dedicated MoveIt server are local plan-only nodes.
    os.environ.setdefault("ROS_LOCALHOST_ONLY", "1")
    protocol = sys.stdout
    worker = None
    try:
        for line in sys.stdin:
            if not line.strip():
                continue
            request = {}
            try:
                request = json.loads(line)
                if not isinstance(request, dict):
                    raise ValueError("JSON请求必须为对象")
                with contextlib.redirect_stdout(sys.stderr):
                    if worker is None:
                        worker = Worker(args.source_root, args.config)
                    result = worker.dispatch(request)
                reply = dict(id=request.get("id"), ok=True, result=result)
            except Exception as exc:
                reply = dict(id=request.get("id") if isinstance(request, dict) else None,
                             ok=False, error=str(exc), code=type(exc).__name__)
            protocol.write(json.dumps(reply, ensure_ascii=False, allow_nan=False)+"\n")
            protocol.flush()
    finally:
        if worker is not None:
            with contextlib.redirect_stdout(sys.stderr):
                worker.close()


if __name__ == "__main__":
    main()
