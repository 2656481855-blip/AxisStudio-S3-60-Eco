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
from hggd_trajectory import VIEW_JOINT_LIMIT, ViewJointLimit, check_view_motion
from multiview import vision_bias


SOURCE_COMMIT = "d746a4e7121e07c4361901240543d968248813e6"
REFERENCE = Path(__file__).resolve().parents[2] / "Heatmap-grasp-reference"
JOINT_ORDER = ("Joint1", "Joint2", "Joint3", "Joint4", "Joint5", "Joint6")
GRIPPER_DUMMY_JOINTS = ("Joint_q", "Joint_h1", "Joint_h2")
BIG_ARM_WEIGHTS = (3.0, 2.5, 2.0, 1.0, 1.0, 2.5)


def weighted_motion(q, start):
    return sum(abs(q[j]-start[j])*BIG_ARM_WEIGHTS[j] for j in range(6))


def route_score(joint_cost, tcp_m, wrist_rad, fit):
    """Soft costs only. Retain the reference joint weights and favour useful insertion."""
    reference = fit.get('fitted_insertion_mm')
    depth_error = (fit['insertion_mm']/reference - 1.) if reference and reference > 0 else 0.
    # 100 mm of TCP travel costs 0.4, 90 degrees of peak wrist excursion ~0.39.
    # A 50% deviation from the fitted insertion costs 0.5.
    terms = dict(joints=float(joint_cost), tcp=4.*float(tcp_m), wrist=.25*float(wrist_rad),
                 depth=2.*depth_error**2)
    return sum(terms.values()), terms

def _rank_observations(options, previous, target, start, pair=False):
    """Rank by the smallest angle between target rays, independent of roll."""
    def ray(camera):
        v = np.asarray(camera)[:3, 3] - target
        return v / np.linalg.norm(v)

    def gap(a, b):
        return math.degrees(math.atan2(np.linalg.norm(np.cross(a,b)), a @ b))

    seen = [ray(p) for p in previous.values()]
    rays = [ray(o['camera']) for o in options]
    separation = [min(gap(r, s) for s in seen) for r in rays]
    for o, value in zip(options, separation):
        o['gap'] = value

    # Do not favour winding an already extended wrist or base still farther
    # out just to gain another degree of parallax. This is a preference only.
    initial = max(math.pi, max(map(abs, start)))
    extra = [max(0., max(map(abs, o['q'])) - initial - 1e-4) for o in options]
    def key(i):
        travel = weighted_motion(options[i]['q'], start)
        if not pair or len(options) == 1:
            return (extra[i], -round(separation[i]), travel)
        choices = []
        for j in range(len(options)):
            if i == j or _distance_q(options[i]['q'], options[j]['q']) > VIEW_JOINT_LIMIT + 1e-12:
                continue
            between = gap(rays[i], rays[j])
            spacing = min(separation[i], separation[j], between)
            cost = travel + weighted_motion(options[j]['q'], options[i]['q']) + weighted_motion(start, options[j]['q'])
            choices.append((max(extra[i], extra[j]), -round(spacing), -round(between), cost, travel))
        # Prefer a pair the arm can actually switch between. A single
        # feasible pose can still be used and the next leg solved afresh.
        return min(choices, default=(math.inf, -round(separation[i]), 0, travel, travel))
    return [options[i] for i in sorted(range(len(options)), key=key)]


def _distance_q(a, b):
    return max(abs(float(x)-float(y)) for x, y in zip(a, b))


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
        self.set_offsets(None)
        self.tcp, _ = core.calibration_transforms(config)
        self.tcp_flange = np.linalg.inv(self.tcp)
        self.tip_delta = grasp_depth.finger_offset(config['calibration']['tcp_link6_to_link_e'].get('xyz_m'))
        from controller_collision_model import model_description
        _, _, controller_model = model_description()
        self.boxes = controller_model.boxes
        self.bounds = [(-float(limit)+.003+1e-9, float(limit)-.003-1e-9)
                       for limit in controller_model.limits]

    def set_offsets(self, offsets):
        self.bias = vision_bias(offsets)
        self.corrected = bool(self.bias.any())

    def model_q(self, measured):
        return (np.asarray(measured) + self.bias).tolist() if self.corrected else measured

    def measured_q(self, model):
        return (np.asarray(model) - self.bias).tolist() if self.corrected else model

    def tcp_fk(self, measured):
        return self.robot_model.fk(self.model_q(measured), "base_link", "link6") @ self.tcp

    def _validate_native(self, nodes):
        if isinstance(self.backend, RosBackend):
            return self.backend.validate_native(nodes, offsets_deg=np.rad2deg(self.bias).tolist(),
                                                tool_m=self.tcp[:3,3].tolist())
        return self.backend.validate_native(nodes)

    def solve_ik(self, measured, pose):
        solution = self.backend.solve_ik(self.model_q(measured), pose)
        return None if solution is None else self.measured_q(solution)

    def _measured_stage(self, result):
        # A constant joint translation changes positions only. Never shift
        # derivatives, native validation nodes, measured starts or J6 travel.
        if not self.corrected or not result.get('ok'):
            return result
        points = [dict(p, q=self.measured_q(p['q'])) for p in result['raw_points']]
        return dict(result, raw_points=points, end_q=self.measured_q(result['end_q']))

    def joint_stage(self, stage, start, end):
        return self._measured_stage(self.backend.plan_joint(stage, self.model_q(start), self.model_q(end)))

    def _surface(self, position, rotation):
        return grasp_depth.model_surface(self.boxes, position, rotation)

    def _surface_error(self, tcp, profile):
        table = self._surface(tcp[:3, 3], tcp[:3, :3])
        local = grasp_depth.in_observation(profile,tcp[:3,3])
        if table is not None:
            drop = np.abs(tcp[2,:2]) @ grasp_depth.TIP_HALF
            if tcp[2,3]-drop < table+.005+(profile['noise'] if local else 0):
                return '指尖与模型工作台或底座间隙不足'
        if grasp_depth.near_table(profile, tcp, self.tip_delta):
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
            raw = self.solve_ik(seed, pose)
            if raw is None:
                continue
            q = self._nearest_periodic(raw, anchor)
            if q is None:
                continue
            if not np.allclose(raw, q, atol=1e-9, rtol=0):
                if not self.backend.state_valid(self.model_q(q))["valid"]:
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

    def plan(self, q_rad, candidates, return_q=None, *, fixed_pose=False, vertical=False):
        q0 = six(q_rad)
        if type(vertical) is not bool or (fixed_pose and vertical):
            raise ValueError("竖直抓取参数无效或与固定姿态冲突")
        photo = six(return_q if return_q is not None else q0, "拍照位")
        if not isinstance(candidates, list) or not candidates:
            return self._failed("无有效抓姿候选")
        prepared = False
        choices, conflicts = [], []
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
            center, _ = grasp_depth.contact(candidate)
            axes = list(orientations(matrix.tolist(), vertical=vertical, center=center))
            if fixed_pose:
                axes = axes[:1]
            backoff = float(np.linalg.norm(pre-pos))
            if vertical and not (0 < backoff < math.inf):
                raise ValueError("竖直抓取需要正的接近距离")
            max_tilt = self.cfg.get('gripper_z_efg_c50', {}).get('max_tilt_from_down_deg', 55.)
            alternatives = []
            for direction_index, (tilt, basis) in enumerate(axes):
                if direction_index and tilt > max_tilt:
                    continue
                rotation = np.array(basis, dtype=float)
                limit = math.radians(float(self.cfg["safety"].get("max_j6_delta_deg", 100.)))
                variants = []
                for flip in ((0,) if fixed_pose else (0, 180)):
                    rotated = rotation @ np.diag([-1., -1., 1.]) if flip else rotation
                    # Off-axis TCP compensation rotates with the wrist. Recompute
                    # the observed fingertip gap separately for both symmetries.
                    for pos, fit, conflict in grasp_depth.target_options(candidate, rotated, self.boxes, self.tip_delta):
                        if conflict:
                            conflicts.append((tilt, conflict))
                            continue
                        if not prepared:
                            self.backend.prepare_scene(self.cfg, self.core)
                            prepared = True
                        pre = pos-rotated[:, 2]*backoff
                        pre_flange = self._flange(rotated, pre)
                        tried = set()
                        solutions = self._solutions(self._seeds(q0), pre_flange, q0, tried=tried)
                        variants.append(dict(flip=flip, rotation=rotated, pose=pre_flange,
                                             solutions=solutions, tried=tried,pos=pos,pre=pre,fit=fit))
                # Even an over-limit +160-degree solution supplies a -20-degree
                # seed for the equivalent TCP orientation. Do this BEFORE filtering.
                initial_solutions = [q for v in variants for q in v["solutions"]]
                for variant in variants:
                    variant["solutions"] = self._solutions(
                        self._seeds(q0, initial_solutions), variant["pose"], q0,
                        variant["solutions"], variant["tried"])
                    flip, rotated = variant["flip"], variant["rotation"]
                    pos, pre, fit = variant['pos'], variant['pre'], variant['fit']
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
                            choice = (dict(candidate, depth_fit=fit), index+1, tilt, flip,
                                      q_pre, grasp_flange, rotated, pos, pre)
                            alternatives.append((cost, choice))
                            break
            best = None
            for _, choice in sorted(alternatives, key=lambda item: item[0]):
                result = self._plan_choice(q0, choice, photo,
                                           best['route_score'] if best else math.inf)
                if result is None:  # Full trajectory costs more than a verified one.
                    continue
                if result['ok']:
                    best = result
                else:
                    choices.append(result)
            if best:
                best['vertical'] = vertical
                return best
        if conflicts and not prepared:
            # Report a deterministic contact failure before IK or motion ranking.
            return self._failed(min(conflicts, key=lambda row: row[0])[1])
        if choices:
            result = choices[-1]
            result['message'] = '可达抓姿未形成可上传的完整路径：'+result['message']
            result['path_failures'] = [c['message'] for c in choices[:-1]]
        else:
            labels = dict(pregrasp_ik_failed='接近点无有效逆解',
                          pregrasp_wrist_rejected='接近点 J6 超范围',
                          grasp_ik_failed='抓取点无有效逆解',
                          grasp_wrist_rejected='抓取点 J6 超范围',
                          branch_jump_rejected='接近段关节跳变')
            details = [f'{labels[k]} {n} 次' for k,n in attempts.items() if n]
            if conflicts:
                details.append(f'指尖间隙不足 {len(conflicts)} 个方向')
            result = self._failed('未找到连续抓取路径。'+'，'.join(details)+'。请尝试其他候选。')
        if vertical:
            result['message'] = '竖直抓取不可达，未切换为斜抓。'+result['message']
        if fixed_pose:
            result['message'] = ('所选抓姿保持原方向，仅沿工具 Z 轴调整深度。' +
                                 result['message'])
        result.update(attempts=attempts, ik_failures=getattr(self.backend, "ik_failures", []))
        return result

    def _plan_choice(self, q0, chosen, photo, best_cost=math.inf):
        candidate, rank, tilt, flip, q_pre, grasp_flange, rotation, pos, pre = chosen
        stages = []
        s1 = self.joint_stage("1_PREGRASP", q0, q_pre)
        stages.append(s1)
        if not s1["ok"]:
            return self._failed("1_PREGRASP失败："+s1.get("error", "规划失败"), stages)
        s2 = self._measured_stage(self.backend.plan_cartesian(
            "2_APPROACH", self.model_q(s1["end_q"]), grasp_flange))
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
        s4 = self.joint_stage("4_RETURN_CAPTURE", s3["end_q"], photo)
        stages.append(s4)
        if not s4["ok"]:
            return self._failed("返回拍照位失败："+s4.get("error", "规划失败"), stages)

        # Score actual joint travel including approach, reverse lift and return.
        # A detour can cost more than suggested by endpoint IK alone.
        previous = q0
        previous_xyz = self.tcp_fk(q0)[:3,3].copy()
        cost = tcp_m = wrist_rad = 0.
        profile = candidate.get('depth_profile')
        wrist_limit = math.radians(self.cfg['safety'].get('max_j6_delta_deg', 100.))
        for stage in stages:
            if not stage["raw_points"]:
                return self._failed(stage["stage"]+"未返回轨迹", stages)
            for point in stage["raw_points"]:
                q = point['q']
                if abs(q[5]-q0[5]) > wrist_limit:
                    return self._failed(stage['stage']+'轨迹超过 J6 转角范围', stages)
                tcp = self.tcp_fk(q)
                error = self._surface_error(tcp, profile)
                if error:
                    return self._failed(stage['stage']+error, stages)
                cost += weighted_motion(q, previous)
                tcp_m += np.linalg.norm(tcp[:3,3]-previous_xyz)
                wrist_rad = max(wrist_rad, max(abs(q[j]-q0[j]) for j in (3,4,5)))
                previous = q
                previous_xyz = tcp[:3,3].copy()
        score, terms = route_score(cost, tcp_m, wrist_rad, candidate['depth_fit'])
        if score >= best_cost-1e-9:
            return None

        # The deployed receiver additionally verifies every interpolated interval.
        if hasattr(self.backend, 'validate_native'):
            from hggd_trajectory import convert_segments
            for phase in (stages[:2], stages[2:]):
                try:
                    nodes = convert_segments(phase)
                except ValueError as exc:
                    return self._failed(phase[0]['stage']+'轨迹适配失败：'+str(exc), stages)
                check = self._validate_native(nodes)
                if not check.get('valid'):
                    return self._failed(check['message'], stages)
                # Recheck the entire interpolated path at the chosen contact.
                for _, q in interpolated_nodes(nodes):
                    tcp = self.tcp_fk(q)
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
                    route_score=score, score_terms=terms,
                    tilt_deg=tilt, flip_deg=flip, max_j6_delta_deg=self.cfg["safety"].get("max_j6_delta_deg", 100.),
                    target_tcp_mm=(pos*1000).tolist(), pregrasp_tcp_mm=(pre*1000).tolist(),
                    message=f"规划成功（候选#{rank}，前倾{tilt}°，{flip}°对称）",
                    stages=[{k: v for k, v in s.items() if k != "raw_points"} for s in stages],
                    segments=[dict(stage=s["stage"], raw_points=s["raw_points"]) for s in stages],
                    timing="cuRobo 关节路径与 MoveIt 直线接近；发送适配须保留空间路径并独立处理控制器点数/速度")

    def validate_nodes(self, nodes, sample_period_us=10000, depth_profile=None):
        if hasattr(self.backend, 'validate_native'):
            native = self._validate_native(nodes)
            if not native.get('valid'):
                return dict(native, plan_only=True, checked_points=0, checker='controller Program::append')
        # Materialize/validate first, before querying a planning service.
        samples = list(interpolated_nodes(nodes, sample_period_us))
        self.backend.prepare_scene(self.cfg, self.core)
        for i, (stamp, q) in enumerate(samples):
            result = self.backend.state_valid(self.model_q(q))
            if not result["valid"]:
                return dict(valid=False, clear=False, plan_only=True, checked_points=i+1,
                            time_s=stamp/1e6, contacts=result.get("contacts", []),
                            message="最终插值轨迹未通过MoveIt碰撞/关节状态检查")
            tcp = self.tcp_fk(q)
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
    def validate_native(nodes, **geometry):
        from controller_path_check import validate
        return validate(nodes, **geometry)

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
        if command not in ("plan", "validate_nodes", "view_plan"):
            raise ValueError("只支持plan/validate_nodes/view_plan/status；此worker没有执行接口")
        offsets = request.get('vision_offsets_deg')
        vision_bias(offsets)  # Reject malformed requests before starting ROS.
        if command == "plan":
            q = six(request.get("q_rad"))  # No start fallback; validate before ROS.
            candidates = request.get("candidates")
            if not isinstance(candidates, list) or not candidates:
                raise ValueError("需要原版adapt结构的candidates")
        elif command == "validate_nodes":
            list(interpolated_nodes(request.get("nodes"), request.get("sample_period_us", 10000)))
        if self.backend is None:
            self.backend = self.backend_factory(self.config)
        tool = request.get('tool_m')
        if self.planner is None or getattr(self,'active_tool',None)!=tool:
            from tcp_profile import with_tool
            self.planner = Planner(self.backend, with_tool(self.config,tool), self.core)
            self.active_tool = copy.deepcopy(tool)
        if command == "view_plan":
            result = self.plan_viewpoint(request)
        else:
            self.planner.set_offsets(offsets)  # Clear previous profile even on cached planner.
            if command == "validate_nodes":
                result = self.planner.validate_nodes(request["nodes"], request.get("sample_period_us", 10000), request.get("depth_profile"))
            else:
                result = self.planner.plan(q, candidates, six(request["return_q"],"拍照位") if "return_q" in request else q,
                                           fixed_pose=request.get("fixed_pose") is True, vertical=request.get("vertical", False))
        if offsets is not None:
            result['vision_offsets_deg'] = offsets
            result['path_frame'] = 'encoder'
        return result

    def plan_viewpoint(self, request):
        """Plan a lateral eye-in-hand observation pose and its vendor-checked path.

        Anchor both optical centres to the frozen main view. The active
        tool TCP is used only for the unchanged trajectory validation.
        """
        from multiview import as_rigid, rigid_inverse, observation_pose, duplicate_view
        self.planner.set_offsets(request.get('vision_offsets_deg'))
        from hggd_trajectory import convert_segments, scale_nodes, speed_factor
        start = six(request.get("start_q"), "起点")
        role = request.get("role")
        if role not in ("left", "right", "main"):
            raise ValueError("侧视角色无效")
        factor = speed_factor(request.get("speed_scale", 1.))
        goal_q = six(request.get("goal_q"), "主拍照位") if role == "main" else None
        main_q = six(request.get("main_q", goal_q or start), "主拍照位")
        try:
            check_view_motion(start, main_q, goal=goal_q)
        except ViewJointLimit as exc:
            return dict(ok=False, error=str(exc)+'，请在合适位置重新拍摄主视角',
                        failures={'起点或返回位超出 ±90°': 1})
        if role != "main":
            target = np.asarray(request.get("target_xyz_m"), dtype=float)
            if target.shape != (3,) or not np.isfinite(target).all():
                raise ValueError("目标中心必须是3个有限数值")
            if np.linalg.norm(target) > 2.:
                raise ValueError("目标中心超出工作空间")
            main_camera = as_rigid(request.get("main_camera"), "主视角相机位姿")
            def optical_fk(q):
                return self.planner.robot_model.fk(self.planner.model_q(q), "base_link", "link6")
            main_flange = optical_fk(main_q)
            # Recover the exact extrinsic used for this image, including
            # the selected profile, without changing calibration or TCP.
            handeye = rigid_inverse(main_flange) @ main_camera
            previous = dict(request.get("other_cameras", {}), main=main_camera)
        from collections import Counter
        failures = Counter()
        angles = (25., 20., 15., 10., 5., 3.)
        last_error = ''
        last_limit = ''
        if hasattr(self.backend, 'ik_failures'):
            self.backend.ik_failures.clear()

        def solve(side, angle, diagonal):
            nonlocal last_limit
            desired = observation_pose(main_camera, target, side, angle, diagonal)
            flange = desired @ rigid_inverse(handeye)
            pose = self.planner._pose(flange[:3, :3], flange[:3, 3])
            raw = self.planner.solve_ik(start, pose)
            if raw is None:
                failures['逆解未找到'] += 1
                return
            q = self.planner._nearest_periodic(raw, start)
            if q is None:
                failures['关节不可表示'] += 1
                return
            try:
                check_view_motion(start, main_q, goal=q)
            except ViewJointLimit as exc:
                failures['观察位关节转角超出 ±90°'] += 1
                last_limit = str(exc)
                return
            actual = optical_fk(q) @ handeye
            if duplicate_view(actual, previous, target):
                failures['视角重复'] += 1
                return
            if (np.linalg.norm(actual[:3,3]-desired[:3,3]) > .003 or
                    actual[:3,2] @ desired[:3,2] < math.cos(math.radians(1.))):
                failures['光心或光轴偏离'] += 1
                return
            if not self.backend.state_valid(self.planner.model_q(q))["valid"]:
                failures['碰撞或状态无效'] += 1
                return
            return dict(q=q, camera=actual, side=side, angle=angle, diagonal=diagonal)

        def observations():
            if role == 'main':
                yield dict(q=goal_q, side=role, angle=0., diagonal=0.)
                return
            # A slot identifies the image in storage, not necessarily its physical side.
            # After a substitute was captured, re-rank against its measured pose.
            adaptive = bool(request.get('adaptive') and len(previous) > 1)
            if not adaptive:
                for b in (0., 35., -35.):
                    for a in angles:
                        opt = solve(role, a, b)
                        if opt:
                            yield opt
            other = 'right' if role == 'left' else 'left'
            options = []
            for side in ((role, other) if adaptive else (other,)):
                for b in (0., -35., 35., -60., 60.):
                    for a in (35., 30.) + angles:
                        opt = solve(side, a, b)
                        if opt:
                            options.append(opt)
            # One-shot dual capture needs only one additional viewpoint.
            pair = request.get('mode') == 'triple' and len(previous) == 1
            yield from _rank_observations(options, previous, target, start, pair)

        for opt in observations():
            try:
                destination = opt['q']
                result = self.planner.joint_stage("VIEW_" + role.upper(), start, destination)
                if not result.get("ok"):
                    failures['路径规划失败'] += 1
                    last_error = str(result.get('error',''))[:100]
                    continue
                nodes = scale_nodes(convert_segments([result]), factor)
                if (len(nodes) < 2 or _distance_q(nodes[0]["q"], start) > 1e-4
                        or _distance_q(nodes[-1]["q"], destination) > 1e-4):
                    failures['轨迹端点不一致'] += 1
                    continue
                check_view_motion(start, main_q, nodes=nodes)
                check = self.planner.validate_nodes(nodes)
                if check.get("valid") is not True:
                    failures['轨迹校验未通过'] += 1
                    last_error = str(check.get('message',''))[:100]
                    continue
                return dict(ok=True, role=role, angle_deg=opt['angle'], diagonal_deg=opt['diagonal'],
                            adaptive='gap' in opt, physical_side=opt['side'], separation_deg=opt.get('gap'),
                            nodes=nodes, duration=nodes[-1]["t_us"] / 1e6,
                            speed_scale=factor, check=check, goal_q=np.asarray(destination, dtype=float).tolist())
            except ViewJointLimit as exc:
                failures['换位路径关节转角超出 ±90°'] += 1
                last_limit = str(exc)
            except (ValueError, KeyError, TypeError, FloatingPointError) as exc:
                failures['轨迹转换或校验失败'] += 1
                last_error = str(exc)[:100]
        summary = '，'.join(f'{name} {count} 次' for name,count in failures.items())
        return dict(ok=False, error=('返回主拍照位失败' if role=='main' else '没有可达的新观察位')+
                    '（'+summary+'）'+'。'.join(s for s in (last_limit,last_error) if s), failures=dict(failures))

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
