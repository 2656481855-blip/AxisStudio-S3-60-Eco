"""JSONL offline GraspNet worker. Never opens a camera, socket or robot session.

Run with ~/ESTUN_ros_ws/deploy/gpu/bin/python. Requests use cmd=infer/solve/
check_path. stdout contains only {id,ok,result} or {id,ok:false,error,...}.
"""
from __future__ import annotations

import argparse
import contextlib
import hashlib
import json
import math
from pathlib import Path
import sys
import time
from types import SimpleNamespace

import numpy as np

from grasp_geometry import (Calibration, FrozenModel, LEGACY, MAX_WIDTH_M, MIN_WIDTH_M, WRIST_LIMIT_DEG,
                            Rejected, Snapshot, check_scene_path, digest, distinct,
                            finite_vector, inner_labels, load_core, transform, adapt_opening, approach_body_points,
                            symmetry_candidates, check_wrist_path)


class Engine:
    def __init__(self, baseline=None, checkpoint=None):
        self.baseline = Path(baseline or LEGACY / "Graspnet/source/graspnet-baseline")
        self.checkpoint = Path(checkpoint or LEGACY / "Graspnet/models/checkpoint-rs.tar")
        for rel in ("", "models", "dataset", "utils", "pointnet2", "knn"):
            sys.path.insert(0, str(self.baseline / rel))
        import torch
        from graspnet import GraspNet, pred_decode
        from graspnetAPI import GraspGroup
        from collision_detector import ModelFreeCollisionDetector
        if not torch.cuda.is_available():
            raise Rejected("gpu_unavailable", "当前GraspNet环境没有可用CUDA设备")
        self.torch, self.decode = torch, pred_decode
        self.Group, self.Detector = GraspGroup, ModelFreeCollisionDetector
        self.net = GraspNet(input_feature_dim=0, num_view=300, num_angle=12, num_depth=4,
                            cylinder_radius=.05, hmin=-.02, hmax_list=[.01, .02, .03, .04], is_training=False).cuda()
        weights = torch.load(self.checkpoint, map_location="cpu", weights_only=True)
        self.net.load_state_dict(weights["model_state_dict"], strict=True)
        self.net.eval()
        self.metadata = dict(checkpoint_sha256=digest(self.checkpoint), torch=torch.__version__,
                             device=torch.cuda.get_device_name(0), collision_model="GraspNet baseline 10mm finger thickness / 60mm finger length")

    def infer(self, target, rgb, scene, *, max_width_m=MAX_WIDTH_M):
        if len(target) == 0:
            raise Rejected("empty_target_depth", "所选目标没有有效深度点，请重新拍摄或调整掩膜")
        rng = np.random.default_rng(0)
        indexes = rng.choice(len(target), 20000, replace=len(target) < 20000)
        data = {"point_clouds": self.torch.from_numpy(target[indexes][None].astype(np.float32)).cuda(),
                "cloud_colors": rgb[indexes].astype(np.float32)/255.}
        with self.torch.inference_mode():
            raw = self.decode(self.net(data))[0].detach().cpu().numpy()
        valid = np.isfinite(raw).all(axis=1) & (raw[:, 0] >= .15) & (raw[:, 1] >= MIN_WIDTH_M)
        reasons = dict(network_predictions=len(raw), rejected_score=int(np.sum(raw[:, 0] < .15)),
                       raw_width_above_c50=int(np.sum(raw[:, 1] > max_width_m)),
                       rejected_width=int(np.sum(raw[:, 1] < MIN_WIDTH_M)),
                       rejected_nonfinite=int(np.sum(~np.isfinite(raw).all(axis=1))))
        group = self.Group(np.asarray(raw[valid], dtype=np.float32))
        group.nms()
        group.sort_by_score()
        rows, metadata = [], []
        reasons.update(rejected_target_section=0, rejected_invalid_grasp=0, width_adaptation_checked=0)
        for original in group.grasp_group_array:
            try:
                adapted, details = adapt_opening(original, target, max_width_m)
            except Rejected as exc:
                key = "rejected_width" if exc.code == "target_too_wide" else "rejected_target_section" if exc.code == "empty_target_section" else "rejected_invalid_grasp"
                reasons[key] += 1
                continue
            rows.append(adapted)
            metadata.append(details)
            reasons["width_adaptation_checked"] += int(details["width_adapted"])
            if len(rows) == 80:
                break
        group = self.Group(np.asarray(rows, dtype=np.float64).reshape(-1, 17))
        if len(group):
            # The inference input is target-only; collision input is the FULL scene.
            detector = self.Detector(scene, voxel_size=.005)
            masks = []
            for start in range(0, len(group), 8):
                masks.extend(detector.detect(group[start:start+8], approach_dist=.10, collision_thresh=.01).tolist())
            masks = np.asarray(masks, dtype=bool)
            reasons["rejected_scene_collision"] = int(masks.sum())
            group = group[~masks]
            metadata = [item for item, blocked in zip(metadata, masks) if not blocked]
        else:
            reasons["rejected_scene_collision"] = 0
        self.width_adaptations = metadata
        return np.asarray(group.grasp_group_array), reasons


class Worker:
    def __init__(self, engine_factory=Engine):
        self.model, self.core = FrozenModel(), load_core()
        self.engine_factory, self.engine = engine_factory, None
        self.last = None

    def require_current_model(self):
        if digest(self.model.path) != self.model.sha256:
            self.last = None
            raise Rejected("model_changed", "冻结机械臂模型已更新，请重新生成抓姿")

    def require_current_profile(self):
        calibration = self.last["calibration"]
        if digest(calibration.path) != calibration.sha256:
            self.last = None
            raise Rejected("calibration_changed", "手眼/TCP标定文件已更新，请重新生成抓姿")

    def infer(self, request):
        # An invalid new selection must not leave an old grasp executable by ID.
        self.last = None
        if digest(self.model.path) != self.model.sha256:
            self.model = FrozenModel(self.model.path)
        snapshot = Snapshot.load(request.get("snapshot", ""))
        calibration = Calibration(self.model, self.core, request.get("calibration") or {}, snapshot)
        target, colors = snapshot.target, snapshot.target_colors
        if calibration.confirmed:
            # Use the EXACT camera-deprojected points (including distortion),
            # applying the same existing grasp_core table/workspace predicates.
            t = calibration.base_camera
            base = target @ t[:3, :3].T+t[:3, 3]
            area = calibration.config["table_and_workspace"]
            keep = ((base[:, 2] > area["table_z_avg_m"]+area.get("table_remove_margin_m", .006)) &
                    (base[:, 2] <= area.get("max_object_z_m", .35)) &
                    (base[:, 0] >= area["x_min_m"]) & (base[:, 0] <= area["x_max_m"]) &
                    (base[:, 1] >= area["y_min_m"]) & (base[:, 1] <= area["y_max_m"]))
            target, colors = target[keep], colors[keep]
            snapshot.stats["target_after_workspace_crop"] = len(target)
            if len(target) == 0:
                raise Rejected("target_outside_workspace", "去桌面/工作区裁剪后没有目标有效深度点", **snapshot.stats)
        if self.engine is None:
            self.engine = self.engine_factory()
        rows, rejected = self.engine.infer(target, colors, snapshot.scene)
        adaptations = getattr(self.engine, "width_adaptations", [])
        candidates, chosen = [], []
        rejected.update(rejected_empty_target=0, rejected_neighbor_in_opening=0, rejected_duplicate=0,
                        rejected_invalid_rotation=0, rejected_target_section_complete=0,
                        rejected_finger_or_approach_points=0, width_adaptation_accepted=0)
        for index, row in enumerate(rows):
            if (row.shape != (17,) or not np.isfinite(row).all() or
                    not MIN_WIDTH_M <= row[1] <= MAX_WIDTH_M):
                continue
            r = row[4:13].reshape(3, 3)
            if not np.allclose(r.T @ r, np.eye(3), atol=1e-4) or abs(np.linalg.det(r)-1) > 1e-4:
                rejected["rejected_invalid_rotation"] += 1
                continue
            adaptation = adaptations[index] if len(adaptations) == len(rows) else None
            original = np.asarray(adaptation["raw_grasp"] if adaptation else row, dtype=np.float64)
            try:
                row, checked_adaptation = adapt_opening(original, snapshot.target)
            except Rejected:
                rejected["rejected_target_section_complete"] += 1
                continue
            finger_points, approach_points = approach_body_points(row, snapshot.scene)
            if finger_points or approach_points:
                rejected["rejected_finger_or_approach_points"] += 1
                continue
            target_inside, neighbor_inside = inner_labels(row, snapshot.scene, snapshot.labels)
            if target_inside < 3:
                rejected["rejected_empty_target"] += 1
                continue
            if neighbor_inside:
                rejected["rejected_neighbor_in_opening"] += 1
                continue
            if not distinct(row, chosen):
                rejected["rejected_duplicate"] += 1
                continue
            converted = None
            if calibration.confirmed:
                adapted, counts = self.core.adapt_graspnet_candidates(row[None], calibration.base_camera, calibration.tcp, calibration.config)
                if not adapted:
                    for name, value in counts.items():
                        if name.startswith("rej_"):
                            rejected[name] = rejected.get(name, 0)+value
                    continue
                converted = adapted[0]
            candidate = dict(id=f"g{snapshot.sha256[:12]}-{len(candidates)+1}", raw_index=index, raw_grasp=original.tolist(),
                             adapted_grasp=row.tolist(), raw_width_m=float(original[1]), adapted_width_m=float(row[1]),
                             width_adapted=checked_adaptation["width_adapted"], width_validation=checked_adaptation,
                             camera_grasp=dict(rotation=r.tolist(), translation_m=row[13:16].tolist()),
                             width_m=float(row[1]), score=float(row[0]), height_m=float(row[2]), depth_m=float(row[3]),
                             target_points_in_opening=target_inside, neighbor_points_in_opening=neighbor_inside,
                             base_pose_valid=calibration.confirmed, physical_clearance_verified=False)
            if converted:
                candidate.update({k: v for k, v in converted.items() if k.startswith(("tcp_", "flange_"))})
                candidate["tilt_from_down_deg"] = converted["tilt_from_down_deg"]
            candidates.append(candidate)
            rejected["width_adaptation_accepted"] += int(checked_adaptation["width_adapted"])
            chosen.append(row.copy())
            if len(candidates) == 3:
                break
        self.last = dict(snapshot=snapshot, calibration=calibration, candidates={c["id"]: c for c in candidates})
        return dict(candidates=candidates, rejected=rejected, stats=snapshot.stats, calibration=calibration.metadata(),
                    snapshot_sha256=snapshot.sha256, model_sha256=self.model.sha256, engine=self.engine.metadata,
                    executable=False, stable_multiframe=False, reason=None if candidates else "no_usable_grasp",
                    message="候选仅用于预览；尚未验证完整运动路径或多帧稳定" if candidates else "没有通过目标、开口、场景或姿态条件的抓姿")

    def solve(self, request):
        self.require_current_model()
        if not self.last or not self.last["calibration"].confirmed:
            raise Rejected("missing_confirmed_candidate", "请先对已确认标定的快照生成抓姿")
        self.require_current_profile()
        value = request.get("candidate")
        candidate_id = value.get("id") if isinstance(value, dict) else value
        candidate = self.last["candidates"].get(candidate_id)
        if candidate is None:
            raise Rejected("stale_candidate", "抓姿编号已失效，请重新生成并选择")
        start = finite_vector(request.get("q_rad"), 6, "实测规划起点")
        phase = request.get("phase", "approach")
        if phase not in ("approach", "lift"):
            raise Rejected("invalid_phase", "阶段必须为approach或lift")
        if phase == "approach":
            reference = self.last["snapshot"].q
        else:
            approach = self.last.get("approach")
            if not approach or approach["candidate"] != candidate_id:
                raise Rejected("missing_approach", "尚未通过所选抓姿接近路径检查，不能确定抬升姿态")
            reference = np.asarray(approach["grasp_q"])
        if np.max(np.abs(start-reference)) > math.radians(.1):
            raise Rejected("snapshot_start_changed" if phase == "approach" else "grasp_not_reached",
                           "机械臂已偏离快照姿态，请重新拍摄" if phase == "approach" else "实测姿态尚未到达本次抓取终点")
        self.model.geometry(start)
        self.last["pending_solutions"] = {}
        if phase == "approach":
            self.last.pop("approach", None)
            self.last.pop("lift", None)
            variants = symmetry_candidates(candidate, self.last["calibration"], self.core)
        else:
            variants = [approach["selected_candidate"]]
        solutions, rejected = [], []
        wrist_reference = float(start[5])
        for selected in variants:
            seed, result, residuals, increments = start.copy(), {}, {}, []
            try:
                for stage in (("pregrasp", "grasp") if phase == "approach" else ("lift",)):
                    previous = seed.copy()
                    seed, residuals[stage] = self.model.inverse(selected["tcp_"+stage]["matrix"], seed,
                                                               wrist_reference=wrist_reference)
                    result[stage+"_q"] = seed.tolist()
                    increments.append(seed-previous)
            except Rejected as exc:
                rejected.append(dict(rotation_deg=selected["symmetry"]["rotation_deg"], stage=stage, code=exc.code,
                                     message=str(exc), details=exc.details))
                continue
            increments = np.asarray(increments)
            # Joint coordinates are physical, bounded axes. Never modulo-wrap a
            # long wrist rotation into an apparently short equivalent angle.
            symmetry = dict(selected["symmetry"], cost_rad=float(np.abs(increments).sum()),
                            cost_deg=float(np.degrees(np.abs(increments)).sum()),
                            max_stage_joint_delta_deg=float(np.degrees(np.abs(increments)).max()),
                            wrist_limit_deg=WRIST_LIMIT_DEG, wrist_reference_rad=wrist_reference,
                            max_wrist_offset_deg=max(abs(math.degrees(q[5]-wrist_reference)) for q in result.values()),
                            endpoint_ik_only=True)
            selected = dict(selected, symmetry=symmetry)
            identity = dict(candidate=candidate_id, phase=phase, start_q=start.tolist(), targets=result,
                            adapted_grasp=selected["adapted_grasp"], symmetry=symmetry,
                            snapshot_sha256=self.last["snapshot"].sha256, model_sha256=self.model.sha256,
                            profile_sha256=self.last["calibration"].sha256,
                            approach_binding=approach["symmetry_binding"] if phase == "lift" else None)
            binding = hashlib.sha256(json.dumps(identity, sort_keys=True, separators=(",", ":"), allow_nan=False).encode()).hexdigest()
            choice = dict(**result, residuals=residuals, candidate=candidate_id, phase=phase,
                          selected_candidate=selected, symmetry=symmetry, symmetry_binding=binding)
            solutions.append(choice)
            self.last["pending_solutions"][binding] = dict(choice, start_q=start.tolist())
        if not solutions:
            stages = {"pregrasp": "预抓取", "grasp": "抓取", "lift": "抬升"}
            summaries = []
            for failure in rejected:
                details = failure["details"]
                message = failure["message"]
                if failure["code"] == "ik_failed" and "position_error_mm" in details:
                    message = (f"逆解误差 {details['position_error_mm']:.2f} mm / "
                               f"{details['angle_error_deg']:.2f}°（J6相对起点±100°）")
                summaries.append(f"{failure['rotation_deg']}°{stages[failure['stage']]}：{message}")
            raise Rejected("no_feasible_symmetry" if phase == "approach" else "lift_ik_failed",
                           ("两种等价朝向均不可用：" if phase == "approach" else "已选朝向无法抬升：")+"；".join(summaries),
                           alternatives=rejected, wrist_limit_deg=WRIST_LIMIT_DEG, wrist_reference_rad=wrist_reference)
        solutions.sort(key=lambda choice: (choice["symmetry"]["cost_rad"],
                                          choice["symmetry"]["max_stage_joint_delta_deg"],
                                          choice["symmetry"]["rotation_deg"]))
        return dict(solutions=solutions, rejected_alternatives=rejected, candidate=candidate_id, phase=phase,
                    snapshot_sha256=self.last["snapshot"].sha256, model_sha256=self.model.sha256,
                    executable=False, units="rad", message="按实际关节行程排序；完整路径检查通过后才确定所用对称姿态")

    def check_path(self, request):
        self.require_current_model()
        if not self.last:
            raise Rejected("missing_confirmed_candidate", "请先从当前快照重新生成抓姿")
        self.require_current_profile()
        snapshot = Snapshot.load(request.get("snapshot", ""))
        if snapshot.sha256 != self.last["snapshot"].sha256:
            self.last = None
            raise Rejected("snapshot_changed", "路径快照与抓姿快照不一致，请重新生成抓姿")
        calibration = Calibration(self.model, self.core, request.get("calibration") or {}, snapshot)
        if (not calibration.confirmed or not self.last["calibration"].confirmed or
                calibration.sha256 != self.last["calibration"].sha256):
            self.last = None
            raise Rejected("calibration_changed", "路径标定与抓姿标定不一致，请重新生成抓姿")
        value = request.get("candidate")
        candidate_id = value.get("id") if isinstance(value, dict) else value
        if candidate_id not in self.last["candidates"]:
            raise Rejected("stale_candidate", "路径选择的抓姿已失效，请重新生成抓姿")
        phase = request.get("phase", "approach")
        binding = request.get("symmetry_binding")
        choice = self.last.get("pending_solutions", {}).get(binding) if isinstance(binding, str) else None
        if not choice or choice["candidate"] != candidate_id or choice["phase"] != phase:
            raise Rejected("symmetry_binding_mismatch", "路径不属于本次求解的对称姿态，请重新规划")
        path = Path(request.get("nodes_path", ""))
        if not path.is_file() or path.stat().st_size > 3000000:
            raise Rejected("invalid_path", "最终轨迹JSON不存在或过大")
        frozen_nodes = path.read_bytes()
        if len(frozen_nodes) > 3000000:
            raise Rejected("invalid_path", "最终轨迹JSON过大")
        nodes = json.loads(frozen_nodes.decode("utf-8"))
        if isinstance(nodes, dict):
            nodes = nodes.get("nodes")
        if not isinstance(nodes, list) or not 2 <= len(nodes) <= 4097:
            raise Rejected("invalid_path", "轨迹节点数量不合法")
        start = finite_vector(nodes[0].get("q"), 6, "轨迹起点")
        end = finite_vector(nodes[-1].get("q"), 6, "轨迹终点")
        goal = choice["grasp_q" if phase == "approach" else "lift_q"]
        if max(np.max(np.abs(start-choice["start_q"])), np.max(np.abs(end-goal))) > 1e-6:
            raise Rejected("symmetry_path_mismatch", "轨迹起止点与已求解的对称姿态不一致")
        if phase == "approach" and not any(np.max(np.abs(finite_vector(n.get("q"), 6, "轨迹节点")-choice["pregrasp_q"])) <= 1e-6 for n in nodes):
            raise Rejected("symmetry_path_mismatch", "接近轨迹缺少所选姿态的预抓取点")
        wrist_reference = choice["symmetry"]["wrist_reference_rad"]
        max_wrist = check_wrist_path(nodes, wrist_reference)
        result = check_scene_path(self.model, snapshot, calibration, nodes)
        result["valid"] = result["clear"]
        result.update(snapshot_sha256=snapshot.sha256, nodes_sha256=hashlib.sha256(frozen_nodes).hexdigest(), model_sha256=self.model.sha256,
                      calibration=calibration.metadata(), executable=False, symmetry_binding=binding,
                      symmetry=dict(choice["symmetry"], max_wrist_offset_deg=max_wrist))
        if result["clear"]:
            self.last[phase] = dict(choice, checked_nodes_sha256=result["nodes_sha256"])
            self.last["pending_solutions"] = {binding: choice}
        return result

    def camera_frame(self, request):
        # Display-only FK: do not mutate an inference snapshot, claim geometric
        # clearance, or load the neural network for a coordinate transformation.
        model = self.model if digest(self.model.path) == self.model.sha256 else FrozenModel(self.model.path)
        q = finite_vector(request.get("q_rad"), 6, "拍摄时实测关节角")
        if np.any(np.abs(q) >= model.limits-.003):
            raise Rejected("joint_limit", "拍摄时关节角超出冻结机械限位")
        calibration = Calibration(model, self.core, request.get("calibration") or {}, SimpleNamespace(q=q))
        if not calibration.confirmed:
            raise Rejected("calibration_unconfirmed", "未确认手眼标定，只能显示相机坐标系")
        return dict(base_from_camera=calibration.base_camera.tolist(), model_sha256=model.sha256,
                    profile_sha256=calibration.sha256, calibration=calibration.metadata(),
                    q_rad=q.tolist(), units="m", frame="base_link", executable=False)

    def dispatch(self, request):
        if not isinstance(request, dict):
            raise Rejected("invalid_request", "请求必须是JSON对象")
        cmd = request.get("cmd")
        if cmd not in ("infer", "solve", "check_path", "camera_frame"):
            raise Rejected("invalid_command", "只支持infer、solve、check_path、camera_frame离线操作")
        return getattr(self, cmd)(request)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check-model", action="store_true", help="Load existing CUDA weights and exit; no inference or devices")
    args = parser.parse_args()
    if args.check_model:
        with contextlib.redirect_stdout(sys.stderr):
            engine = Engine()
        print(json.dumps(dict(ok=True, result=engine.metadata), ensure_ascii=False), flush=True)
        return
    with contextlib.redirect_stdout(sys.stderr):
        worker = Worker()
    for line in sys.stdin:
        request = None
        try:
            if len(line) > 65536:
                raise Rejected("request_too_large", "请求超过64KiB；数组应放入快照文件")
            request = json.loads(line)
            started = time.monotonic()
            with contextlib.redirect_stdout(sys.stderr):
                result = worker.dispatch(request)
            result["elapsed_s"] = round(time.monotonic()-started, 4)
            reply = dict(id=request.get("id"), ok=True, result=result)
        except Exception as exc:
            reply = dict(id=request.get("id") if isinstance(request, dict) else None, ok=False,
                         error=str(exc), code=getattr(exc, "code", "worker_error"), details=getattr(exc, "details", {}))
        print(json.dumps(reply, ensure_ascii=False, allow_nan=False), flush=True)


if __name__ == "__main__":
    main()
