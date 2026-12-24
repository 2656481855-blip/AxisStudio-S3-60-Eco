"""JSONL adapter for Heatmap-grasp d746a4e. Inference only; no robot transport.

The upstream HGGDEngine and grasp_core are used unchanged. AST extraction only
omits the ROS camera node, so this PC can reuse its aligned RealSense capture.
"""
from __future__ import annotations

import argparse
import ast
import contextlib
import copy
import hashlib
import importlib.util
import json
import math
import os
from pathlib import Path
import sys
from typing import Optional, Tuple

import cv2
import numpy as np

REFERENCE = Path(__file__).resolve().parents[2] / "Heatmap-grasp-reference"
COMMIT = "d746a4e7121e07c4361901240543d968248813e6"


def upstream_engine(reference=REFERENCE):
    source = reference / "grasp_pipeline/hggd_viz_node.py"
    tree = ast.parse(source.read_text(encoding="utf-8"), filename=str(source))
    selected = [node for node in tree.body if isinstance(node, (ast.ClassDef, ast.FunctionDef))
                and node.name in ("HGGDEngine", "_draw_grasp_rects_bgr")]
    if {node.name for node in selected} != {"HGGDEngine", "_draw_grasp_rects_bgr"}:
        raise ValueError("HGGD 参考版本缺少推理入口")
    scope = dict(np=np, cv2=cv2, sys=sys, Path=Path, argparse=argparse,
                 math=math, Optional=Optional, Tuple=Tuple)
    exec(compile(ast.Module(body=selected, type_ignores=[]), str(source), "exec"), scope)
    return scope["HGGDEngine"]


def target_map(mask, shape):
    if mask.shape!=shape or mask.dtype.kind not in 'buif' or not np.isfinite(mask).all():
        raise ValueError("目标掩膜与冻结画面不匹配")
    # Match HGGDEngine.infer_rgbd: centre crop VGA, otherwise resize full frame.
    roi=mask[60:420] if shape==(480,640) else mask
    target=cv2.resize((roi>0).astype(np.uint8),(640,360),interpolation=cv2.INTER_NEAREST)
    if not target.any():
        raise ValueError("目标不在 HGGD 有效画面内，请将目标移至画面中间")
    return target.astype(bool)


def infer_target(engine, rgb, depth, intrinsics, mask):
    target=target_map(mask,depth.shape)
    process=engine.anchor_output_process
    def masked_output(*args,**kwargs):
        loc,*rest=process(*args,**kwargs)
        # Original heat scores use [x,y]. Keep full RGB-D and collision points.
        if loc.shape[-2:]!=(640,360):raise ValueError("HGGD 热力图尺寸与掩膜不匹配")
        return (np.where(target.T,loc,0),*rest)
    engine.anchor_output_process=masked_output
    try:
        rows,heat,rects,peaks=engine.infer_rgbd(rgb,depth,tuple(intrinsics))
    finally:
        engine.anchor_output_process=process
    # Restore original RGB coordinates so the same click-to-select overlay works.
    if heat is not None:
        original=cv2.cvtColor(rgb,cv2.COLOR_RGB2BGR)
        roi=original[60:420] if depth.shape==(480,640) else original
        h,w=roi.shape[:2]
        region=cv2.resize(target.astype(np.uint8),(w,h),interpolation=cv2.INTER_NEAREST)
        np.copyto(roi,cv2.resize(heat,(w,h)),where=region[:,:,None].astype(bool))
        cv2.drawContours(roi,cv2.findContours(region,cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_SIMPLE)[0],-1,(133,238,112),1)
        heat=original
    return rows,heat,rects,peaks


def load_core(reference=REFERENCE):
    path = reference / "grasp_pipeline/grasp_core.py"
    spec = importlib.util.spec_from_file_location("hggd_reference_core", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def joints(value):
    q = np.asarray(value, dtype=float)
    if q.shape != (6,) or not np.isfinite(q).all():
        raise ValueError("需要拍摄时的六轴实测关节角")
    return q.tolist()


class Worker:
    def __init__(self, reference=REFERENCE, engine_factory=None):
        self.reference = Path(reference)
        self.core = load_core(self.reference)
        from tcp_profile import load_profile
        self.config = load_profile(self.core, self.reference)
        # Both SAM pipelines retain the predicted 6-DoF TCP. Alternative
        # approaches are evaluated only after the operator selects a grasp.
        self.config['gripper_z_efg_c50']['force_topdown_approach'] = False
        self.tcp, self.handeye = self.core.calibration_transforms(self.config)
        self.model = self.core.RobotModel()
        self.engine_factory = engine_factory
        self.engine = None
        self.last = None
        self.hggd_dir = Path(os.environ.get("AXIS_HGGD_SOURCE", "~/third_party/HGGD")).expanduser()
        self.checkpoint = Path(os.environ.get("AXIS_HGGD_CHECKPOINT", str(self.hggd_dir / "realsense_checkpoint"))).expanduser()

    def candidate_config(self):
        # A selected object may be on a different support outside the old ROI.
        # Preserve its raw pose and backoff. Planning checks the actual surfaces.
        config = copy.deepcopy(self.config)
        area = config['table_and_workspace']
        for axis in ('x','y'):
            area[axis+'_min_m'] = -float('inf')
            area[axis+'_max_m'] = float('inf')
        area['safe_grasp_z_min_m'] = -float('inf')
        return config

    def camera_frame(self, q):
        return self.model.fk(joints(q), "base_link", "link6") @ self.handeye

    def infer(self, request):
        self.last = None
        if request.get("snapshot"):
            with np.load(request["snapshot"], allow_pickle=False) as frame:
                rgb = frame["rgb"].copy()
                depth = frame["depth_m"].copy()
                intrinsics = frame["intrinsics"].tolist()
                q = joints(frame["q_rad"])
            directory = Path(request["snapshot"]).parent
        else:
            directory = Path(request["capture_dir"]).resolve()
            if not request.get("mask_path"):raise ValueError("请先选择目标掩膜")
            rgb = np.load(directory / "rgb.npy", allow_pickle=False)
            depth = np.load(directory / "depth.npy", allow_pickle=False)
            meta = json.loads((directory / "meta.json").read_text(encoding="utf-8"))
            meta = meta.get("meta", meta)
            k = meta["intrinsics"]
            intrinsics = [k[n] for n in ("fx", "fy", "ppx", "ppy")]
            q = joints(request.get("q_rad")) if request.get("q_rad") is not None else None
        if rgb.dtype != np.uint8 or rgb.shape != (*depth.shape, 3):
            raise ValueError("彩色图和对齐深度的尺寸不一致")
        if len(intrinsics) != 4 or not np.isfinite(intrinsics).all() or min(intrinsics[:2]) <= 0:
            raise ValueError("相机内参无效")
        if self.engine is None:
            if self.engine_factory is None:
                if not (self.hggd_dir / "models/anchornet.py").is_file():
                    raise ValueError("缺少 HGGD 源码：" + str(self.hggd_dir))
                if not self.checkpoint.is_file():
                    raise ValueError("缺少 HGGD RealSense 权重：" + str(self.checkpoint))
            factory = self.engine_factory or upstream_engine(self.reference)
            args = argparse.Namespace(center_num=48, all_points_num=25600, group_num=512,
                                      local_k=10, heatmap_thres=.01, top_k=25)
            self.engine = factory(self.hggd_dir, self.checkpoint, args)
        mask_path=request.get("mask_path")
        if mask_path:
            mask=np.load(mask_path,allow_pickle=False)
            rows,heatmap,rectangles,peaks=infer_target(self.engine,rgb,depth,intrinsics,mask)
        else:
            rows,heatmap,rectangles,peaks=self.engine.infer_rgbd(rgb,depth,tuple(intrinsics))
        # Only the filters and ranking supplied by the requested upstream code.
        candidates, counts = [], dict(input=len(rows), accepted=0)
        base_camera = self.camera_frame(q) if q is not None else None
        if base_camera is not None:
            from tcp_profile import with_tool
            config=with_tool(self.candidate_config() if mask_path else self.config,request.get('tool_m'))
            tcp=self.core.calibration_transforms(config)[0]
            candidates, counts = self.core.adapt_graspnet_candidates(rows, base_camera, tcp, config)
        frame_hash = hashlib.sha256(rgb.tobytes() + depth.tobytes() + (mask.tobytes() if mask_path else b'')).hexdigest()
        for i, candidate in enumerate(candidates[:12]):
            candidate["id"] = "h" + frame_hash[:12] + "-" + str(i+1)
            camera_tcp = np.linalg.inv(base_camera) @ np.asarray(candidate["tcp_grasp"]["matrix"])
            rotation = camera_tcp[:3, :3] @ self.core.R_GRASPNET_TO_TCP.T
            center = camera_tcp[:3, 3] - camera_tcp[:3, 2] * (
                candidate["depth_m"] + self.config["gripper_z_efg_c50"].get("approach_depth_offset_m", 0))
            candidate.update(camera_grasp=dict(rotation=rotation.tolist(), translation_m=center.tolist()),
                             base_pose_valid=True)
        if mask_path:
            from grasp_depth import annotate
            annotate(candidates[:12], depth, mask, intrinsics, base_camera)
        image_flags = {}
        for name, value in (("heatmap", heatmap), ("rectangles", rectangles)):
            image_flags[name] = value is not None
            if value is not None and not cv2.imwrite(str(directory / (name + ".jpg")), value):
                raise ValueError("无法保存 HGGD " + name)
        self.last = dict(q_rad=q, candidates=candidates[:12], frame_hash=frame_hash)
        return dict(engine="HGGD", source_commit=COMMIT, candidates=candidates[:12],
                    rejected=counts, stats=dict(num_2d_peaks=int(peaks), network_predictions=len(rows)),
                    images=image_flags, calibrated=q is not None,
                    message=("已生成 HGGD 抓姿" if candidates else "所选目标未生成可用抓姿") if q is not None else "热力图已生成；需要拍照时的实测关节位置才能转换抓姿")

    def dispatch(self, request):
        cmd = request.get("cmd")
        if cmd == "infer":
            return self.infer(request)
        if cmd == "camera_frame":
            return dict(base_from_camera=self.camera_frame(request.get("q_rad")).tolist())
        if cmd == "status":
            return dict(engine="HGGD", source_commit=COMMIT, loaded=self.engine is not None,
                        source_present=(self.hggd_dir / "models/anchornet.py").is_file(),
                        checkpoint_present=self.checkpoint.is_file())
        raise ValueError("HGGD 推理进程不支持该操作")


def main():
    protocol = sys.stdout
    sys.stdout = sys.stderr
    worker = Worker()
    for line in sys.stdin:
        request = None
        try:
            request = json.loads(line)
            result = dict(id=request.get("id"), ok=True, result=worker.dispatch(request))
        except Exception as exc:
            result = dict(id=request.get("id") if isinstance(request, dict) else None, ok=False, error=str(exc))
        protocol.write(json.dumps(result, allow_nan=False, ensure_ascii=False) + "\n")
        protocol.flush()


if __name__ == "__main__":
    main()
