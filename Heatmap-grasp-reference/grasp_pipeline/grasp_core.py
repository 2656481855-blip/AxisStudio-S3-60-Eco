"""Core geometry, table-plane removal, Z-EFG-C50 adaptation, and grasp stabilization.

Pure NumPy module (no ROS/CUDA dependencies) so it can be unit-tested anywhere
and shared identically by perception and execution nodes.
"""

from __future__ import annotations

import collections
import math
import sys
from pathlib import Path
from typing import Any, Deque, Dict, List, Optional, Sequence, Tuple

import numpy as np

# Reuse exact SE(3) & URDF FK utilities from tcp_calibration/kinematics.py
_TCP_CAL_DIR = Path(__file__).resolve().parent.parent / "tcp_calibration"
if str(_TCP_CAL_DIR) not in sys.path:
    sys.path.insert(0, str(_TCP_CAL_DIR))

from kinematics import (  # noqa: E402
    RobotModel,
    make_transform,
    pose_dict_from_matrix,
    rot_from_quat_xyzw,
    rot_from_rpy_rad,
    rotation_angle_deg,
)

# Right-handed rotation mapping MoveIt/ESTUN TCP frame (+Z approach, +Y closing, -X normal)
# into GraspNet frame (+X approach, +Y closing, +Z normal).
# Verified against real Z-EFG-C50 + D435i mounting: the two parallel fingers open/close
# along the D435i long axis (camera +X), which aligns with link6 +Y (hand-eye yaw ~+94 deg):
#   R_grasp_tcp @ [0, 0, 1]^T = [1, 0, 0]^T   (TCP +Z -> GraspNet +X approach)
#   R_grasp_tcp @ [0, 1, 0]^T = [0, 1, 0]^T   (TCP +Y -> GraspNet +Y closing)
#   R_grasp_tcp @ [-1, 0, 0]^T = [0, 0, 1]^T  (TCP -X -> GraspNet +Z normal)
R_GRASPNET_TO_TCP = np.array(
    [
        [0.0, 0.0, 1.0],
        [0.0, 1.0, 0.0],
        [-1.0, 0.0, 0.0],
    ],
    dtype=np.float64,
)


def load_simple_yaml(path: Path) -> Dict[str, Any]:
    """Load YAML via PyYAML if installed, else raise clear error."""
    import yaml  # type: ignore

    return yaml.safe_load(Path(path).read_text(encoding="utf-8"))


def calibration_transforms(cfg: Dict[str, Any]) -> Tuple[np.ndarray, np.ndarray]:
    """Return (T_link6_tcp, T_link6_cam) from pipeline config."""
    cal = cfg["calibration"]
    tcp_cfg = cal["tcp_link6_to_link_e"]
    T_6_tcp = make_transform(
        rot_from_rpy_rad(*tcp_cfg.get("rpy_rad", [0.0, 0.0, 0.0])),
        tcp_cfg["xyz_m"],
    )
    he_cfg = cal["handeye_link6_to_camera"]
    T_6_cam = make_transform(
        rot_from_quat_xyzw(he_cfg["quat_xyzw"]),
        he_cfg["xyz_m"],
    )
    return T_6_tcp, T_6_cam


def build_and_filter_pointcloud(
    color_rgb: np.ndarray,
    depth_img: np.ndarray,
    intrinsics: Tuple[float, float, float, float],
    T_base_cam: np.ndarray,
    cfg: Dict[str, Any],
    yolo_mask: Optional[np.ndarray] = None,
    depth_min_m: float = 0.15,
    depth_max_m: float = 1.20,
) -> Tuple[np.ndarray, np.ndarray, Dict[str, Any]]:
    """Back-project RGB-D, remove table plane & out-of-workspace points, apply optional YOLO mask.

    Returns:
      (xyz_cam_filtered [N,3] float32, rgb_filtered [N,3] uint8, stats dict)
    """
    fx, fy, cx, cy = intrinsics
    h, w = depth_img.shape[:2]
    if depth_img.dtype == np.uint16:
        z = depth_img.astype(np.float32) * 0.001
    else:
        z = depth_img.astype(np.float32)

    valid = np.isfinite(z) & (z >= depth_min_m) & (z <= depth_max_m)
    if yolo_mask is not None:
        m = yolo_mask
        if m.shape[:2] != (h, w):
            raise ValueError(f"YOLO mask shape {m.shape[:2]} != depth shape {(h, w)}")
        valid &= m > 0

    rows, cols = np.nonzero(valid)
    raw_count = int(len(rows))
    if raw_count == 0:
        return (
            np.zeros((0, 3), dtype=np.float32),
            np.zeros((0, 3), dtype=np.uint8),
            {"raw_points": 0, "after_table_crop": 0, "removed_table_or_oob": 0},
        )

    zv = z[rows, cols]
    xv = (cols.astype(np.float32) - fx * 0.0 - float(cx)) * zv / float(fx)
    yv = (rows.astype(np.float32) - float(cy)) * zv / float(fy)
    xyz_cam = np.stack((xv, yv, zv), axis=1)  # (N, 3)
    rgb = color_rgb[rows, cols].astype(np.uint8)

    # Transform to base_link for exact calibrated table removal & workspace cropping
    R = T_base_cam[:3, :3].astype(np.float32)
    t = T_base_cam[:3, 3].astype(np.float32)
    xyz_base = xyz_cam @ R.T + t

    tw = cfg["table_and_workspace"]
    z_cut = float(tw["table_z_avg_m"]) + float(tw.get("table_remove_margin_m", 0.006))
    z_max = float(tw.get("max_object_z_m", 0.35))
    x_min, x_max = float(tw["x_min_m"]), float(tw["x_max_m"])
    y_min, y_max = float(tw["y_min_m"]), float(tw["y_max_m"])

    keep = (
        (xyz_base[:, 2] > z_cut)
        & (xyz_base[:, 2] <= z_max)
        & (xyz_base[:, 0] >= x_min)
        & (xyz_base[:, 0] <= x_max)
        & (xyz_base[:, 1] >= y_min)
        & (xyz_base[:, 1] <= y_max)
    )
    xyz_kept = xyz_cam[keep]
    rgb_kept = rgb[keep]
    stats = {
        "raw_points": raw_count,
        "after_table_crop": int(len(xyz_kept)),
        "removed_table_or_oob": int(raw_count - len(xyz_kept)),
        "table_z_cut_m": round(z_cut, 5),
        "used_yolo_mask": bool(yolo_mask is not None),
    }
    return xyz_kept, rgb_kept, stats


def adapt_graspnet_candidates(
    grasp_array_17: np.ndarray,
    T_base_cam: np.ndarray,
    T_link6_tcp: np.ndarray,
    cfg: Dict[str, Any],
) -> Tuple[List[Dict[str, Any]], Dict[str, int]]:
    """Filter and transform GraspNet candidates into safe base_link TCP/pregrasp/lift poses."""
    gcfg = cfg["gripper_z_efg_c50"]
    tw = cfg["table_and_workspace"]

    max_w = float(gcfg["max_width_m"]) - float(gcfg.get("width_safety_margin_m", 0.004))
    min_w = float(gcfg.get("min_width_m", 0.004))
    depth_off = float(gcfg.get("approach_depth_offset_m", 0.0))
    max_tilt_deg = float(gcfg.get("max_tilt_from_down_deg", 45.0))
    force_topdown = bool(gcfg.get("force_topdown_approach", False))
    pre_backoff = float(gcfg.get("pregrasp_backoff_m", 0.080))
    lift_h = float(gcfg.get("lift_height_m", 0.120))
    z_floor = float(tw["safe_grasp_z_min_m"])
    x_min, x_max = float(tw["x_min_m"]), float(tw["x_max_m"])
    y_min, y_max = float(tw["y_min_m"]), float(tw["y_max_m"])
    min_score = float(cfg.get("stabilizer", {}).get("min_score", 0.10))

    T_tcp_link6 = np.linalg.inv(T_link6_tcp)

    counts = {
        "input": int(len(grasp_array_17)),
        "rej_score": 0,
        "rej_width": 0,
        "rej_tilt": 0,
        "rej_floor_z": 0,
        "rej_xy_bounds": 0,
        "accepted": 0,
    }
    accepted: List[Dict[str, Any]] = []
    down_vec = np.array([0.0, 0.0, -1.0], dtype=np.float64)

    for row in grasp_array_17:
        score = float(row[0])
        width = float(row[1])
        height = float(row[2])
        depth = float(row[3])
        R_cam_grasp = np.asarray(row[4:13], dtype=np.float64).reshape(3, 3)
        t_cam_grasp = np.asarray(row[13:16], dtype=np.float64)

        if score < min_score:
            counts["rej_score"] += 1
            continue
        if width < min_w or width > max_w:
            counts["rej_width"] += 1
            continue

        # GraspNet pose -> TCP pose in camera frame (+Z = approach, +X = closing)
        R_cam_tcp = R_cam_grasp @ R_GRASPNET_TO_TCP
        # Apply optional fingertip depth shift along TCP +Z (GraspNet +X)
        t_cam_tcp = t_cam_grasp + R_cam_tcp[:, 2] * (depth + depth_off)
        T_cam_tcp = make_transform(R_cam_tcp, t_cam_tcp)

        # Transform to base_link
        T_base_tcp = T_base_cam @ T_cam_tcp
        pos = T_base_tcp[:3, 3]
        approach_base = T_base_tcp[:3, 2]

        # Enforce downward-ish approach angle
        cos_ang = max(-1.0, min(1.0, float(np.dot(approach_base, down_vec))))
        tilt_deg = math.degrees(math.acos(cos_ang))
        if tilt_deg > max_tilt_deg:
            counts["rej_tilt"] += 1
            continue

        # Enforce calibrated XY task bounds
        if not (x_min <= pos[0] <= x_max and y_min <= pos[1] <= y_max):
            counts["rej_xy_bounds"] += 1
            continue

        # Enforce hard table safety Z floor
        if pos[2] < z_floor:
            counts["rej_floor_z"] += 1
            continue

        # Optionally project to pure vertical top-down approach (base_link -Z) while keeping closing yaw (+Y)
        if force_topdown:
            z_td = np.array([0.0, 0.0, -1.0], dtype=np.float64)
            y_proj = np.array([T_base_tcp[0, 1], T_base_tcp[1, 1], 0.0], dtype=np.float64)
            yn = float(np.linalg.norm(y_proj))
            y_td = (y_proj / yn) if yn > 1e-4 else np.array([0.0, 1.0, 0.0], dtype=np.float64)
            x_td = np.cross(y_td, z_td)
            R_td = np.column_stack((x_td, y_td, z_td))
            T_base_tcp = make_transform(R_td, pos)

        # Pre-grasp: strictly ABOVE the object in base_link +Z so arm approaches cleanly from top
        pre_pos = pos + np.array([0.0, 0.0, pre_backoff], dtype=np.float64)
        pre_pos[2] = max(pre_pos[2], z_floor + 0.040)
        T_base_pre = make_transform(T_base_tcp[:3, :3], pre_pos)

        # Lift: vertical +Z in base_link
        lift_pos = pos + np.array([0.0, 0.0, lift_h], dtype=np.float64)
        T_base_lift = make_transform(T_base_tcp[:3, :3], lift_pos)

        # Corresponding flange (link6) poses (for controllers planning link6 directly)
        T_base_link6_grasp = T_base_tcp @ T_tcp_link6
        T_base_link6_pre = T_base_pre @ T_tcp_link6
        T_base_link6_lift = T_base_lift @ T_tcp_link6

        counts["accepted"] += 1
        accepted.append(
            {
                "score": round(score, 4),
                "width_m": round(width, 5),
                "width_mm": round(width * 1000.0, 2),
                "height_m": round(height, 5),
                "depth_m": round(depth, 5),
                "tilt_from_down_deg": round(tilt_deg, 2),
                "tcp_grasp": pose_dict_from_matrix(T_base_tcp),
                "tcp_pregrasp": pose_dict_from_matrix(T_base_pre),
                "tcp_lift": pose_dict_from_matrix(T_base_lift),
                "flange_grasp": pose_dict_from_matrix(T_base_link6_grasp),
                "flange_pregrasp": pose_dict_from_matrix(T_base_link6_pre),
                "flange_lift": pose_dict_from_matrix(T_base_link6_lift),
            }
        )

    # Prefer high-score, narrow-edge, and near-vertical top-down grasps
    accepted.sort(
        key=lambda item: item["score"] - 0.015 * item["tilt_from_down_deg"] - 4.0 * item["width_m"],
        reverse=True,
    )
    return accepted, counts


class GraspStabilizer:
    """Multi-frame temporal clustering to prevent single-frame Top-1 jitter."""

    def __init__(
        self,
        window_frames: int = 5,
        min_cluster_hits: int = 3,
        pos_tol_m: float = 0.020,
        rot_tol_deg: float = 20.0,
    ) -> None:
        self.window_frames = max(1, int(window_frames))
        self.min_cluster_hits = max(1, int(min_cluster_hits))
        self.pos_tol_m = float(pos_tol_m)
        self.rot_tol_deg = float(rot_tol_deg)
        self._history: Deque[List[Dict[str, Any]]] = collections.deque(maxlen=self.window_frames)

    def clear(self) -> None:
        self._history.clear()

    def update(self, candidates: List[Dict[str, Any]]) -> Optional[Dict[str, Any]]:
        """Push one frame's adapted candidates and return a locked stable grasp if ready."""
        self._history.append(candidates[:10])
        if len(self._history) < self.min_cluster_hits:
            return None

        # Flatten latest frame's candidates as cluster seeds
        if not candidates:
            return None

        best_lock: Optional[Dict[str, Any]] = None
        best_rank = (-1, -1.0)  # (hits, mean_score)

        for seed in candidates[:10]:
            seed_T = np.asarray(seed["tcp_grasp"]["matrix"], dtype=np.float64)
            seed_p = seed_T[:3, 3]
            seed_R = seed_T[:3, :3]

            matched_frames = 0
            matched_scores: List[float] = []
            for frame_cands in self._history:
                frame_best = None
                for cand in frame_cands:
                    cT = np.asarray(cand["tcp_grasp"]["matrix"], dtype=np.float64)
                    dp = float(np.linalg.norm(cT[:3, 3] - seed_p))
                    if dp > self.pos_tol_m:
                        continue
                    ang = rotation_angle_deg(cT[:3, :3], seed_R)
                    if ang <= self.rot_tol_deg:
                        if frame_best is None or cand["score"] > frame_best["score"]:
                            frame_best = cand
                if frame_best is not None:
                    matched_frames += 1
                    matched_scores.append(frame_best["score"])

            if matched_frames >= self.min_cluster_hits:
                mean_score = float(np.mean(matched_scores))
                rank = (matched_frames, mean_score)
                if rank > best_rank:
                    best_rank = rank
                    locked = dict(seed)
                    locked["stability_hits"] = matched_frames
                    locked["stability_window"] = len(self._history)
                    locked["stability_mean_score"] = round(mean_score, 4)
                    best_lock = locked

        return best_lock


def make_table_collision_box(cfg: Dict[str, Any]) -> Dict[str, Any]:
    """Return MoveIt PlanningScene collision box dict for the calibrated desk."""
    tw = cfg["table_and_workspace"]
    sx, sy, sz = [float(v) for v in tw.get("collision_box_size_m", [0.80, 0.80, 0.04])]
    surface_z = float(tw["table_z_avg_m"])
    return {
        "id": "calibrated_work_table",
        "frame_id": cfg["frames"]["base_frame"],
        "size_xyz_m": [sx, sy, sz],
        "center_xyz_m": [0.0, 0.52, round(surface_z - sz * 0.5, 6)],
        "surface_z_m": surface_z,
    }
