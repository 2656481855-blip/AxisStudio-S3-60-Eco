"""Exact URDF forward kinematics and TCP / Task-Frame calibration solvers.

All internal calculations use SI units (meters, radians).
Read-only mathematical module: never communicates with or commands hardware.
"""

from __future__ import annotations

import math
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence, Tuple

import numpy as np

DEFAULT_XACRO_PATH = (
    Path(__file__).resolve().parent.parent
    / "src"
    / "s360eco_description"
    / "urdf"
    / "xacro"
    / "s360eco.xacro"
)

JOINT_NAMES = ("Joint1", "Joint2", "Joint3", "Joint4", "Joint5", "Joint6")


# ---------------------------------------------------------------------------
# SE(3) utilities (URDF convention: R = Rz(yaw) @ Ry(pitch) @ Rx(roll))
# ---------------------------------------------------------------------------


def make_transform(R: np.ndarray, t: Sequence[float]) -> np.ndarray:
    T = np.eye(4, dtype=np.float64)
    T[:3, :3] = np.asarray(R, dtype=np.float64)
    T[:3, 3] = np.asarray(t, dtype=np.float64)
    return T


def rot_from_rpy_rad(roll: float, pitch: float, yaw: float) -> np.ndarray:
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    Rx = np.array([[1.0, 0.0, 0.0], [0.0, cr, -sr], [0.0, sr, cr]], dtype=np.float64)
    Ry = np.array([[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]], dtype=np.float64)
    Rz = np.array([[cy, -sy, 0.0], [sy, cy, 0.0], [0.0, 0.0, 1.0]], dtype=np.float64)
    return Rz @ Ry @ Rx


def rpy_rad_from_rot(R: np.ndarray) -> Tuple[float, float, float]:
    """Extract fixed-axis XYZ (URDF roll-pitch-yaw) angles from rotation matrix."""
    R = np.asarray(R, dtype=np.float64)
    sy = -R[2, 0]
    sy_clamped = max(-1.0, min(1.0, float(sy)))
    pitch = math.asin(sy_clamped)
    if abs(math.cos(pitch)) > 1e-8:
        roll = math.atan2(float(R[2, 1]), float(R[2, 2]))
        yaw = math.atan2(float(R[1, 0]), float(R[0, 0]))
    else:
        # Gimbal lock
        roll = 0.0
        yaw = math.atan2(float(-R[0, 1]), float(R[1, 1]))
    return (roll, pitch, yaw)


def quat_xyzw_from_rot(R: np.ndarray) -> Tuple[float, float, float, float]:
    """Convert 3x3 rotation matrix to unit quaternion (x, y, z, w)."""
    R = np.asarray(R, dtype=np.float64)
    tr = float(np.trace(R))
    if tr > 0.0:
        s = math.sqrt(tr + 1.0) * 2.0
        w = 0.25 * s
        x = (R[2, 1] - R[1, 2]) / s
        y = (R[0, 2] - R[2, 0]) / s
        z = (R[1, 0] - R[0, 1]) / s
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2.0
        w = (R[2, 1] - R[1, 2]) / s
        x = 0.25 * s
        y = (R[0, 1] + R[1, 0]) / s
        z = (R[0, 2] + R[2, 0]) / s
    elif R[1, 1] > R[2, 2]:
        s = math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2.0
        w = (R[0, 2] - R[2, 0]) / s
        x = (R[0, 1] + R[1, 0]) / s
        y = 0.25 * s
        z = (R[1, 2] + R[2, 1]) / s
    else:
        s = math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2.0
        w = (R[1, 0] - R[0, 1]) / s
        x = (R[0, 2] + R[2, 0]) / s
        y = (R[1, 2] + R[2, 1]) / s
        z = 0.25 * s
    q = np.array([x, y, z, w], dtype=np.float64)
    q /= np.linalg.norm(q)
    return (float(q[0]), float(q[1]), float(q[2]), float(q[3]))


def rot_from_quat_xyzw(q: Sequence[float]) -> np.ndarray:
    arr = np.asarray(q, dtype=np.float64)
    norm = float(np.linalg.norm(arr))
    if norm < 1e-12:
        raise ValueError("四元数模长不能为 0")
    x, y, z, w = arr / norm
    return np.array(
        [
            [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)],
            [2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)],
            [2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)],
        ],
        dtype=np.float64,
    )


def rot_from_axis_angle(axis: Sequence[float], angle_rad: float) -> np.ndarray:
    a = np.asarray(axis, dtype=np.float64)
    n = float(np.linalg.norm(a))
    if n < 1e-12:
        return np.eye(3, dtype=np.float64)
    x, y, z = a / n
    c = math.cos(angle_rad)
    s = math.sin(angle_rad)
    C = 1.0 - c
    return np.array(
        [
            [x * x * C + c, x * y * C - z * s, x * z * C + y * s],
            [y * x * C + z * s, y * y * C + c, y * z * C - x * s],
            [z * x * C - y * s, z * y * C + x * s, z * z * C + c],
        ],
        dtype=np.float64,
    )


def rotation_angle_deg(R1: np.ndarray, R2: np.ndarray) -> float:
    R_rel = R1.T @ R2
    val = (float(np.trace(R_rel)) - 1.0) * 0.5
    val = max(-1.0, min(1.0, val))
    return math.degrees(math.acos(val))


def pose_dict_from_matrix(T: np.ndarray) -> Dict[str, Any]:
    R = T[:3, :3]
    t = T[:3, 3]
    roll, pitch, yaw = rpy_rad_from_rot(R)
    qx, qy, qz, qw = quat_xyzw_from_rot(R)
    return {
        "xyz_m": [round(float(v), 7) for v in t],
        "xyz_mm": [round(float(v * 1000.0), 4) for v in t],
        "rpy_rad": [round(float(v), 7) for v in (roll, pitch, yaw)],
        "rpy_deg": [round(math.degrees(float(v)), 4) for v in (roll, pitch, yaw)],
        "quat_xyzw": [round(float(v), 7) for v in (qx, qy, qz, qw)],
        "matrix": [[round(float(x), 7) for x in row] for row in T],
    }


def matrix_from_pose_input(data: Dict[str, Any]) -> np.ndarray:
    """Parse pose dict with xyz (m or mm) and rpy (deg/rad) or quat_xyzw."""
    if "xyz_m" in data:
        t = [float(v) for v in data["xyz_m"]]
    elif "xyz_mm" in data:
        t = [float(v) / 1000.0 for v in data["xyz_mm"]]
    else:
        raise ValueError("位姿缺少 xyz_m 或 xyz_mm")
    if len(t) != 3:
        raise ValueError("xyz 必须包含 3 个数值")

    if "quat_xyzw" in data and data["quat_xyzw"] is not None:
        R = rot_from_quat_xyzw(data["quat_xyzw"])
    elif "rpy_rad" in data and data["rpy_rad"] is not None:
        r, p, y = [float(v) for v in data["rpy_rad"]]
        R = rot_from_rpy_rad(r, p, y)
    elif "rpy_deg" in data and data["rpy_deg"] is not None:
        r, p, y = [math.radians(float(v)) for v in data["rpy_deg"]]
        R = rot_from_rpy_rad(r, p, y)
    else:
        R = np.eye(3, dtype=np.float64)
    return make_transform(R, t)


# ---------------------------------------------------------------------------
# URDF Kinematic Chain Loader
# ---------------------------------------------------------------------------


@dataclass
class UrdfJoint:
    name: str
    joint_type: str
    parent: str
    child: str
    origin_xyz: Tuple[float, float, float]
    origin_rpy: Tuple[float, float, float]
    axis: Tuple[float, float, float]
    limit_lower: Optional[float] = None
    limit_upper: Optional[float] = None

    def transform(self, q_rad: float = 0.0) -> np.ndarray:
        T_origin = make_transform(
            rot_from_rpy_rad(*self.origin_rpy), self.origin_xyz
        )
        if self.joint_type == "revolute" or self.joint_type == "continuous":
            return T_origin @ make_transform(rot_from_axis_angle(self.axis, q_rad), (0.0, 0.0, 0.0))
        if self.joint_type == "prismatic":
            d = np.asarray(self.axis, dtype=np.float64)
            n = float(np.linalg.norm(d))
            if n > 1e-12:
                d = d / n
            return T_origin @ make_transform(np.eye(3), d * q_rad)
        return T_origin


def _parse_vec3(text: Optional[str], default: Tuple[float, float, float]) -> Tuple[float, float, float]:
    if not text:
        return default
    parts = [float(p) for p in text.strip().split()]
    if len(parts) != 3:
        return default
    return (parts[0], parts[1], parts[2])


class RobotModel:
    """Exact kinematic model parsed from s360eco.xacro."""

    def __init__(self, xacro_path: Optional[Path] = None) -> None:
        self.xacro_path = Path(xacro_path) if xacro_path else DEFAULT_XACRO_PATH
        self.joints_by_name: Dict[str, UrdfJoint] = {}
        self.joints_by_child: Dict[str, UrdfJoint] = {}
        self._load()

    def _load(self) -> None:
        if not self.xacro_path.exists():
            raise FileNotFoundError(f"找不到机器人模型文件: {self.xacro_path}")
        tree = ET.parse(self.xacro_path)
        root = tree.getroot()
        for elem in root.findall("joint"):
            name = elem.attrib.get("name", "")
            jtype = elem.attrib.get("type", "fixed")
            parent_el = elem.find("parent")
            child_el = elem.find("child")
            if parent_el is None or child_el is None:
                continue
            origin_el = elem.find("origin")
            axis_el = elem.find("axis")
            limit_el = elem.find("limit")
            xyz = _parse_vec3(origin_el.attrib.get("xyz") if origin_el is not None else None, (0.0, 0.0, 0.0))
            rpy = _parse_vec3(origin_el.attrib.get("rpy") if origin_el is not None else None, (0.0, 0.0, 0.0))
            axis = _parse_vec3(axis_el.attrib.get("xyz") if axis_el is not None else None, (0.0, 0.0, 1.0))
            lower = float(limit_el.attrib["lower"]) if (limit_el is not None and "lower" in limit_el.attrib) else None
            upper = float(limit_el.attrib["upper"]) if (limit_el is not None and "upper" in limit_el.attrib) else None
            joint = UrdfJoint(
                name=name,
                joint_type=jtype,
                parent=parent_el.attrib.get("link", ""),
                child=child_el.attrib.get("link", ""),
                origin_xyz=xyz,
                origin_rpy=rpy,
                axis=axis,
                limit_lower=lower,
                limit_upper=upper,
            )
            self.joints_by_name[name] = joint
            self.joints_by_child[joint.child] = joint

    def chain(self, base_link: str, tip_link: str) -> List[UrdfJoint]:
        chain: List[UrdfJoint] = []
        cur = tip_link
        visited = set()
        while cur != base_link:
            if cur in visited or cur not in self.joints_by_child:
                raise ValueError(f"无法从 {base_link} 构建到 {tip_link} 的运动学链")
            visited.add(cur)
            j = self.joints_by_child[cur]
            chain.append(j)
            cur = j.parent
        chain.reverse()
        return chain

    def fk(
        self,
        joint_rad: Sequence[float],
        base_link: str = "base_link",
        tip_link: str = "link6",
    ) -> np.ndarray:
        if len(joint_rad) != 6:
            raise ValueError(f"需要 6 个关节角，实际收到 {len(joint_rad)} 个")
        q_map = {JOINT_NAMES[i]: float(joint_rad[i]) for i in range(6)}
        T = np.eye(4, dtype=np.float64)
        for j in self.chain(base_link, tip_link):
            T = T @ j.transform(q_map.get(j.name, 0.0))
        return T

    def fk_links(
        self,
        joint_rad: Sequence[float],
        base_link: str = "base_link",
        tip_link: str = "link6",
    ) -> List[Dict[str, Any]]:
        """Return 3D positions (mm) of every frame along the chain for visualization."""
        q_map = {JOINT_NAMES[i]: float(joint_rad[i]) for i in range(6)}
        T = np.eye(4, dtype=np.float64)
        out = [{"name": base_link, "xyz_mm": [0.0, 0.0, 0.0]}]
        for j in self.chain(base_link, tip_link):
            T = T @ j.transform(q_map.get(j.name, 0.0))
            out.append(
                {
                    "name": j.child,
                    "xyz_mm": [round(float(v * 1000.0), 3) for v in T[:3, 3]],
                }
            )
        return out

    def default_joint_e(self) -> Dict[str, Any]:
        j = self.joints_by_name.get("Joint_e")
        if j is None:
            T = np.eye(4, dtype=np.float64)
        else:
            T = j.transform(0.0)
        return pose_dict_from_matrix(T)

    def metadata(self) -> Dict[str, Any]:
        chain_j = self.chain("base_link", "link6")
        return {
            "xacro_path": str(self.xacro_path),
            "base_link": "base_link",
            "flange_link": "link6",
            "urdf_tip_link": "link_e",
            "chain_joints": [
                {
                    "name": j.name,
                    "type": j.joint_type,
                    "parent": j.parent,
                    "child": j.child,
                    "origin_xyz_m": list(j.origin_xyz),
                    "origin_rpy_rad": list(j.origin_rpy),
                    "axis": list(j.axis),
                    "lower_rad": j.limit_lower,
                    "upper_rad": j.limit_upper,
                }
                for j in chain_j
            ],
            "default_joint_e": self.default_joint_e(),
        }


# ---------------------------------------------------------------------------
# Sample conversion helper
# ---------------------------------------------------------------------------


def sample_flange_transform(sample: Dict[str, Any], model: RobotModel) -> np.ndarray:
    """Resolve a sample dict to its base_link -> link6 4x4 transform."""
    source_type = sample.get("input_type", "joints_rad")
    if source_type == "joints_rad" or ("joints_rad" in sample and sample["joints_rad"] is not None):
        return model.fk(sample["joints_rad"], "base_link", "link6")
    if source_type == "joints_deg" or ("joints_deg" in sample and sample["joints_deg"] is not None):
        return model.fk([math.radians(float(x)) for x in sample["joints_deg"]], "base_link", "link6")
    if "flange_pose" in sample and sample["flange_pose"] is not None:
        return matrix_from_pose_input(sample["flange_pose"])
    raise ValueError(f"采样 {sample.get('id', '?')} 缺少有效的关节角或法兰位姿")


# ---------------------------------------------------------------------------
# 1. N-Point Pivot TCP Position Solver (Four-point method generalized)
# ---------------------------------------------------------------------------


def solve_tcp_pivot(samples: List[Dict[str, Any]], model: RobotModel) -> Dict[str, Any]:
    """Solve R_i * p_tcp + t_i = P_world using linear least squares.

    Expects >= 4 enabled samples with distinct wrist orientations.
    """
    enabled = [s for s in samples if s.get("enabled", True)]
    if len(enabled) < 4:
        return {
            "ok": False,
            "error": f"至少需要 4 个有效采样本点，当前只有 {len(enabled)} 个",
            "enabled_count": len(enabled),
            "total_count": len(samples),
        }

    transforms = []
    for s in enabled:
        transforms.append(sample_flange_transform(s, model))

    n = len(enabled)
    A = np.zeros((3 * n, 6), dtype=np.float64)
    b = np.zeros((3 * n,), dtype=np.float64)
    I3 = np.eye(3, dtype=np.float64)

    for i, T in enumerate(transforms):
        R_i = T[:3, :3]
        t_i = T[:3, 3]
        A[3 * i : 3 * i + 3, :3] = R_i
        A[3 * i : 3 * i + 3, 3:] = -I3
        b[3 * i : 3 * i + 3] = -t_i

    sol, _, rank, svals = np.linalg.lstsq(A, b, rcond=None)
    p_tcp = sol[:3]
    p_world = sol[3:]

    cond_num = float(svals[0] / svals[-1]) if (len(svals) == 6 and svals[-1] > 1e-12) else float("inf")

    # Compute orientation spread (max pairwise angle)
    max_pair_deg = 0.0
    min_pair_deg = 180.0
    for i in range(n):
        for j in range(i + 1, n):
            ang = rotation_angle_deg(transforms[i][:3, :3], transforms[j][:3, :3])
            if ang > max_pair_deg:
                max_pair_deg = ang
            if ang < min_pair_deg:
                min_pair_deg = ang

    # Per-sample residuals
    per_sample = []
    res_norms_mm = []
    tcp_world_points_mm = []
    flange_points_mm = []
    for i, (s, T) in enumerate(zip(enabled, transforms)):
        R_i = T[:3, :3]
        t_i = T[:3, 3]
        pred_world = R_i @ p_tcp + t_i
        err_vec = pred_world - p_world
        err_mm = float(np.linalg.norm(err_vec) * 1000.0)
        res_norms_mm.append(err_mm)
        tcp_world_points_mm.append([round(float(v * 1000.0), 3) for v in pred_world])
        flange_points_mm.append([round(float(v * 1000.0), 3) for v in t_i])
        per_sample.append(
            {
                "id": s.get("id", i + 1),
                "label": s.get("label", f"P{i + 1}"),
                "error_mm": round(err_mm, 4),
                "error_xyz_mm": [round(float(v * 1000.0), 4) for v in err_vec],
                "flange_xyz_mm": [round(float(v * 1000.0), 3) for v in t_i],
                "tcp_world_mm": [round(float(v * 1000.0), 3) for v in pred_world],
            }
        )

    res_arr = np.asarray(res_norms_mm, dtype=np.float64)
    rms_mm = float(np.sqrt(np.mean(res_arr ** 2)))
    max_mm = float(np.max(res_arr))
    median_mm = float(np.median(res_arr))
    outlier_threshold_mm = max(2.0, median_mm * 2.5)
    for item in per_sample:
        item["is_outlier"] = bool(n >= 5 and item["error_mm"] > outlier_threshold_mm)

    warnings: List[str] = []
    if rank < 6 or cond_num > 50.0:
        warnings.append(f"矩阵条件数偏高 ({cond_num:.1f})，说明采样姿态旋转角度不足或绕单一轴旋转，求解可能不可靠！")
    elif cond_num > 20.0:
        warnings.append(f"矩阵条件数一般 ({cond_num:.1f})，建议增加绕不同轴（RX/RY/RZ）大角度倾斜的姿态。")
    if max_pair_deg < 25.0:
        warnings.append(f"最大姿态夹角仅 {max_pair_deg:.1f}°，强烈建议相邻姿态有 30°~60° 以上的多轴倾斜。")
    if rms_mm > 3.0:
        warnings.append(f"RMS 残差偏大 ({rms_mm:.3f} mm)，请检查是否有碰偏的点、松动支架或关节零位误差。")
    elif rms_mm > 1.5:
        warnings.append(f"RMS 残差 {rms_mm:.3f} mm（精度一般，抓取要求高时可剔除异常点并多采 2~4 点）。")
    if n < 6:
        warnings.append("当前有效点数为 %d，建议采集 6~10 个不同姿态以进一步压低误差并识别离群点。" % n)

    tcp_norm_mm = float(np.linalg.norm(p_tcp) * 1000.0)
    default_e = model.default_joint_e()
    delta_vs_urdf_mm = [
        round(float(p_tcp[k] * 1000.0 - default_e["xyz_mm"][k]), 4) for k in range(3)
    ]

    return {
        "ok": True,
        "enabled_count": n,
        "total_count": len(samples),
        "rank": int(rank),
        "condition_number": round(cond_num, 3) if math.isfinite(cond_num) else None,
        "singular_values": [round(float(v), 5) for v in svals],
        "max_pair_angle_deg": round(max_pair_deg, 2),
        "min_pair_angle_deg": round(min_pair_deg, 2),
        "tcp_offset_m": [round(float(v), 7) for v in p_tcp],
        "tcp_offset_mm": [round(float(v * 1000.0), 4) for v in p_tcp],
        "tcp_norm_mm": round(tcp_norm_mm, 4),
        "pivot_world_m": [round(float(v), 7) for v in p_world],
        "pivot_world_mm": [round(float(v * 1000.0), 4) for v in p_world],
        "delta_vs_default_link_e_mm": delta_vs_urdf_mm,
        "rms_error_mm": round(rms_mm, 4),
        "max_error_mm": round(max_mm, 4),
        "median_error_mm": round(median_mm, 4),
        "outlier_threshold_mm": round(outlier_threshold_mm, 3),
        "quality": (
            "excellent" if (rms_mm <= 0.8 and cond_num <= 20.0 and max_pair_deg >= 30.0)
            else "good" if (rms_mm <= 1.8 and cond_num <= 35.0 and max_pair_deg >= 25.0)
            else "warn"
        ),
        "warnings": warnings,
        "per_sample": per_sample,
        "flange_points_mm": flange_points_mm,
        "tcp_world_points_mm": tcp_world_points_mm,
    }


# ---------------------------------------------------------------------------
# 2. Optional 6-point TCP Orientation Solver (tool frame in link6)
# ---------------------------------------------------------------------------


def solve_tcp_orientation(
    p_tcp_m: Sequence[float],
    ref_pose_T: np.ndarray,
    p_origin_world_m: Sequence[float],
    p_axis1_world_m: Sequence[float],
    p_axis2_world_m: Sequence[float],
    convention: str = "z_then_xz",
) -> Dict[str, Any]:
    """Compute tool rotation R_{link6}^{tcp} from 3 touched world points.

    conventions:
      - 'z_then_xz': +Z along (origin -> axis1), +X in plane (origin, axis1, axis2)
      - 'x_then_xy': +X along (origin -> axis1), +Y in plane (origin, axis1, axis2)
    """
    p0 = np.asarray(p_origin_world_m, dtype=np.float64)
    p1 = np.asarray(p_axis1_world_m, dtype=np.float64)
    p2 = np.asarray(p_axis2_world_m, dtype=np.float64)

    v1 = p1 - p0
    v2 = p2 - p0
    n1 = float(np.linalg.norm(v1))
    n2 = float(np.linalg.norm(v2))
    if n1 < 1e-4 or n2 < 1e-4:
        raise ValueError("姿态示教点距离过近（< 0.1 mm），无法确定方向")

    if convention == "x_then_xy":
        x_w = v1 / n1
        z_w = np.cross(x_w, v2)
        nz = float(np.linalg.norm(z_w))
        if nz < 1e-5:
            raise ValueError("三点共线，无法构建工具坐标系")
        z_w /= nz
        y_w = np.cross(z_w, x_w)
    else:
        # Default ROS/MoveIt tool convention: +Z = approach (pointing forward)
        z_w = v1 / n1
        y_w = np.cross(z_w, v2)
        ny = float(np.linalg.norm(y_w))
        if ny < 1e-5:
            raise ValueError("三点共线，无法构建工具坐标系")
        y_w /= ny
        x_w = np.cross(y_w, z_w)

    R_base_tcp = np.column_stack([x_w, y_w, z_w])
    R_base_flange = ref_pose_T[:3, :3]
    R_flange_tcp = R_base_flange.T @ R_base_tcp
    T_flange_tcp = make_transform(R_flange_tcp, p_tcp_m)

    ortho_err_deg = abs(90.0 - math.degrees(math.acos(max(-1.0, min(1.0, float(np.dot(v1 / n1, v2 / n2)))))))
    return {
        "ok": True,
        "convention": convention,
        "T_link6_tcp": pose_dict_from_matrix(T_flange_tcp),
        "T_base_tcp_at_ref": pose_dict_from_matrix(make_transform(R_base_tcp, p0)),
        "axis1_distance_mm": round(n1 * 1000.0, 3),
        "axis2_distance_mm": round(n2 * 1000.0, 3),
        "input_orthogonality_err_deg": round(ortho_err_deg, 3),
    }


# ---------------------------------------------------------------------------
# 3. Eye-in-Hand Extrinsic Preservation Calculator
# ---------------------------------------------------------------------------


def preserve_handeye_extrinsic(
    old_link6_to_e: Dict[str, Any],
    old_e_to_cam: Dict[str, Any],
    new_link6_to_tcp: Dict[str, Any],
    camera_frame: str = "camera_color_optical_frame",
    new_tcp_frame: str = "link_e",
) -> Dict[str, Any]:
    """Recompute camera extrinsics when updating TCP without redoing hand-eye.

    T_{link6}^{cam} = T_{link6}^{old_link_e} @ T_{old_link_e}^{cam}
    T_{new_tcp}^{cam} = inv(T_{link6}^{new_tcp}) @ T_{link6}^{cam}
    """
    T_6_e = matrix_from_pose_input(old_link6_to_e)
    T_e_c = matrix_from_pose_input(old_e_to_cam)
    T_6_tcp = matrix_from_pose_input(new_link6_to_tcp)

    T_6_c = T_6_e @ T_e_c
    T_tcp_c = np.linalg.inv(T_6_tcp) @ T_6_c

    # Verify round-trip invariance
    round_trip_err = float(np.linalg.norm(T_6_tcp @ T_tcp_c - T_6_c))

    p6c = pose_dict_from_matrix(T_6_c)
    ptc = pose_dict_from_matrix(T_tcp_c)
    ptcp = pose_dict_from_matrix(T_6_tcp)

    def _tf_cmd(parent: str, child: str, p: Dict[str, Any]) -> str:
        x, y, z = p["xyz_m"]
        qx, qy, qz, qw = p["quat_xyzw"]
        return (
            f"ros2 run tf2_ros static_transform_publisher "
            f"--x {x:.6f} --y {y:.6f} --z {z:.6f} "
            f"--qx {qx:.6f} --qy {qy:.6f} --qz {qz:.6f} --qw {qw:.6f} "
            f"--frame-id {parent} --child-frame-id {child}"
        )

    def _urdf_joint(name: str, parent: str, child: str, p: Dict[str, Any]) -> str:
        x, y, z = p["xyz_m"]
        r, pi, ya = p["rpy_rad"]
        return (
            f'<joint name="{name}" type="fixed">\n'
            f'  <origin xyz="{x:.6f} {y:.6f} {z:.6f}" rpy="{r:.6f} {pi:.6f} {ya:.6f}"/>\n'
            f'  <parent link="{parent}"/>\n'
            f'  <child link="{child}"/>\n'
            f'</joint>'
        )

    return {
        "ok": True,
        "round_trip_frobenius_err": round(round_trip_err, 12),
        "T_link6_cam": p6c,
        "T_new_tcp_cam": ptc,
        "T_link6_new_tcp": ptcp,
        "recommended_tf_cmd": _tf_cmd("link6", camera_frame, p6c),
        "child_tf_cmd": _tf_cmd(new_tcp_frame, camera_frame, ptc),
        "tcp_urdf_xml": _urdf_joint("Joint_e", "link6", new_tcp_frame, ptcp),
        "cam_on_link6_urdf_xml": _urdf_joint("camera_mount_joint", "link6", camera_frame, p6c),
        "cam_on_tcp_urdf_xml": _urdf_joint("camera_mount_joint", new_tcp_frame, camera_frame, ptc),
    }


# ---------------------------------------------------------------------------
# 4. ChArUco 3/4-Point Task Frame & Table Height Solver
# ---------------------------------------------------------------------------


def solve_task_frame(
    p_origin_mm: Sequence[float],
    p_x_mm: Sequence[float],
    p_y_mm: Sequence[float],
    p_diag_mm: Optional[Sequence[float]] = None,
    expected_x_mm: float = 100.0,
    expected_y_mm: float = 140.0,
    board_thickness_mm: float = 0.0,
) -> Dict[str, Any]:
    """Build right-handed task/table frame from 3 ChArUco outer corners + optional 4th check point."""
    O = np.asarray(p_origin_mm, dtype=np.float64) / 1000.0
    Px = np.asarray(p_x_mm, dtype=np.float64) / 1000.0
    Py = np.asarray(p_y_mm, dtype=np.float64) / 1000.0

    vx = Px - O
    vy = Py - O
    lx = float(np.linalg.norm(vx))
    ly = float(np.linalg.norm(vy))
    if lx < 1e-4 or ly < 1e-4:
        raise ValueError("角点间距过小，无法构建任务区坐标系")

    ux = vx / lx
    uy_raw = vy / ly
    z_raw = np.cross(ux, uy_raw)
    nz = float(np.linalg.norm(z_raw))
    if nz < 1e-4:
        raise ValueError("三点近似共线，无法构建任务区坐标系")
    uz = z_raw / nz
    uy = np.cross(uz, ux)

    z_flipped = False
    if uz[2] < 0.0:
        # Remind user if normal points downward
        z_flipped = True

    R = np.column_stack([ux, uy, uz])
    T_base_task = make_transform(R, O)

    ortho_err_deg = abs(90.0 - math.degrees(math.acos(max(-1.0, min(1.0, float(np.dot(ux, uy_raw)))))))
    len_x_mm = lx * 1000.0
    len_y_mm = ly * 1000.0
    err_x_mm = len_x_mm - expected_x_mm
    err_y_mm = len_y_mm - expected_y_mm
    expected_diag_mm = math.hypot(expected_x_mm, expected_y_mm)

    diag_info: Optional[Dict[str, Any]] = None
    if p_diag_mm is not None and len(p_diag_mm) == 3:
        Pd = np.asarray(p_diag_mm, dtype=np.float64) / 1000.0
        vd = Pd - O
        planarity_mm = float(np.dot(vd, uz) * 1000.0)
        diag_len_mm = float(np.linalg.norm(vd) * 1000.0)
        pred_d = O + vx + vy
        parallelogram_err_mm = float(np.linalg.norm(Pd - pred_d) * 1000.0)
        diag_info = {
            "diagonal_mm": round(diag_len_mm, 3),
            "expected_diagonal_mm": round(expected_diag_mm, 3),
            "diagonal_error_mm": round(diag_len_mm - expected_diag_mm, 3),
            "planarity_error_mm": round(planarity_mm, 3),
            "parallelogram_error_mm": round(parallelogram_err_mm, 3),
        }

    avg_z_mm = float(np.mean([O[2], Px[2], Py[2]]) * 1000.0)
    if p_diag_mm is not None and len(p_diag_mm) == 3:
        avg_z_mm = float(np.mean([O[2], Px[2], Py[2], float(p_diag_mm[2]) / 1000.0]) * 1000.0)
    table_z_mm = avg_z_mm - board_thickness_mm

    warnings = []
    if z_flipped:
        warnings.append("计算得到的 +Z 法向朝下（与 base_link +Z 相反）！请交换 Px 与 Py 的顺序使 X×Y 朝上。")
    if abs(err_x_mm) > 2.5 or abs(err_y_mm) > 2.5:
        warnings.append(f"实测边长偏差偏大（ΔX={err_x_mm:+.2f} mm, ΔY={err_y_mm:+.2f} mm），请检查打印缩放比例、TCP 精度或触碰点。")
    if ortho_err_deg > 1.5:
        warnings.append(f"XY 轴正交误差为 {ortho_err_deg:.2f}°，正常应 ≤ 1°。")
    if diag_info and abs(diag_info["planarity_error_mm"]) > 2.0:
        warnings.append(f"第 4 校验点平面度误差 {diag_info['planarity_error_mm']:+.2f} mm，标定板可能未压平或 TCP 偏了。")

    return {
        "ok": True,
        "T_base_task": pose_dict_from_matrix(T_base_task),
        "length_x_mm": round(len_x_mm, 3),
        "expected_x_mm": round(expected_x_mm, 3),
        "error_x_mm": round(err_x_mm, 3),
        "length_y_mm": round(len_y_mm, 3),
        "expected_y_mm": round(expected_y_mm, 3),
        "error_y_mm": round(err_y_mm, 3),
        "orthogonality_error_deg": round(ortho_err_deg, 3),
        "board_top_z_mm": round(avg_z_mm, 3),
        "table_z_mm": round(table_z_mm, 3),
        "table_z_m": round(table_z_mm / 1000.0, 6),
        "z_points_up": not z_flipped,
        "diag_check": diag_info,
        "warnings": warnings,
        "moveit_collision_box_snippet": {
            "frame_id": "base_link",
            "surface_z_m": round(table_z_mm / 1000.0, 5),
            "thickness_m": 0.04,
            "center_z_m": round(table_z_mm / 1000.0 - 0.02, 5),
            "size_xyz_m": [0.8, 0.8, 0.04],
        },
    }


# ---------------------------------------------------------------------------
# 5. Synthetic Demo Data Generator (for offline self-check)
# ---------------------------------------------------------------------------


def generate_demo_samples(
    model: RobotModel,
    true_tcp_mm: Tuple[float, float, float] = (-0.4, -10.0, 224.5),
    pivot_world_mm: Tuple[float, float, float] = (380.0, 0.0, 120.0),
    noise_mm: float = 0.25,
    seed: int = 42,
) -> List[Dict[str, Any]]:
    """Generate 8 diverse synthetic flange poses pivoting accurately around one point."""
    rng = np.random.default_rng(seed)
    p_tcp = np.asarray(true_tcp_mm, dtype=np.float64) / 1000.0
    p_w = np.asarray(pivot_world_mm, dtype=np.float64) / 1000.0

    # Diverse tool orientations (pointing downward with tilts in multiple directions)
    eulers_deg = [
        (180.0, 0.0, 0.0),
        (152.0, 10.0, 15.0),
        (208.0, -8.0, -10.0),
        (180.0, 28.0, 25.0),
        (180.0, -28.0, -20.0),
        (160.0, -22.0, 48.0),
        (200.0, 24.0, -45.0),
        (170.0, 18.0, 75.0),
    ]
    samples: List[Dict[str, Any]] = []
    for idx, (rx, ry, rz) in enumerate(eulers_deg, start=1):
        R = rot_from_rpy_rad(math.radians(rx), math.radians(ry), math.radians(rz))
        noise = rng.normal(0.0, noise_mm / 1000.0, size=3)
        t = p_w - R @ p_tcp + noise
        T = make_transform(R, t)
        pd = pose_dict_from_matrix(T)
        samples.append(
            {
                "id": idx,
                "label": f"DEMO-{idx}",
                "enabled": True,
                "input_type": "flange_pose",
                "flange_pose": {
                    "xyz_mm": pd["xyz_mm"],
                    "rpy_deg": pd["rpy_deg"],
                },
                "source": "demo",
                "note": f"模拟多轴倾斜姿态 ({rx:.0f}, {ry:.0f}, {rz:.0f})°",
            }
        )
    return samples
