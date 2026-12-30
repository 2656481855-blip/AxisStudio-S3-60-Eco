"""Frozen-snapshot grasp geometry; no ROS, camera or robot-control imports.

The model is read from the exact AxisJog/model_config.hpp used by SpeedJog.
GraspNet-to-TCP conversion reuses the existing grasp_core implementation, with
the active tool's opening cap and without silently changing a selected orientation.
"""
from __future__ import annotations

import copy
import hashlib
import importlib.util
import io
import json
import math
import os
from pathlib import Path
import re
import sys

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation
from tcp_profile import DEFAULT_OPENING_MM

ROOT = Path(__file__).resolve().parents[1]
MODEL_HEADER = ROOT.parent / "AxisJog" / "model_config.hpp"
LEGACY = (ROOT.parent / "Heatmap-grasp-reference" if os.name == "nt" else Path.home() / "ESTUN_ros_ws")
MAX_WIDTH_M = DEFAULT_OPENING_MM / 1000.
MIN_WIDTH_M = .005
DEPTH_RANGE_M = (.15, 1.20)
WRIST_LIMIT_DEG = 100.


class Rejected(ValueError):
    def __init__(self, code, message, **details):
        super().__init__(message)
        self.code, self.details = code, details


def digest(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def finite_vector(value, size, label):
    a = np.asarray(value, dtype=np.float64)
    if a.shape != (size,) or not np.isfinite(a).all():
        raise Rejected("invalid_input", f"{label}需要{size}个有限数值")
    return a


def transform(value):
    a = np.asarray(value, dtype=np.float64)
    if (a.shape != (4, 4) or not np.isfinite(a).all() or
            not np.allclose(a[3], [0, 0, 0, 1], atol=1e-9) or
            not np.allclose(a[:3, :3].T @ a[:3, :3], np.eye(3), atol=1e-5) or
            abs(np.linalg.det(a[:3, :3])-1) > 1e-5):
        raise Rejected("invalid_pose", "抓姿不是有效刚体变换")
    return a


def load_core(source=None):
    path = Path(source or LEGACY / "grasp_pipeline" / "grasp_core.py")
    spec = importlib.util.spec_from_file_location("axis_legacy_grasp_core", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


class Snapshot:
    def __init__(self, rgb, depth_m, mask, intrinsics, q_rad=None, xyz_camera_m=None):
        self.rgb, self.depth = np.asarray(rgb), np.asarray(depth_m)
        self.mask = np.asarray(mask)
        if (self.depth.ndim != 2 or not 1 <= self.depth.size <= 1920*1080 or
                self.depth.dtype.kind != "f" or self.rgb.shape != self.depth.shape+(3,) or
                self.rgb.dtype != np.uint8 or self.mask.shape != self.depth.shape or
                self.mask.dtype.kind not in "buif" or not np.isfinite(self.mask).all()):
            raise Rejected("invalid_snapshot", "需要同尺寸RGB、米制浮点深度和有限单通道目标掩膜")
        self.mask = self.mask > 0
        if not self.mask.any():
            raise Rejected("empty_mask", "未选择目标；不会回退为整桌推理")
        self.intrinsics = finite_vector(intrinsics, 4, "相机内参")
        fx, fy, cx, cy = self.intrinsics
        h, w = self.depth.shape
        if min(fx, fy) <= 0 or not (-.5 <= cx <= w-.5 and -.5 <= cy <= h-.5):
            raise Rejected("invalid_intrinsics", "相机内参与图像尺寸不匹配")
        self.q = None if q_rad is None else finite_vector(q_rad, 6, "实测关节角")
        valid = np.isfinite(self.depth) & (self.depth >= DEPTH_RANGE_M[0]) & (self.depth <= DEPTH_RANGE_M[1])
        self.rows, self.cols = np.nonzero(valid)
        z = self.depth[valid].astype(np.float64)
        if xyz_camera_m is not None:
            xyz = np.asarray(xyz_camera_m)
            if (xyz.shape != self.depth.shape+(3,) or xyz.dtype.kind != "f" or
                    not np.isfinite(xyz[valid]).all() or np.max(np.abs(xyz[valid]), initial=0) > 3. or
                    not np.allclose(xyz[valid, 2], z, atol=2e-5, rtol=1e-5)):
                raise Rejected("invalid_snapshot", "畸变校正点云与本帧米制深度不一致")
            self.scene = xyz[valid].astype(np.float32)
        else:
            self.scene = np.column_stack(((self.cols-cx)*z/fx, (self.rows-cy)*z/fy, z)).astype(np.float32)
        self.labels = self.mask[valid]
        self.colors = self.rgb[valid]
        self.target = self.scene[self.labels]
        self.target_colors = self.colors[self.labels]
        self.stats = dict(mask_pixels=int(self.mask.sum()), target_points=len(self.target),
                          scene_points=len(self.scene), valid_depth_fraction=float(self.labels.sum()/self.mask.sum()),
                          depth_range_m=list(DEPTH_RANGE_M), width=w, height=h,
                          projection="camera_deproject" if xyz_camera_m is not None else "pinhole")
        if len(self.target) == 0:
            raise Rejected("empty_target_depth", "所选目标没有有效深度点，请重新拍摄或调整掩膜", **self.stats)

    @classmethod
    def load(cls, path):
        path = Path(path)
        if not path.is_file() or path.stat().st_size > 64*1024*1024:
            raise Rejected("invalid_snapshot", "快照文件不存在或超过64MiB")
        frozen = path.read_bytes()
        if len(frozen) > 64*1024*1024:
            raise Rejected("invalid_snapshot", "快照文件超过64MiB")
        with np.load(io.BytesIO(frozen), allow_pickle=False) as data:
            required = {"rgb", "depth_m", "mask", "intrinsics"}
            if not required.issubset(data.files):
                raise Rejected("invalid_snapshot", "快照缺少RGB、米制深度、目标掩膜或内参")
            item = cls(*(data[k] for k in ("rgb", "depth_m", "mask", "intrinsics")),
                       data["q_rad"] if "q_rad" in data.files else None,
                       data["xyz_camera_m"] if "xyz_camera_m" in data.files else None)
        item.path = str(path.resolve())
        item.sha256 = hashlib.sha256(frozen).hexdigest()
        return item


class FrozenModel:
    def __init__(self, path=MODEL_HEADER):
        self.path = Path(path)
        frozen = self.path.read_bytes()
        source = frozen.decode("utf-8")
        self.sha256 = hashlib.sha256(frozen).hexdigest()
        def block(name):
            match = re.search(r"constexpr (?:Joint|Sphere|Pair|Box) "+name+r"\[\]=\{(.*?)\n\};", source, re.S)
            if not match:
                raise Rejected("model_invalid", "冻结模型缺少"+name)
            return match.group(1)
        def numbers(text):
            return np.array([float(x) for x in text.split(",")])
        self.limits = numbers(re.search(r"limits\[6\]=\{([^}]+)\}", source).group(1))
        self.end = int(re.search(r"constexpr int end=(\d+)", source).group(1))
        self.joints = []
        self.names = ["base_link"]
        for parent, axis, p, r, name in re.findall(r"\{(\d+),(-?\d+),\{([^}]+)\},\{([^}]+)\}\}, // (\w+)", block("joints")):
            self.joints.append((int(parent), int(axis), numbers(p), numbers(r).reshape(3, 3)))
            self.names.append(name)
        spheres = re.findall(r"\{(\d+),\{([^}]+)\},([^}]+)\}", block("spheres"))
        self.ball_links = np.array([int(x[0]) for x in spheres])
        self.ball_centers = np.array([numbers(x[1]) for x in spheres])
        self.ball_radii = np.array([float(x[2]) for x in spheres])
        self.pairs = [tuple(map(int, x)) for x in re.findall(r"\{(\d+),(\d+),(\d+),(\d+)\}", block("pairs"))]
        self.boxes = [(numbers(p), numbers(h)) for p, h in re.findall(r"\{\{([^}]+)\},\{([^}]+)\}\}", block("boxes"))]
        if len(self.joints) != 11 or len(spheres) != 280 or self.names[self.end] != "link_e":
            raise Rejected("model_invalid", "冻结模型链接或球数量与SpeedJog不一致")

    def chain(self, q):
        q = finite_vector(q, 6, "关节角")
        links = [np.eye(4)]
        for parent, axis, p, r in self.joints:
            local = np.eye(4)
            local[:3, 3], local[:3, :3] = p, r
            if axis >= 0:
                c, s = math.cos(q[axis]), math.sin(q[axis])
                local[:3, :3] = r @ np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
            links.append(links[parent] @ local)
        return np.asarray(links)

    def tcp(self, q):
        return self.chain(q)[self.end]

    def world_balls(self, q):
        links = self.chain(q)[self.ball_links]
        return np.einsum("nij,nj->ni", links[:, :3, :3], self.ball_centers)+links[:, :3, 3]

    def geometry(self, q):
        q = finite_vector(q, 6, "关节角")
        if np.any(np.abs(q) >= self.limits-.003):
            raise Rejected("joint_limit", "逆解或路径超出冻结关节限位")
        tip = self.tcp(q)[:3, 3]
        points = self.world_balls(q)
        for p, half in self.boxes:
            if np.linalg.norm(np.maximum(np.abs(tip-p)-half, 0)) <= .001:
                raise Rejected("static_collision", "TCP进入固定工作台/底座包络")
            gaps = np.linalg.norm(np.maximum(np.abs(points-p)-half, 0), axis=1)-self.ball_radii
            if np.min(gaps) <= .001:
                raise Rejected("static_collision", "路径进入固定工作台/底座包络")
        for a, b, c, d in self.pairs:
            gaps = np.linalg.norm(points[a:b, None]-points[None, c:d], axis=2)-self.ball_radii[a:b, None]-self.ball_radii[None, c:d]
            if np.min(gaps) <= .001:
                raise Rejected("self_collision", "路径进入机械臂自碰撞包络")
        return points

    def inverse(self, goal, seed, wrist_reference=None):
        goal = transform(goal)
        seed = finite_vector(seed, 6, "逆解起点")
        if np.any(np.abs(seed) >= self.limits-.003):
            raise Rejected("joint_limit", "逆解起点超出限位")
        lower, upper = -self.limits+.0030001, self.limits-.0030001
        if wrist_reference is not None:
            reference = float(wrist_reference)
            if not math.isfinite(reference):
                raise Rejected("invalid_input", "J6规划起点必须为有限数值")
            lower[5] = max(lower[5], reference-math.radians(WRIST_LIMIT_DEG))
            upper[5] = min(upper[5], reference+math.radians(WRIST_LIMIT_DEG))
            if lower[5] >= upper[5] or not lower[5] <= seed[5] <= upper[5]:
                raise Rejected("wrist_limit", "J6超出本次规划起点的±100°范围")
        def error(q):
            here = self.tcp(q)
            return np.r_[goal[:3, 3]-here[:3, 3], .25*Rotation.from_matrix(goal[:3, :3] @ here[:3, :3].T).as_rotvec()]
        fit = least_squares(error, seed, bounds=(lower, upper),
                            max_nfev=180, xtol=1e-11, ftol=1e-11, gtol=1e-11)
        actual = self.tcp(fit.x)
        position = float(np.linalg.norm(actual[:3, 3]-goal[:3, 3]))
        angle = float(Rotation.from_matrix(actual[:3, :3] @ goal[:3, :3].T).magnitude())
        if position > .0001 or angle > math.radians(.05):
            raise Rejected("ik_failed", "所选姿态未找到通过误差检查的逆解", position_error_mm=position*1000, angle_error_deg=math.degrees(angle))
        self.geometry(fit.x)
        return fit.x, dict(position_error_mm=position*1000, angle_error_deg=math.degrees(angle))


class Calibration:
    def __init__(self, model, core, request, snapshot):
        import yaml
        self.confirmed = request.get("confirmed") is True
        self.path = Path(request.get("profile_path") or LEGACY / "grasp_pipeline/config/grasp_pipeline.yaml")
        frozen = self.path.read_bytes()
        self.config = yaml.safe_load(frozen.decode("utf-8"))
        self.sha256 = hashlib.sha256(frozen).hexdigest()
        self.base_camera = None
        self.tcp, self.flange_camera = core.calibration_transforms(self.config)
        fixed_tcp = model.chain(np.zeros(6))[6]
        fixed_tcp = np.linalg.inv(fixed_tcp) @ model.tcp(np.zeros(6))
        if not np.allclose(fixed_tcp, self.tcp, atol=1e-7):
            raise Rejected("tcp_mismatch", "标定TCP与当前SpeedJog末端模型不一致")
        if self.confirmed:
            if request.get("mount", "eye_in_hand") != "eye_in_hand":
                raise Rejected("camera_mount", "现有profile仅适用于末端相机")
            if snapshot.q is None:
                raise Rejected("missing_measured_joints", "已确认手眼标定仍需要拍摄时的实测关节角")
            self.base_camera = model.chain(snapshot.q)[6] @ self.flange_camera
        self.config = copy.deepcopy(self.config)
        self.config["gripper_z_efg_c50"].update(max_width_m=.050, width_safety_margin_m=.004, force_topdown_approach=False)

    def metadata(self):
        return dict(confirmed=self.confirmed, mount="eye_in_hand", profile_sha256=self.sha256,
                    frame="base_link" if self.confirmed else "camera_color_optical_frame")


def symmetry_candidates(candidate, calibration, core):
    """Convert the two parallel-jaw grasp equivalents through the same TCP chain.

    GraspNet +X is the approach axis. R @ diag(1,-1,-1) exchanges the two
    fingers while preserving grasp translation and approach, including the
    existing depth offset. This is grasp equivalence, not whole-tool collision
    equivalence: both full robot paths still need the normal scene checks.
    """
    if not calibration.confirmed:
        raise Rejected("missing_confirmed_candidate", "对称抓姿求解需要已确认标定")
    original = finite_vector(candidate.get("adapted_grasp"), 17, "已适配抓姿")
    if not MIN_WIDTH_M <= original[1] <= MAX_WIDTH_M:
        raise Rejected("invalid_width", "对称抓姿不能改变已验证的夹爪开口")
    pose = np.eye(4)
    pose[:3, :3], pose[:3, 3] = original[4:13].reshape(3, 3), original[13:16]
    transform(pose)
    results = []
    for degrees in (0, 180):
        row = original.copy()
        if degrees:
            row[4:13] = (pose[:3, :3] @ np.diag([1., -1., -1.])).ravel()
        converted, counts = core.adapt_graspnet_candidates(
            row[None], calibration.base_camera, calibration.tcp, calibration.config)
        if not converted:
            raise Rejected("symmetry_conversion_failed", "等价抓姿未通过原标定转换", rotation_deg=degrees, rejected=counts)
        selected = copy.deepcopy(candidate)
        selected.update(adapted_grasp=row.tolist(),
                        camera_grasp=dict(rotation=row[4:13].reshape(3, 3).tolist(), translation_m=row[13:16].tolist()),
                        symmetry=dict(rotation_deg=degrees, axis="grasp_local_x", tcp_axis="local_z",
                                      whole_tool_collision_equivalent=False))
        selected.update({key: value for key, value in converted[0].items() if key.startswith(("tcp_", "flange_"))})
        selected["tilt_from_down_deg"] = converted[0]["tilt_from_down_deg"]
        results.append(selected)
    return results


def inner_labels(row, scene, labels):
    """Baseline jaw opening only. This does not certify real finger geometry."""
    local = (scene-np.asarray(row[13:16])) @ np.asarray(row[4:13]).reshape(3, 3)
    inside = ((local[:, 0] > row[3]-.06) & (local[:, 0] < row[3]) &
              (np.abs(local[:, 1]) < row[1]/2) & (np.abs(local[:, 2]) < row[2]/2))
    return int(np.sum(inside & labels)), int(np.sum(inside & ~labels))


def adapt_opening(row, target, max_width_m=MAX_WIDTH_M):
    """Derive a C50 opening only when the entire observed jaw section fits.

    Prediction width is a real finger spacing, not a scale-free score. Changing
    it creates a new candidate that must independently pass all collision tests.
    This preserves position, orientation, depth, height and the original row.
    """
    original = np.asarray(row, dtype=np.float64)
    if original.shape != (17,) or not np.isfinite(original).all():
        raise Rejected("invalid_grasp", "抓姿包含无效数值")
    if original[1] < MIN_WIDTH_M or not .001 <= original[2] <= .10 or not 0 < original[3] <= .10:
        raise Rejected("invalid_grasp", "抓姿开口、指高或深度无效")
    r = original[4:13].reshape(3, 3)
    if not np.allclose(r.T @ r, np.eye(3), atol=1e-4) or abs(np.linalg.det(r)-1) > 1e-4:
        raise Rejected("invalid_grasp", "抓姿旋转矩阵无效")
    adapted = original.copy()
    adapted[1] = min(max_width_m, float(original[1]))
    local = (np.asarray(target)-original[13:16]) @ r
    # Include 1 mm at the finger tips/base and height edges, so a section cannot
    # pass only because the points sit immediately outside an open-box test.
    section = ((local[:, 0] >= original[3]-.061) & (local[:, 0] <= original[3]+.001) &
               (np.abs(local[:, 2]) <= original[2]/2+.001))
    count = int(section.sum())
    if count < 3:
        raise Rejected("empty_target_section", "夹持截面中没有足够的选中目标点")
    half_extent = float(np.max(np.abs(local[section, 1])))
    allowance = adapted[1]/2-.001
    if half_extent > allowance:
        raise Rejected("target_too_wide", "选中目标截面不能落入C50开口，不能强制收窄",
                       required_width_mm=(2*half_extent+.002)*1000, available_width_mm=adapted[1]*1000)
    return adapted, dict(raw_grasp=original.tolist(), raw_width_m=float(original[1]),
                         adapted_width_m=float(adapted[1]), width_adapted=bool(original[1]>max_width_m),
                         observed_section_points=count, observed_section_half_extent_mm=half_extent*1000,
                         section_coverage=1., section_side_reserve_mm=1.)


def approach_body_points(row, scene):
    """All observed points against the baseline finger/base/approach boxes.

    The extra tip/base millimetre closes open-boundary gaps. No target or
    neighbour points are excluded. Real C50 mesh contact remains a later check.
    """
    local = (np.asarray(scene)-row[13:16]) @ row[4:13].reshape(3, 3)
    x, y, z = local.T
    half, height, end = row[1]/2, row[2]/2, row[3]
    vertical = np.abs(z) <= height+.001
    sideways = np.abs(y)
    fingers = vertical & (x >= end-.061) & (x <= end+.001) & (sideways >= half-.001) & (sideways <= half+.011)
    back = vertical & (x >= end-.171) & (x <= end-.059) & (sideways <= half+.011)
    return int(fingers.sum()), int(back.sum())


def distinct(row, chosen):
    r = np.asarray(row[4:13]).reshape(3, 3)
    for old in chosen:
        rr = np.asarray(old[4:13]).reshape(3, 3)
        angle = min(Rotation.from_matrix(r @ rr.T).magnitude(),
                    Rotation.from_matrix((r @ np.diag([1, -1, -1])) @ rr.T).magnitude())
        if np.linalg.norm(np.asarray(row[13:16])-old[13:16]) < .015 and angle < math.radians(20):
            return False
    return True


def hermite_samples(nodes):
    if not isinstance(nodes, list) or not 2 <= len(nodes) <= 4097:
        raise Rejected("invalid_path", "需要2至4097个最终轨迹节点")
    parsed = []
    for node in nodes:
        if not isinstance(node, dict) or type(node.get("t_us")) is not int:
            raise Rejected("invalid_path", "轨迹节点时间无效")
        q, v = finite_vector(node.get("q"), 6, "轨迹角度"), finite_vector(node.get("v"), 6, "轨迹速度")
        t = node["t_us"]
        if (not 0 <= t <= 85000000 or (parsed and not 0 < t-parsed[-1][0] <= 50000) or
                np.max(np.abs(v)) > math.radians(10)+1e-8):
            raise Rejected("invalid_path", "轨迹时序或速度超出当前控制器限制")
        parsed.append((t, q, v))
    if parsed[0][0] or np.any(parsed[0][2]) or np.any(parsed[-1][2]):
        raise Rejected("invalid_path", "轨迹必须从零时间和零速度开始并停稳结束")
    yield 0, parsed[0][1], .0
    for i in range(1, len(parsed)):
        ta, a, va = parsed[i-1]
        tb, b, vb = parsed[i]
        h = (tb-ta)*1e-6
        # <=2 ms time intervals and <=0.00035 rad per joint at the velocity cap.
        n = max(1, int(math.ceil(h/.002)))
        for j in range(1, n+1):
            u = j/n
            q = (2*u**3-3*u*u+1)*a+(u**3-2*u*u+u)*h*va+(-2*u**3+3*u*u)*b+(u**3-u*u)*h*vb
            yield i, q, ta*1e-6+u*h


def collision_classification(model, point, selected, link, capture_world):
    """Classify an observed return; never silently remove it from collision data."""
    if selected:
        if link in ("link_h1", "link_h2"):
            return "target_contact_geometry_unverified", "目标进入夹指扫掠球包络；指腹接触与穿透尚不能区分"
        return "selected_target_collision", "选中目标进入机械臂或夹爪非指腹部分的模型包络"
    if capture_world is not None:
        gaps = np.linalg.norm(capture_world-point, axis=1)-model.ball_radii
        if np.min(gaps) <= .003:
            name = model.names[model.ball_links[int(np.argmin(gaps))]]
            return "possible_robot_self_return", f"非目标点位于拍摄时{name}包络内，可能为机械臂自身回波；无法可靠剔除，保留阻挡"
    for center, half in model.boxes:
        if (np.all(np.abs(point[:2]-center[:2]) <= half[:2]+.003) and
                abs(point[2]-(center[2]+half[2])) <= .003):
            return "possible_table_return", "非目标点位于已标定台面附近，可能为桌面回波"
    return "observed_non_target_obstacle", "非目标观测点进入运动包络，可能来自邻物或其他障碍；不是目标接触豁免"


def check_wrist_path(nodes, reference):
    """Check J6 against its planning-start coordinate, including cubic extrema."""
    maximum, peak_time = 0., 0.
    # Preserve the normal node, time, velocity and endpoint validation.
    for _, q, seconds in hermite_samples(nodes):
        offset = abs(float(q[5])-reference)
        if offset > maximum:
            maximum, peak_time = offset, seconds
    # A 2 ms sample alone can miss a peak between samples. Each segment uses
    # exactly the same cubic Hermite interpolant as the controller/planner.
    for first, last in zip(nodes, nodes[1:]):
        duration = (last["t_us"]-first["t_us"])/1e6
        q0, q1, v0, v1 = first["q"][5], last["q"][5], first["v"][5], last["v"][5]
        b = duration*v0
        c = 3*(q1-q0)-duration*(2*v0+v1)
        d = 2*(q0-q1)+duration*(v0+v1)
        roots = np.roots([3*d, 2*c, b]) if d or c else []
        for root in roots:
            if abs(complex(root).imag) > 1e-10:
                continue
            u = float(complex(root).real)
            if 0 < u < 1:
                offset = abs(q0+b*u+c*u*u+d*u*u*u-reference)
                if offset > maximum:
                    maximum, peak_time = offset, first["t_us"]/1e6+duration*u
    if maximum > math.radians(WRIST_LIMIT_DEG)+1e-10:
        raise Rejected("wrist_limit", "路径中J6超过本次规划起点的±100°范围",
                       time_s=peak_time, max_wrist_offset_deg=math.degrees(maximum),
                       wrist_reference_rad=reference, wrist_limit_deg=WRIST_LIMIT_DEG)
    return math.degrees(maximum)


def check_scene_path(model, snapshot, calibration, nodes):
    if not calibration.confirmed:
        raise Rejected("calibration_unconfirmed", "未确认手眼标定，不能检查基座坐标轨迹")
    t = calibration.base_camera
    cloud = snapshot.scene @ t[:3, :3].T+t[:3, 3]
    tree = cKDTree(cloud)
    capture_world = model.world_balls(snapshot.q) if snapshot.q is not None else None
    minimum, checked = float("inf"), 0
    for index, q, seconds in hermite_samples(nodes):
        world = model.geometry(q)
        distance, nearest = tree.query(world, workers=1)
        gap = distance-model.ball_radii
        k = int(np.argmin(gap))
        minimum = min(minimum, float(gap[k]))
        checked += 1
        if gap[k] <= .003:
            selected = bool(snapshot.labels[int(nearest[k])])
            link = model.names[model.ball_links[k]]
            point = cloud[int(nearest[k])]
            code, message = collision_classification(model, point, selected, link, capture_world)
            classes = {}
            for sphere in np.flatnonzero(gap <= .003):
                idx = int(nearest[sphere])
                kind, _ = collision_classification(model, cloud[idx], bool(snapshot.labels[idx]),
                                                   model.names[model.ball_links[sphere]], capture_world)
                classes[kind] = classes.get(kind, 0)+1
            return dict(clear=False, reason=code, message=message,
                        link=link, sphere=k, target_point=selected, node=index, time_s=seconds,
                        point_base_m=point.tolist(), nearest_return_classes=classes,
                        self_returns_removed=0, classification_is_observational=True,
                        min_observed_gap_mm=minimum*1000, checked_samples=checked,
                        observed_scene_only=True, collision_margin_mm=3., contact_exemption=False)
    return dict(clear=True, min_observed_gap_mm=minimum*1000, checked_samples=checked,
                observed_scene_only=True, collision_margin_mm=3., contact_exemption=False,
                scope="2ms Hermite samples against all observed depth points and frozen robot spheres; no avoidance or unseen-space guarantee")
