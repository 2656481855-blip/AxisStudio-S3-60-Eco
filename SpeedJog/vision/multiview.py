"""Single wrist camera, multiple poses: alignment, voxel fusion and grasp merging.

This module is deliberately free of camera, network, robot and file-system side
effects.  The Windows vision service and the WSL inference workers import the
same pure numeric functions, so the rules exercised by the offline tests are the
ones used at runtime.

Conventions (same as the rest of SpeedJog):
  * every 4x4 transform is a rigid base/link6/camera pose in metres;
  * point arrays are (N, 3) float32 in the stated frame;
  * ``base_from_camera`` is T_base_camera = FK_base_link6(q) @ T_link6_camera;
  * camera optical frame: x right, y down, z forward.
"""
from __future__ import annotations

import copy
import math

import numpy as np

MODES = ("single", "dual", "triple")
MODE_ROLES = {"single": ("main",), "dual": ("main", "left"),
              "triple": ("main", "left", "right")}
ROLE_ORDER = ("main", "left", "right")
ROLE_LABELS = {
    "single": {"main": "主视角"},
    "dual": {"main": "主视角", "left": "侧视角"},
    "triple": {"main": "主视角", "left": "左侧", "right": "右侧"},
}
ROLE_BITS = {"main": 1, "left": 2, "right": 4}
DEFAULT_VOXEL_SIZE_M = 0.003  # background
TARGET_VOXEL_SIZE_M = 0.001
MIN_DEPTH_M = 0.15
MAX_DEPTH_M = 1.2
MAX_DISPLAY_POINTS = 150000
# 180-degree rotation about the gripper approach (TCP +Z) axis.
R_SYMMETRIC_180 = np.diag([-1.0, -1.0, 1.0])


def expected_roles(mode):
    if mode not in MODE_ROLES:
        raise ValueError("未知采集模式")
    return MODE_ROLES[mode]


def role_labels(mode):
    if mode not in ROLE_LABELS:
        raise ValueError("未知采集模式")
    return ROLE_LABELS[mode]


def rigid_inverse(T):
    T = np.asarray(T, dtype=np.float64)
    if T.shape != (4, 4):
        raise ValueError("变换矩阵必须是 4x4")
    R, t = T[:3, :3], T[:3, 3]
    out = np.eye(4, dtype=np.float64)
    out[:3, :3] = R.T
    out[:3, 3] = -R.T @ t
    return out


def as_rigid(T, label="变换"):
    """Validate and return a finite proper rigid 4x4 transform."""
    T = np.asarray(T, dtype=np.float64)
    if (T.shape != (4, 4) or not np.isfinite(T).all()
            or not np.allclose(T[3], [0, 0, 0, 1], atol=1e-8)
            or not np.allclose(T[:3, :3].T @ T[:3, :3], np.eye(3), atol=1e-5)
            or np.linalg.det(T[:3, :3]) < 0):
        raise ValueError("无效的" + label + "矩阵")
    return T


def make_transform(R, t):
    T = np.eye(4, dtype=np.float64)
    T[:3, :3] = np.asarray(R, dtype=np.float64)
    T[:3, 3] = np.asarray(t, dtype=np.float64)
    return T


def transform_points(T, points):
    T = np.asarray(T, dtype=np.float64)
    p = np.asarray(points, dtype=np.float64).reshape(-1, 3)
    return p @ T[:3, :3].T + T[:3, 3]


def vision_bias(offsets_deg):
    """Encoder to model radians. Apply exactly once inside forward geometry."""
    if offsets_deg is None:
        return np.zeros(6)
    if not isinstance(offsets_deg, (tuple, list, np.ndarray)) or any(
            isinstance(x, (bool, np.bool_)) or not isinstance(x, (float, int, np.number)) for x in offsets_deg):
        raise ValueError('联合标定需要六个角度数值')
    values = np.asarray(offsets_deg, dtype=float)
    if (values.shape != (6,) or not np.isfinite(values).all()
            or values[0] != 0 or values[5] != 0):
        raise ValueError('联合标定补偿无效，请切回普通手眼标定')
    return np.deg2rad(values)


def base_from_camera(base_from_link6, link6_from_camera):
    """T_base_camera = FK_base_link6(q) @ T_link6_camera."""
    return as_rigid(base_from_link6, "基座到法兰") @ as_rigid(link6_from_camera, "相机到手眼")


def target_center(points):
    pts = np.asarray(points, float).reshape(-1, 3)
    if not len(pts) or not np.isfinite(pts).all():
        raise ValueError('主视角缺少有效目标点')
    # A few background depths leaking through a shiny target must not
    # determine the radius or centre of the observation arc.
    return np.median(pts, axis=0)


def observation_pose(main, target, role, degrees, diagonal=0.):
    """Orbit in the main image's horizontal direction, even when looking straight down."""
    main = as_rigid(main)
    ray = np.asarray(target, float) - main[:3, 3]
    radius = np.linalg.norm(ray)
    if role not in ('left','right') or radius < 1e-6 or ray @ main[:3, 2] <= 0:
        raise ValueError('主视角目标或补拍方向无效')
    z = ray / radius
    y = np.cross(z, main[:3, 0])
    y /= np.linalg.norm(y)
    x = np.cross(y, z)
    a, b = math.radians(degrees), math.radians(diagonal)
    lateral = (1 if role == 'left' else -1)*math.cos(b)*x + math.sin(b)*y
    optical = math.cos(a)*z + math.sin(a)*lateral
    right = np.cross(y, optical)
    right /= np.linalg.norm(right)
    rotation = np.column_stack((right, np.cross(optical, right), optical))
    return make_transform(rotation, target-radius*optical)


def duplicate_view(pose, others, target):
    """Test measured centres and viewing rays, independent of roll and ICP."""
    center = as_rigid(pose)[:3, 3]
    ray = np.asarray(target) - center
    for role, other in others.items():
        previous = as_rigid(other)[:3, 3]
        old_ray = np.asarray(target) - previous
        angle = math.degrees(math.atan2(np.linalg.norm(np.cross(ray,old_ray)), ray@old_ray))
        if np.linalg.norm(center-previous) < .005 or angle < 2.:
            return role
    return None


def camera_points(depth, intrinsics):
    """Pinhole back-projection of every valid pixel to the optical frame.

    Current aligned D435i frames carry zero distortion coefficients.  A
    non-zero model is rejected instead of silently dropping the distortion.
    """
    depth = np.asarray(depth)
    if depth.ndim != 2:
        raise ValueError("深度图必须是二维")
    coeffs = np.asarray(intrinsics.get("coeffs", [0] * 5), dtype=float)
    if coeffs.size and np.any(np.abs(coeffs) > 1e-12):
        raise ValueError("多视角融合只支持无畸变内参（当前 RealSense 对齐深度为零系数）")
    fx, fy, ppx, ppy = (float(intrinsics[k]) for k in ("fx", "fy", "ppx", "ppy"))
    if not all(math.isfinite(v) for v in (fx, fy, ppx, ppy)) or fx <= 0 or fy <= 0:
        raise ValueError("相机内参无效")
    valid = np.isfinite(depth) & (depth >= MIN_DEPTH_M) & (depth <= MAX_DEPTH_M)
    v, u = np.nonzero(valid)
    z = depth[v, u].astype(np.float32)
    pts = np.column_stack(((u - ppx) / fx * z, (v - ppy) / fy * z, z)).astype(np.float32)
    return pts, valid


def view_cloud(rgb, depth, mask, intrinsics, base_from_camera_pose, role="main"):
    """Align one frozen RGB-D frame to base_link and return its coloured cloud.

    Target and environment pixels both stay in the returned cloud; ``target``
    marks which samples came from the selected object mask.
    """
    rgb = np.asarray(rgb)
    depth = np.asarray(depth)
    if rgb.dtype != np.uint8 or rgb.shape != tuple(depth.shape) + (3,):
        raise ValueError("彩色图和对齐深度的尺寸不一致")
    pose = as_rigid(base_from_camera_pose, "基座到相机")
    pts_cam, valid = camera_points(depth, intrinsics)
    if mask is None:
        target = np.zeros(pts_cam.shape[0], dtype=bool)
    else:
        mask = np.asarray(mask)
        if mask.shape != depth.shape:
            raise ValueError("目标掩膜与冻结画面的尺寸不匹配")
        target = (mask.reshape(-1)[np.flatnonzero(valid.reshape(-1))] > 0)
    pts_base = (transform_points(pose, pts_cam)).astype(np.float32)
    colors = rgb.reshape(-1, 3)[np.flatnonzero(valid.reshape(-1))].astype(np.uint8, copy=True)
    return dict(points_cam=pts_cam, points=pts_base, colors=colors, target=target,
                role=role, bit=ROLE_BITS.get(role, 0))


def _rotation_angle(R):
    c = (float(np.trace(R)) - 1.0) * 0.5
    return math.degrees(math.acos(max(-1.0, min(1.0, c))))


def voxel_fuse(clouds, voxel_size_m=None, *, target_voxel_size_m=None):
    """Average coloured points inside cubic voxels in the shared base frame.

    Default to fine object voxels and coarser context. An explicit single
    size retains uniform resolution for callers replaying older captures.
    Target and environment never share a key, even at different resolutions.
    """
    voxel = DEFAULT_VOXEL_SIZE_M if voxel_size_m is None else float(voxel_size_m)
    if target_voxel_size_m is None:
        target_voxel_size_m = TARGET_VOXEL_SIZE_M if voxel_size_m is None else voxel
    fine = float(target_voxel_size_m)
    if not all(math.isfinite(size) and .001 <= size <= .05 for size in (voxel, fine)):
        raise ValueError("体素边长应在 1–50 mm 之间")
    metadata = dict(voxel_size_m=voxel, target_voxel_size_m=fine,
                    voxel_policy="voxel-mean-v1" if fine == voxel else "voxel-mean-by-label-v2")
    points, colors, targets, bits = [], [], [], []
    for cloud in clouds:
        p = np.asarray(cloud["points"], dtype=np.float64).reshape(-1, 3)
        c = np.asarray(cloud["colors"], dtype=np.uint8).reshape(-1, 3)
        t = np.asarray(cloud["target"], dtype=bool).reshape(-1)
        if len(p) != len(c) or len(p) != len(t):
            raise ValueError("点云坐标、颜色、目标的点数不一致")
        ok = np.isfinite(p).all(axis=1) & (np.abs(p) < 20).all(axis=1)
        if not ok.all():
            p, c, t = p[ok], c[ok], t[ok]
        points.append(p); colors.append(c); targets.append(t)
        bits.append(np.full(len(p), int(cloud.get("bit", 0)), dtype=np.int32))
    if not points:
        return dict(points=np.empty((0, 3), np.float32), colors=np.empty((0, 3), np.uint8),
                    target=np.empty(0, bool), view_mask=np.empty(0, np.int32),
                    counts=np.empty(0, np.int32), source_points=0, overlap_points=0, **metadata)
    p = np.concatenate(points, axis=0)
    c = np.concatenate(colors, axis=0).astype(np.float64)
    t = np.concatenate(targets, axis=0)
    b = np.concatenate(bits, axis=0)
    ijk = np.floor(p / np.where(t, fine, voxel)[:, None]).astype(np.int64)
    # Signed 21-bit coordinates per axis; coordinates were bounded above by 20 m.
    offset = 1 << 20
    q = ijk + offset
    if (q < 0).any() or (q >= (1 << 21)).any():
        raise ValueError("点云坐标超出体素索引范围")
    key = ((q[:, 0] * (1 << 21) + q[:, 1]) * (1 << 21) + q[:, 2]) * 2 + t.astype(np.int64)
    unique, inverse, counts = np.unique(key, return_inverse=True, return_counts=True)
    n = len(unique)
    fused_points = np.empty((n, 3), dtype=np.float64)
    for axis in range(3):
        fused_points[:, axis] = np.bincount(inverse, weights=p[:, axis], minlength=n) / counts
    fused_colors = np.empty((n, 3), dtype=np.uint8)
    for axis in range(3):
        fused_colors[:, axis] = np.clip(np.rint(np.bincount(inverse, weights=c[:, axis], minlength=n) / counts), 0, 255).astype(np.uint8)
    # ``key`` ends with the target bit; the bit is identical inside every voxel group.
    fused_target = (unique & 1).astype(bool)
    view_mask = np.zeros(n, dtype=np.int32)
    for bit in np.unique(b):
        if bit == 0:
            continue
        members = np.zeros(n, dtype=bool)
        members[inverse[b == bit]] = True
        view_mask |= members.astype(np.int32) * int(bit)
    return dict(points=fused_points.astype(np.float32), colors=fused_colors,
                target=fused_target, view_mask=view_mask, counts=counts.astype(np.int32),
                **metadata,
                source_points=int(len(p)), overlap_points=int(np.count_nonzero(view_mask & (view_mask - 1))))


def fuse_views(view_specs, voxel_size_m=None, *, target_voxel_size_m=None):
    """Align each ``{role,rgb,depth,mask,intrinsics,base_from_camera}`` and fuse."""
    clouds, per_view = [], []
    for spec in view_specs:
        role = spec.get("role", "main")
        cloud = view_cloud(spec["rgb"], spec["depth"], spec.get("mask"), spec["intrinsics"],
                           spec["base_from_camera"], role)
        clouds.append(cloud)
        per_view.append(dict(role=role, points=int(len(cloud["points"])),
                             target_points=int(np.count_nonzero(cloud["target"])),
                             pose_ok=True))
    fused = voxel_fuse(clouds, voxel_size_m, target_voxel_size_m=target_voxel_size_m)
    fused["per_view"] = per_view
    fused["views_used"] = [item["role"] for item in per_view]
    return fused


def base_points_to_camera(points_base, base_from_camera_pose):
    """Express base-frame points in the main optical frame (for display/adapt)."""
    T = rigid_inverse(as_rigid(base_from_camera_pose, "基座到相机"))
    return transform_points(T, points_base).astype(np.float32)


def sample_display(fused, maximum=MAX_DISPLAY_POINTS, seed=20261225):
    """Keep at most ``maximum`` fused voxels, favouring the selected object."""
    pts, cols, tgt = fused["points"], fused["colors"], fused["target"]
    masks = fused.get("view_mask")
    counts = fused.get("counts")
    n = len(pts)
    if n <= maximum:
        out = dict(points=pts, colors=cols, target=tgt)
        if masks is not None:
            out["view_mask"] = masks
        return out
    rng = np.random.default_rng(seed)
    target_idx = np.flatnonzero(tgt); background_idx = np.flatnonzero(~tgt)
    nt = min(len(target_idx), max(1, maximum // 3))
    nb = min(len(background_idx), maximum - nt)
    nt = min(len(target_idx), maximum - nb)
    chosen = np.concatenate((rng.choice(target_idx, nt, replace=False) if nt else np.empty(0, np.int64),
                             rng.choice(background_idx, nb, replace=False) if nb else np.empty(0, np.int64)))
    chosen.sort()
    out = dict(points=pts[chosen], colors=cols[chosen], target=tgt[chosen])
    if masks is not None:
        out["view_mask"] = masks[chosen]
    return out


def project_points(points_camera, intrinsics):
    p = np.asarray(points_camera, dtype=np.float64).reshape(-1, 3)
    fx, fy, ppx, ppy = (float(intrinsics[k]) for k in ("fx", "fy", "ppx", "ppy"))
    z = p[:, 2]
    with np.errstate(divide="ignore", invalid="ignore"):
        u = p[:, 0] / z * fx + ppx
        v = p[:, 1] / z * fy + ppy
    return u, v, z


def side_prompt_points(target_points_base, side_base_from_camera_pose, side_depth, side_intrinsics,
                       max_points=10, abs_tol_m=0.012, rel_tol=0.03):
    """Project the main-view target cloud into a side view and pick visible seeds.

    Visible seeds agree with the side frame's measured depth.  The returned
    pixels guide SAM on the side RGB image; ``visible_mask`` is a geometric
    fallback/quick check, not a replacement for the SAM result.
    """
    depth = np.asarray(side_depth)
    if depth.ndim != 2:
        raise ValueError("侧视深度图必须是二维")
    h, w = depth.shape
    pts = np.asarray(target_points_base, dtype=np.float64).reshape(-1, 3)
    result = dict(points=[], box=None, visible_mask=np.zeros((h, w), dtype=bool),
                  projected=0, visible=0)
    if not len(pts):
        return result
    cam = transform_points(rigid_inverse(as_rigid(side_base_from_camera_pose, "基座到侧相机")), pts)
    u, v, z = project_points(cam, side_intrinsics)
    ok = np.isfinite(u) & np.isfinite(v) & np.isfinite(z) & (z > 0.05)
    ui = np.rint(u[ok]).astype(np.int64); vi = np.rint(v[ok]).astype(np.int64)
    zz = z[ok]
    inside = (ui >= 0) & (ui < w) & (vi >= 0) & (vi < h)
    ui, vi, zz = ui[inside], vi[inside], zz[inside]
    result["projected"] = int(len(ui))
    if not len(ui):
        return result
    measured = depth[vi, ui].astype(np.float64)
    tolerance = np.maximum(abs_tol_m, rel_tol * zz)
    good = np.isfinite(measured) & (measured > 0.03) & (np.abs(measured - zz) <= tolerance)
    ui, vi = ui[good], vi[good]
    if not len(ui):
        return result
    unique = np.unique(vi.astype(np.int64) * w + ui.astype(np.int64))
    py, px = np.divmod(unique, w)
    result["visible_mask"][py, px] = True
    result["visible"] = int(len(unique))
    # Greedy farthest-point sampling over visible pixels spreads SAM seeds.
    pts_px = np.column_stack((px, py)).astype(np.float64)
    chosen = [int(np.argmin(np.sum((pts_px - pts_px.mean(axis=0)) ** 2, axis=1)))]
    while len(chosen) < min(int(max_points), len(pts_px)):
        d2 = np.min(np.sum((pts_px[:, None, :] - pts_px[chosen][None, :, :]) ** 2, axis=2), axis=1)
        best = int(np.argmax(d2))
        if d2[best] <= 0:
            break
        chosen.append(best)
    result["points"] = [[int(px[i]), int(py[i])] for i in chosen]
    x0, y0 = int(px.min()), int(py.min()); x1, y1 = int(px.max()) + 1, int(py.max()) + 1
    margin = 3
    result["box"] = [max(0, x0 - margin), max(0, y0 - margin), min(w, x1 + margin), min(h, y1 + margin)]
    return result


def dedupe_candidates(candidates, pos_tol_m=0.012, angle_tol_deg=8.0,
                      width_tol_m=0.005, limit=12):
    """Union candidates from several views, merging jaw-symmetric duplicates.

    Two candidates are the same grasp when their TCP positions and widths agree
    and their orientations differ by either identity or a 180-degree turn about
    the gripper's own Z axis.  The higher-score member survives; its ``sources``
    list records every view that found it.  Candidates found by only one view
    are kept as-is (unless the final score-ranked list exceeds ``limit``).
    """
    def score(c):
        try:
            return float(c.get("score", 0.0))
        except (TypeError, ValueError):
            return 0.0

    order = sorted(enumerate(candidates), key=lambda pair: (-score(pair[1]), pair[0]))
    kept = []
    duplicates = 0
    for _, original in order:
        c = copy.deepcopy(original)
        role = c.get("view_role")
        sources = list(c.get("sources") or ([role] if role else []))
        try:
            Tc = np.asarray(c["tcp_grasp"]["matrix"], dtype=np.float64)
            if Tc.shape != (4, 4) or not np.isfinite(Tc).all():
                raise ValueError
        except (KeyError, TypeError, ValueError):
            c["sources"] = sources
            kept.append(c)
            continue
        match = None
        for other in kept:
            try:
                To = np.asarray(other["tcp_grasp"]["matrix"], dtype=np.float64)
            except (KeyError, TypeError, ValueError):
                continue
            if np.linalg.norm(Tc[:3, 3] - To[:3, 3]) > pos_tol_m:
                continue
            if abs(float(c.get("width_m", 0.0)) - float(other.get("width_m", 0.0))) > width_tol_m:
                continue
            D = To[:3, :3].T @ Tc[:3, :3]
            same = _rotation_angle(D) <= angle_tol_deg
            symmetric = _rotation_angle(R_SYMMETRIC_180.T @ D) <= angle_tol_deg
            if same or symmetric:
                match = other
                if symmetric:
                    c_sources = c.get("sources")
                    other["symmetric_duplicate"] = True
                break
        if match is not None:
            duplicates += 1
            merged = list(match.get("sources") or [])
            for item in sources:
                if item and item not in merged:
                    merged.append(item)
            match["sources"] = merged
            match["duplicate_count"] = int(match.get("duplicate_count", 0)) + 1
            continue
        c["sources"] = sources
        kept.append(c)
    return dict(candidates=kept[:int(limit)], removed=int(duplicates), total=int(len(candidates)))
