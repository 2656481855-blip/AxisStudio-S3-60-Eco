"""Local support-plane estimates for existing candidates. All geometry in base metres."""
import math
import numpy as np


# Open link_h1/h2 STL edges in the TCP plane, in metres.
TIP_HALF = np.array([.00925, .0505])


def contact_margin(profile):
    return .006+profile['noise'] if profile else .005


def model_surface(boxes, point, rotation):
    """Highest model surface under the open fingers, including overhang."""
    reach = np.abs(rotation[:2,:2]) @ TIP_HALF
    return max((float(center[2]+half[2]) for center, half in boxes
                if np.all(np.abs(point[:2]-center[:2]) <= half[:2]+reach)), default=None)


def _support(points):
    """Fit z = ax + by + c in coordinates centred on the proposed grasp XY."""
    if len(points) < 24:
        return None
    rng = np.random.default_rng(17)
    if len(points) > 3000:
        points = points[rng.choice(len(points), 3000, replace=False)]
    xy, z = points[:, :2], points[:, 2]
    tri = points[rng.integers(len(points), size=(64, 3))]
    normals = np.cross(tri[:, 1]-tri[:, 0], tri[:, 2]-tri[:, 0])
    valid = (np.abs(normals[:, 2]) > 1e-6) & (
        np.linalg.norm(normals[:, :2], axis=1) < .36*np.abs(normals[:, 2]))
    if not valid.any():
        return None
    slopes = -normals[valid, :2]/normals[valid, 2:3]
    p = tri[valid, 0]
    intercept = p[:, 2] - np.sum(p[:, :2]*slopes, axis=1)
    residual = xy[:, :1]*slopes[:, 0] + xy[:, 1:]*slopes[:, 1] + intercept - z[:, None]
    inliers = np.abs(residual) < .003
    keep = inliers[:, inliers.sum(axis=0).argmax()]
    design = np.column_stack((xy, np.ones(len(xy))))
    for _ in range(2):
        if keep.sum() < max(20, .45*len(points)):
            return None
        coeff, _, rank, _ = np.linalg.lstsq(design[keep], z[keep], rcond=None)
        if rank < 3 or np.linalg.norm(coeff[:2]) > .36:
            return None
        error = np.abs(design @ coeff-z)
        keep = error < .003
    # Do not extrapolate from a patch confined to one side of the object.
    if keep.sum() < max(20, .45*len(points)):
        return None
    angles = np.sort(np.arctan2(xy[keep, 1], xy[keep, 0]))
    if np.diff(np.r_[angles, angles[0]+2*math.pi]).max() >= math.pi:
        return None
    return coeff, float(np.percentile(error[keep], 90))


def contact(candidate):
    """Undo the reference adapter's translation along its ORIGINAL approach axis."""
    pose = np.asarray(candidate['tcp_grasp']['matrix'], dtype=float)
    depth = float(candidate.get('approach_m', candidate.get('depth_m', 0.)))
    if pose.shape != (4,4) or not np.isfinite(pose).all() or not math.isfinite(depth):
        raise ValueError('抓姿中心或深度无效')
    return pose[:3,3] - pose[:3,2]*depth, depth


def _estimate(candidate, target, background):
    pose = np.asarray(candidate['tcp_grasp']['matrix'], dtype=float)
    center, _ = contact(candidate)
    xy = center[:2]
    rel = background[:, :2]-xy
    r2 = np.sum(rel*rel, axis=1)
    ring = (r2 > .025**2) & (r2 < .105**2)
    plane = _support(np.column_stack((rel[ring], background[ring, 2])))
    if plane is None:
        return None
    coeff, noise = plane
    slope = coeff[:2]
    table = float(coeff[2])
    result = dict(xy=xy.tolist(), table=table, slope=slope.tolist(), noise=noise,
                  slope_deg=round(math.degrees(math.atan(np.linalg.norm(slope))), 1))
    # Only the cross section at the chosen closing line, not the tallest
    # surface elsewhere in the mask. Remove support leakage and depth spikes.
    delta = target[:, :2]-xy
    span = (target-center) @ pose[:3, :2]
    local = (np.abs(span[:, 0]) <= .012) & (np.abs(span[:, 1]) <= candidate['width_m']/2+.005)
    height = target[local, 2]-table-delta[local] @ slope
    height = height[height > max(.002, 2*noise)]
    if len(height) >= 12:
        result['height'] = float(np.percentile(height, 85))
    return result


def annotate(candidates, depth, mask, intrinsics, base_camera):
    """Attach observations without replacing, sorting or dropping any predictions."""
    if not candidates or mask is None or base_camera is None:
        return
    fx, fy, cx, cy = intrinsics
    y, x = np.nonzero(np.isfinite(depth) & (depth > 0))
    z = depth[y, x].astype(float)
    points = np.column_stack(((x-cx)*z/fx, (y-cy)*z/fy, z))
    points = points @ base_camera[:3, :3].T + base_camera[:3, 3]
    labels = mask[y, x].astype(bool)
    annotate_cloud(candidates, points, labels)


def annotate_cloud(candidates, points, labels):
    """Use the same base-frame geometry as the multi-view grasp estimate."""
    target, background = points[labels], points[~labels]
    for candidate in candidates:
        candidate['depth_profile'] = _estimate(candidate, target, background)


def clearance(profile, position, rotation):
    """Vertical gap at the lowest open fingertip edge, including slope and tilt."""
    a, b = profile['slope']
    dx, dy = position[:2]-profile['xy']
    # Open link_h1/h2 STL edges extend ±9.25 mm in X and ±50.5 mm in Y.
    # Use full open width even when the predicted object is narrower.
    normal = np.array([-a, -b, 1.])
    projected = normal @ rotation
    drop = np.abs(projected[:2]) @ TIP_HALF
    return float(position[2]-profile['table']-a*dx-b*dy-drop)


def finger_offset(tool_m):
    """TCP to the CAD fingertip midpoint, expressed in flange axes."""
    if tool_m is None:
        return np.zeros(3)
    from tcp_profile import physical_tip
    return np.asarray(physical_tip()) - np.asarray(tool_m)


def target(candidate, rotation, *, use_prediction=False, tip_delta=None):
    """Compute one object-relative goal independently of the static model."""
    center, predicted = contact(candidate)
    axis = rotation[:, 2]
    profile = candidate.get('depth_profile')
    fit = dict(mode='original', contact_mm=(center*1000).tolist())
    travel = predicted
    if profile:
        slope = np.asarray(profile['slope'], dtype=float)
        table = profile['table'] + float(slope @ (center[:2]-profile['xy']))
        top = profile.get('height')
        closing = -float(axis[2]) + float(slope @ axis[:2])
        if not all(map(math.isfinite, (closing, table, profile['noise']))) or profile['noise'] < 0:
            raise ValueError('局部支撑面数据无效')
        fit.update(table_mm=round(table*1000, 1),
                   slope_deg=round(math.degrees(math.atan(np.linalg.norm(slope))), 1))
        if top is not None:
            if not math.isfinite(top) or top <= 0 or closing <= 1.e-6 or axis[2] >= 0:
                raise ValueError('无法沿抓取方向确定物面深度')
            # Only the observed support may shorten insertion, and only
            # while the fingertips can still enter below the object top.
            insertion = min(.60*top/closing, .060)
            surface = (center[2]-table-top)/closing
            fingers = center if tip_delta is None else center + rotation @ tip_delta
            available = (clearance(profile,fingers,rotation)-contact_margin(profile))/closing - surface
            if use_prediction:
                insertion = predicted - surface
            elif 1.e-9 < available < insertion:
                insertion = available - 1.e-9
            travel = predicted if use_prediction else surface + insertion
            fit.update(mode='prediction' if use_prediction else 'fitted', height_mm=round(top*1000, 1),
                       insertion_mm=round(insertion*1000, 1))
    point = center + axis*travel
    fit.update(delta_mm=round(float(travel-predicted)*1000, 1), target_mm=(point*1000).tolist())
    return point, fit


def check_target(profile, point, rotation, model_table, fit, tip_delta=None):
    """Evaluate independent clearances at the proposed pose, before IK."""
    if not np.isfinite(point).all():
        return '视觉目标无效'
    gaps = []
    fingers = point if tip_delta is None else point + rotation @ tip_delta
    fit['finger_center_mm'] = (fingers*1000).tolist()
    if profile:
        gaps.append(clearance(profile, fingers, rotation))
        fit['visual_clearance_mm'] = round(gaps[-1]*1000, 1)
    if model_table is not None:
        gaps.append(float(point[2]-model_table-np.abs(rotation[2,:2]) @ TIP_HALF))
        fit['model_clearance_mm'] = round(gaps[-1]*1000, 1)
        fit['model_table_mm'] = round(model_table*1000, 1)
        if profile:
            fit['table_delta_mm'] = round((profile['table']-model_table)*1000, 1)
    if not gaps:
        return None
    fit['clearance_mm'] = round(min(gaps)*1000, 1)
    margin = contact_margin(profile)
    fit['required_clearance_mm'] = round(margin*1000, 2)
    if not all(map(math.isfinite, gaps)):
        return '支撑面间隙无效'
    if profile and gaps[0] < margin:
        return f'视觉目标与实测支撑面间隙不足（预计 {gaps[0]*1000:.2f} mm，需要 {margin*1000:.2f} mm）'
    if model_table is not None and gaps[-1] < margin:
        observed = f"视觉桌面 Z {fit['table_mm']:.1f} mm，" if profile else ''
        return (f"碰撞模型中 TCP 包络间隙 {gaps[-1]*1000:.2f} mm，需要 {margin*1000:.2f} mm。"
                f"{observed}模型表面 Z {model_table*1000:.1f} mm，目标 TCP Z {point[2]*1000:.1f} mm。")
    return None


def target_options(candidate, rotation, boxes, tip_delta=None):
    """Distinct valid depths on one contact ray, or the original diagnostic if none fit."""
    profile = candidate.get('depth_profile')
    def evaluate(use_prediction):
        point, fit = target(candidate, rotation, use_prediction=use_prediction,tip_delta=tip_delta)
        table = model_surface(boxes, point, rotation)
        return point, fit, check_target(profile, point, rotation, table, fit,tip_delta)

    point, fit, conflict = evaluate(False)
    primary = (point, fit, conflict)
    if fit['mode'] != 'fitted':
        return [primary]
    options = [] if conflict else [primary]
    predicted = contact(candidate)[1]
    if predicted > 0:
        # Reuse the prediction on the same contact ray. Never clamp Z to a
        # model surface or accept a fallback above the observed object.
        raw, original, error = evaluate(True)
        if (not error and original['insertion_mm'] > 0 and
                (conflict or np.linalg.norm(raw-point) > 1.e-6)):
            original['fitted_target_mm'] = fit['target_mm']
            original['fitted_insertion_mm'] = fit['insertion_mm']
            original['prediction_mm'] = round(predicted*1000, 2)
            options.append((raw, original, None))
    return options or [primary]


def resolve_target(candidate, rotation, boxes, tip_delta=None):
    """Single preview point. The motion planner compares every valid depth."""
    return target_options(candidate, rotation, boxes, tip_delta)[0]


def in_observation(profile, position):
    return bool(profile) and np.linalg.norm(position[:2]-profile['xy']) <= .105


def near_table(profile, tcp, tip_delta=None):
    pos = tcp[:3, 3]
    if tip_delta is not None:
        pos = pos + tcp[:3,:3] @ tip_delta
    return (in_observation(profile, pos) and
            clearance(profile, pos, tcp[:3, :3]) < .005+profile['noise'])
