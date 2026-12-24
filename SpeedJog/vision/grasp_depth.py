"""Local support-plane estimates for existing candidates. All geometry in base metres."""
import math
import numpy as np


# Open link_h1/h2 STL edges in the TCP plane, in metres.
TIP_HALF = np.array([.00925, .0505])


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


def _estimate(candidate, target, background):
    pose = np.asarray(candidate['tcp_grasp']['matrix'], dtype=float)
    center = pose[:3, 3]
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
    target, background = points[labels], points[~labels]
    for candidate in candidates:
        candidate['depth_profile'] = _estimate(candidate, target, background)


def clearance(profile, position, rotation, nominal_table=None):
    """Vertical gap at the lowest open fingertip edge, including slope and tilt."""
    a, b = profile['slope']
    dx, dy = position[:2]-profile['xy']
    # Open link_h1/h2 STL edges extend ±9.25 mm in X and ±50.5 mm in Y.
    # Use full open width even when the predicted object is narrower.
    normal = np.array([-a, -b, 1.])
    projected = normal @ rotation
    drop = np.abs(projected[:2]) @ TIP_HALF
    gap = float(position[2]-profile['table']-a*dx-b*dy-drop)
    if nominal_table is not None:
        flat_drop = np.abs(rotation[2,:2]) @ TIP_HALF
        gap = min(gap, float(position[2]-nominal_table-flat_drop))
    return gap


def options(candidate, rotation, nominal_table):
    """Try the fitted contact first, then retract along tool Z only if necessary."""
    raw = np.asarray(candidate['tcp_grasp']['xyz_m'], dtype=float)
    profile = candidate.get('depth_profile')
    if not profile:
        yield raw, dict(mode='original')
        return
    top = profile.get('height')
    table = profile['table']
    # Positive travel follows tool +Z. A tilted tool changes base XY and Z
    # together, so intersect its ray separately with each support plane.
    axis = rotation[:, 2]
    down = -float(axis[2])
    closing = down + float(np.dot(profile['slope'], axis[:2]))
    if min(down, closing) <= 1e-6:
        yield raw, dict(mode='original')
        return
    margin = .006+profile['noise']
    maximum = (clearance(profile,raw,rotation)-margin)/closing
    if nominal_table is not None:
        flat_drop = np.abs(rotation[2,:2]) @ TIP_HALF
        maximum = min(maximum, (raw[2]-nominal_table-flat_drop-margin)/down)
    fallback = min(0., maximum)
    choices = []
    if top is not None:
        surface = (raw[2]-table-top)/closing
        travel = min(maximum, surface+min(.60*top/closing, .060))
        choices.append((travel, 'fitted'))
    if not choices or abs(choices[0][0]-fallback)>1e-7:
        choices.append((fallback, 'raised' if fallback<0 else 'original'))
    for travel, mode in choices:
        point = raw + axis*travel
        yield point, dict(mode=mode, delta_mm=round(float(travel)*1000, 1),
                          height_mm=round(top*1000, 1) if top is not None else None,
                          insertion_mm=round(float(travel-surface)*1000, 1) if top is not None else None,
                          clearance_mm=round(clearance(profile, point, rotation, nominal_table)*1000, 1),
                          table_mm=round(table*1000, 1), slope_deg=profile['slope_deg'],
                          table_delta_mm=round((table-nominal_table)*1000, 1) if nominal_table is not None else None)


def near_table(profile, tcp, nominal_table=None):
    if not profile:
        return False
    pos = tcp[:3, 3]
    # Local fit only applies in the measured neighbourhood.
    return (np.linalg.norm(pos[:2]-profile['xy']) <= .105 and
            clearance(profile, pos, tcp[:3, :3], nominal_table) < .005+profile['noise'])
