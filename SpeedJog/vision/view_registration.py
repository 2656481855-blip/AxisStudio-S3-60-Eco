"""Per-capture alignment. The main image and stored hand-eye transform stay fixed."""
import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation
from multiview import as_rigid, camera_points, make_transform, transform_points


def _frame(rgb, depth, intrinsics, pose):
    import cv2 as cv
    points, valid = camera_points(depth, intrinsics)
    xyz = np.full((*depth.shape, 3), np.nan)
    xyz[valid] = transform_points(pose, points)
    # Suppress mixed-depth pixels before looking up SIFT correspondences.
    median = cv.medianBlur(np.asarray(depth, np.float32), 5)
    valid &= np.abs(depth - median) < .003
    gray = cv.cvtColor(rgb, cv.COLOR_RGB2GRAY)
    keys, desc = cv.SIFT_create(contrastThreshold=.016).detectAndCompute(gray, None)
    if desc is None:
        return xyz, valid, None, None
    uv = np.rint([k.pt for k in keys]).astype(int)
    return xyz, valid, desc, uv


def _matches(side, main, target):
    import cv2 as cv
    def ratio(a, b):
        return {m.queryIdx: m.trainIdx for m, n in cv.BFMatcher().knnMatch(a, b, k=2)
                if m.distance < .8*n.distance}
    if any(f[2] is None or len(f[2]) < 2 for f in (side, main)):
        return np.empty((0, 3)), np.empty((0, 3))
    forward, back = ratio(side[2], main[2]), ratio(main[2], side[2])
    seen_a, seen_b, pairs = set(), set(), []
    for i, j in forward.items():
        if back.get(j) != i:
            continue
        a, b = tuple(side[3][i, ::-1]), tuple(main[3][j, ::-1])
        if a in seen_a or b in seen_b:
            continue
        if any(not (0 <= y < f[1].shape[0] and 0 <= x < f[1].shape[1] and f[1][y,x])
               for (y,x), f in ((a, side), (b, main))):
            continue
        if target[b]:
            continue
        seen_a.add(a)
        seen_b.add(b)
        pairs.append((side[0][a], main[0][b]))
    return np.asarray(pairs).reshape(-1, 2, 3).transpose(1, 0, 2)


def _rigid(x, y):
    a, b = x.mean(0), y.mean(0)
    u, _, vt = np.linalg.svd((x-a).T @ (y-b))
    r = vt.T @ np.diag([1., 1., np.linalg.det(vt.T @ u.T)]) @ u.T
    return make_transform(r, b-r@a)


def _errors(T, x, y):
    return np.linalg.norm(transform_points(T, x)-y, axis=1)


def _consensus(x, y):
    rng = np.random.default_rng(65)
    tri = rng.integers(len(x), size=(600, 3))
    a, b = x[tri], y[tri]
    ok = np.linalg.norm(np.cross(a[:,1]-a[:,0], a[:,2]-a[:,0]), axis=1) > .00005
    best, keep = 0., None
    for i in np.flatnonzero(ok):
        err = _errors(_rigid(a[i], b[i]), x, y)
        score = np.maximum(1-(err/.006)**2, 0).sum()
        if score > best:
            best, keep = score, err < .006
    for _ in range(4):
        if keep is None or keep.sum() < max(6, len(x)*.4):
            return None
        pts = x[keep]
        if np.linalg.svd(pts-pts.mean(0), compute_uv=False)[1] < .008:
            return None
        pose = _rigid(pts, y[keep])
        keep = _errors(pose, x, y) < .006
    return pose, keep


def _icp(initial, source, main, target, x, y):
    """Point-to-plane ICP with sparse 3-D anchors to prevent planar drift."""
    grid, valid = main[:2]
    valid = valid & ~target
    p = grid[2:-2:3, 2:-2:3]
    neighbours = np.stack([grid[2:-2:3, 4::3], grid[2:-2:3, :-4:3],
                           grid[4::3, 2:-2:3], grid[:-4:3, 2:-2:3]])
    n = np.cross(neighbours[0]-neighbours[1], neighbours[2]-neighbours[3])
    lengths = np.linalg.norm(n, axis=2)
    use = (valid[2:-2:3, 2:-2:3] & (lengths > 1e-8)
           & (np.linalg.norm(neighbours-p, axis=3).max(0) < .008))
    if use.sum() < 30 or len(source) < 30:
        return initial
    p, n = p[use], n[use]/lengths[use,None]
    tree = cKDTree(p)
    current = initial
    best_error = np.median(_errors(current, x, y))
    best = current
    for cutoff in (.008, .006, .004, .003):
        moved = transform_points(current, source)
        dist, idx = tree.query(moved, distance_upper_bound=cutoff)
        good = np.isfinite(dist)
        if good.sum() < 30:
            break
        q, j = moved[good], idx[good]
        center = q.mean(0)
        A = np.column_stack([np.cross(q-center, n[j]), n[j]])
        b = np.sum((p[j]-q)*n[j], axis=1)
        weights = np.minimum(1., .002/np.maximum(np.abs(b), 1e-9))
        anchor = transform_points(current, x)
        arms = np.cross((anchor-center)[:,None,:], np.eye(3))
        B = np.column_stack([arms.reshape(-1,3), np.tile(np.eye(3), (len(x),1))])
        scale = len(q)/len(x)*.15
        H = A.T @ (weights[:,None]*A) + scale*(B.T @ B)
        rhs = A.T @ (weights*b) + scale*(B.T @ (y-anchor).ravel())
        delta = np.linalg.lstsq(H, rhs, rcond=1e-8)[0]
        R = Rotation.from_rotvec(delta[:3]).as_matrix()
        current = make_transform(R, center+delta[3:]-R@center) @ current
        error = np.median(_errors(current, x, y))
        if error < best_error:
            best, best_error = current, error
    return best


def register(main_data, side_data, main_mask):
    """Inputs are (rgb, depth_m, intrinsics, raw_base_from_camera)."""
    main, side = _frame(*main_data), _frame(*side_data)
    target = np.asarray(main_mask, bool)
    raw = as_rigid(side_data[3])
    x, y = _matches(side, main, target)
    def unchanged(reason):
        return raw, dict(method='handeye', matches=len(x), reason=reason)
    result = _consensus(x, y) if len(x) >= 6 else None
    if result is None:
        return unchanged('背景对应点不足，沿用实测位姿')
    coarse, keep = result
    x, y = x[keep], y[keep]
    if len(x) < 6:
        return unchanged('可靠匹配不足，沿用实测位姿')
    source = side[0][::4,::4][side[1][::4,::4]]
    T = _icp(coarse, source, main, target, x, y)
    before = np.median(np.linalg.norm(x-y, axis=1))
    after = np.median(_errors(T, x, y))
    angle = np.rad2deg(Rotation.from_matrix(T[:3,:3]).magnitude())
    shift = np.linalg.norm((T @ raw)[:3,3]-raw[:3,3])
    if angle > 15 or shift > .08 or after > .005:
        return unchanged('拟合偏离实测位姿，未应用修正')
    if after >= before:
        return unchanged('原始对齐更好，未应用修正')
    return as_rigid(T @ raw), dict(method='SIFT+RANSAC' if T is coarse else 'SIFT+RANSAC+ICP',
        matches=len(keep), inliers=len(x), before_mm=round(float(before)*1000, 2),
        after_mm=round(float(after)*1000, 2), correction_deg=round(float(angle), 3),
        correction_mm=round(float(shift)*1000, 2))
