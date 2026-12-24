"""Shared between the local relay and the isolated MoveIt planner. Base frame."""
import math


def orientations(raw):
    """Original TCP first, then radial approaches retaining the projected jaw heading."""
    original = [list(row[:3]) for row in raw[:3]]
    yield math.degrees(math.acos(max(-1., min(1., -raw[2][2])))), original
    x, y = raw[0][3], raw[1][3]
    radius = math.hypot(x, y)
    rx, ry = (x/radius, y/radius) if radius > 1e-6 else (0., 1.)
    hx, hy = raw[0][1], raw[1][1]
    for tilt in (0, 15, 25, 35, 45, 55):
        a = math.radians(tilt)
        z = [rx*math.sin(a), ry*math.sin(a), -math.cos(a)]
        dot = hx*z[0]+hy*z[1]
        jaw = [hx-dot*z[0], hy-dot*z[1], -dot*z[2]]
        length = math.hypot(*jaw)
        if length < 1e-8:
            continue
        jaw = [v/length for v in jaw]
        lateral = [jaw[1]*z[2]-jaw[2]*z[1], jaw[2]*z[0]-jaw[0]*z[2], jaw[0]*z[1]-jaw[1]*z[0]]
        rotation = [list(row) for row in zip(lateral, jaw, z)]
        if not matches(original, rotation):
            yield tilt, rotation


def matches(actual, rotation, flip=0):
    return all(abs(actual[i][j]-rotation[i][j]*(-1 if flip and j<2 else 1)) <= 1e-6
               for i in range(3) for j in range(3))


def verify_pose(raw, actual, flip):
    if not actual or flip not in (0, 180) or not any(
            matches(actual, rotation, flip) for _, rotation in orientations(raw)):
        raise ValueError('规划姿态与所选抓姿的搜索结果不符')
    delta = [actual[i][3]-raw[i][3] for i in range(3)]
    if not all(math.isfinite(d) for d in delta) or any(
            abs(sum(delta[i]*actual[i][j] for i in range(3))) > 1e-6 for j in (0, 1)):
        raise ValueError('深度调整偏离了最终夹爪 Z 轴，请重新规划')
