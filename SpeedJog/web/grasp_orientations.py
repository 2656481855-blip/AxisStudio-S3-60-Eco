"""Shared between the local relay and the isolated MoveIt planner. Base frame."""
import math


def orientations(raw, *, vertical=False, center=None):
    """Original TCP first, then radial approaches retaining the projected jaw heading."""
    original = [list(row[:3]) for row in raw[:3]]
    if vertical:
        # Keep the jaw heading in base XY. If the jaw is vertical, use
        # the orthogonal tool X direction to resolve the heading instead.
        hx, hy = raw[0][1], raw[1][1]
        if math.hypot(hx, hy) < 1e-8:
            hx, hy = raw[1][0], -raw[0][0]
        length = math.hypot(hx, hy)
        if length < 1e-8:
            raise ValueError('无法确定竖直抓取的夹爪朝向')
        hx, hy = hx/length, hy/length
        yield 0, [[-hy, hx, 0.], [hx, hy, 0.], [0., 0., -1.]]
        return
    yield math.degrees(math.acos(max(-1., min(1., -raw[2][2])))), original
    x, y = (raw[0][3], raw[1][3]) if center is None else center[:2]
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


def verify_pose(raw, actual, flip, *, vertical=False, center=None):
    if not actual or flip not in (0, 180) or not any(
            matches(actual, rotation, flip) for _, rotation in orientations(raw, vertical=vertical, center=center)):
        raise ValueError('规划姿态与所选抓姿的搜索结果不符')
    delta = [actual[i][3]-(raw[i][3] if center is None else center[i]) for i in range(3)]
    # Check the distance to the approach line directly. Network predictions
    # can have slightly non-orthogonal lateral axes after inference.
    axis = [actual[i][2] for i in range(3)]
    length = math.hypot(*axis)
    cross = [delta[i]*axis[j]-delta[j]*axis[i] for i,j in ((1,2),(2,0),(0,1))]
    if (not all(map(math.isfinite, delta+axis)) or length < 1e-8 or
            math.hypot(*cross) > 1e-6*length):
        raise ValueError('深度调整偏离了最终夹爪 Z 轴，请重新规划')
