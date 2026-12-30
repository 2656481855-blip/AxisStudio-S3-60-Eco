"""Transport adaptation: retain MoveIt Hermite geometry, uniformly retime it.

No grasp filtering or IK is performed here. The SpeedJog transport accepts at
most 4097 nodes / 85 seconds; the unified speed factor is capped at 400% (40 deg/s
at base 10 deg/s). Final nodes are checked by MoveIt.
"""
import math

BASE_SPEED = math.radians(10.)
MAX_SPEED = math.radians(40.)
MAX_ACCEL = .40
MAX_INTERVAL_US = 50000


def speed_factor(value=1.):
    if type(value) not in (int, float) or not math.isfinite(value) or not .1 <= value <= 4.:
        raise ValueError('统一速度倍率必须在 10% 至 400% 之间')
    return float(value)


def scale_nodes(nodes, factor=1.):
    """Uniform time scaling only: retain the planned Hermite path."""
    factor = speed_factor(factor)
    if factor == 1.:
        return nodes
    scaled = [dict(n, t_us=math.ceil(n['t_us']/factor), v=[v*factor for v in n['v']]) for n in nodes]
    _capacity(scaled)
    scaled = _split_long_intervals(scaled)
    return _fit_integer_limits(scaled, BASE_SPEED*factor)


def _vector(value):
    if not isinstance(value, list) or len(value) != 6 or any(
            type(x) not in (int, float) or not math.isfinite(x) for x in value):
        raise ValueError('MoveIt 返回了无效关节轨迹')
    return value


def _curve(a, b, h):
    return [(2*(x-y)+h*(u+v), 3*(y-x)-h*(2*u+v), h*u, x)
            for x,y,u,v in zip(a['q'], b['q'], a['vel'], b['vel'])]


VIEW_JOINT_LIMIT = math.pi / 2


class ViewJointLimit(ValueError):
    """Only automatic camera transfers use this encoder travel limit."""


def check_view_motion(start, main, *, goal=None, nodes=None):
    """Bound every axis about both measured references, without angle wrapping."""
    start, main = _vector(start), _vector(main)

    def check(j, value):
        for ref, name in ((start, '本次换位起点'), (main, '主拍照位')):
            delta = value - ref[j]
            if abs(delta) > VIEW_JOINT_LIMIT + 1e-12:
                raise ViewJointLimit(
                    f'自动补拍 J{j+1} 相对{name}转角 {math.degrees(delta):+.4f}°，超出 ±90°')

    for j, value in enumerate(start):
        check(j, value)
    if goal is not None:
        for j, value in enumerate(_vector(goal)):
            check(j, value)
    if nodes is None:
        return
    if len(nodes) < 2:
        raise ValueError('自动补拍轨迹不完整')
    previous = None
    for node in nodes:
        current = dict(q=_vector(node['q']), vel=_vector(node['v']))
        for j, value in enumerate(current['q']):
            check(j, value)
        if previous is not None:
            h = (node['t_us'] - previous_time) / 1e6
            if not math.isfinite(h) or h <= 0:
                raise ValueError('自动补拍轨迹时间无效')
            # The controller interpolates cubic Hermite segments. Test every
            # interior extremum, including peaks between two in-range nodes.
            for j, (a, b, c, d) in enumerate(_curve(previous, current, h)):
                disc = b*b - 3*a*c
                if disc <= 0:
                    continue
                t = -b - math.copysign(math.sqrt(disc), b)
                roots = (c/t, t/(3*a)) if a else (c/t,)
                for u in roots:
                    if 0 < u < 1:
                        check(j, ((a*u+b)*u+c)*u+d)
        previous, previous_time = current, node['t_us']


def _peak_speed(curve, h):
    peak=0.
    for a,b,c,_ in curve:
        tests=[0.,1.]
        if abs(a)>1e-18:
            u=-b/(3*a)
            if 0<u<1:tests.append(u)
        peak=max(peak,*(abs((3*a*u*u+2*b*u+c)/h) for u in tests))
    return peak


def _limits(nodes):
    """Evaluate the transmitted integer-time Hermite curves, as native does."""
    speed = acceleration = 0.
    for first, last in zip(nodes, nodes[1:]):
        h = (last['t_us']-first['t_us'])/1e6
        if h <= 0:
            raise ValueError('发送轨迹时间必须严格递增')
        curve = _curve(dict(q=first['q'], vel=first['v']),
                       dict(q=last['q'], vel=last['v']), h)
        speed = max(speed, _peak_speed(curve, h))
        acceleration = max(acceleration, *(max(abs(2*b), abs(6*a+2*b))/(h*h)
                                            for a,b,_,_ in curve))
    return speed, acceleration


def _capacity(nodes):
    if not nodes or len(nodes)>4097 or nodes[-1]['t_us']>85000000:
        raise ValueError('该轨迹超过现有控制器单次容量，需拆分执行阶段')


def _split_long_intervals(nodes):
    """Subdivision retains the same cubic and every existing q node."""
    result = [nodes[0]]
    for first, last in zip(nodes, nodes[1:]):
        duration = last['t_us']-first['t_us']
        count = math.ceil(duration/MAX_INTERVAL_US)
        if count > 1:
            h = duration/1e6
            curve = _curve(dict(q=first['q'], vel=first['v']),
                           dict(q=last['q'], vel=last['v']), h)
            for j in range(1, count):
                offset = round(duration*j/count)
                u = offset/duration
                result.append(dict(t_us=first['t_us']+offset,
                    q=[((a*u+b)*u+c)*u+d for a,b,c,d in curve],
                    v=[(3*a*u*u+2*b*u+c)/h for a,b,c,_ in curve], block=last['block']))
        result.append(last)
    return result


def _fit_integer_limits(nodes, limit=MAX_SPEED):
    # Integer rounding changes adjacent interval lengths independently. Check
    # the actual resulting cubics, rather than trusting the float-time scale.
    original = nodes
    scale = 1.
    for _ in range(8):
        _capacity(nodes)
        speed, acceleration = _limits(nodes)
        if speed <= limit and acceleration <= MAX_ACCEL:
            return nodes
        scale *= max(1., speed/limit, math.sqrt(acceleration/MAX_ACCEL))*(1.+1e-6)
        nodes = [dict(node, t_us=math.ceil(node['t_us']*scale),
                      v=[v/scale for v in node['v']]) for node in original]
        nodes = _split_long_intervals(nodes)
    raise ValueError('整数计时后的轨迹未满足控制器速度或加速度限制')


def convert_segments(segments):
    curves=[]
    maximum=0.
    acceleration=0.
    previous=None
    for block,segment in enumerate(segments):
        points=segment.get('raw_points') or segment.get('points')
        if not isinstance(points,list) or len(points)<2:
            raise ValueError('MoveIt 没有返回完整的已计时轨迹')
        for point in points:
            _vector(point.get('q')); _vector(point.get('vel'))
            t=point.get('time_ms')
            if type(t) not in (int,float) or not math.isfinite(t):
                raise ValueError('MoveIt 轨迹时间无效')
        # Each separately executed stage begins/ends at rest. MoveIt may return
        # small nonzero boundary velocities; replace them before constructing
        # the curves, then let the caller validate the final geometry in MoveIt.
        points = [dict(p, q=list(p['q']), vel=list(p['vel'])) for p in points]
        points[0]['vel'] = [0.]*6
        points[-1]['vel'] = [0.]*6
        if previous is not None and max(abs(a-b) for a,b in zip(previous,points[0]['q']))>1e-6:
            raise ValueError('MoveIt 两阶段轨迹不连续')
        previous=points[-1]['q']
        for first,last in zip(points,points[1:]):
            h=(last['time_ms']-first['time_ms'])/1000.
            if h<=0:raise ValueError('MoveIt 未完成轨迹时间参数化')
            curve=_curve(first,last,h)
            maximum=max(maximum,_peak_speed(curve,h))
            acceleration=max(acceleration,*(max(abs(2*b),abs(6*a+2*b))/(h*h) for a,b,_,_ in curve))
            curves.append((block,h,curve,last['q'],last['vel']))
    # .40 rad/s² matches the doubled servo acceleration contract (AxisJog/jog.hpp).
    scale=max(1.,maximum/BASE_SPEED,math.sqrt(acceleration/MAX_ACCEL))*(1.+1e-8)
    nodes=[]
    now=0
    for block,h,curve,end_q,end_v in curves:
        duration=max(1,math.ceil(h*scale*1e6))
        # Reserve headroom for the final integer-time correction.
        count=max(1,math.ceil(duration/40000))
        for j in range(0 if not nodes else 1,count+1):
            offset=round(duration*j/count)
            u=offset/duration
            q=[((a*u+b)*u+c)*u+d for a,b,c,d in curve]
            v=[(3*a*u*u+2*b*u+c)/(duration/1e6) for a,b,c,d in curve]
            if j == count:
                q=list(end_q)
                v=[value*h/(duration/1e6) for value in end_v]
            nodes.append(dict(t_us=now+offset,q=q,v=v,block=block))
        now+=duration
    _capacity(nodes)
    nodes[0]['v']=[0.]*6
    nodes[-1]['v']=[0.]*6
    return _fit_integer_limits(nodes, BASE_SPEED)
