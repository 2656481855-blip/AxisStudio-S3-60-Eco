"""A single reviewed MoveJ target, bound to one live hold and owner session."""
from dataclasses import dataclass
import math
import re
import secrets
import time
from presses import COMMAND


POINT_TYPE = 0x4a470102
LIMITS = (2000., 2000., 2000., 2000., 2000., 2000.)  # wire int32-microrad headroom, not an angle stop
PLAN_LIFETIME = 30.
START_TOLERANCE = .0001


def _joints(q):
    # Keep only the wire/int32 representability guard, not a joint angle stop.
    if (type(q) is not list or len(q) != 6 or
            any(type(x) not in (int, float) or not abs(x) < limit-.003
                for x, limit in zip(q, LIMITS))):
        raise ValueError('请提供有效的六轴关节角，目标超出可表示范围')
    return tuple(q)


def _distance(a, b):
    return max(abs(x-y) for x, y in zip(a, b))


@dataclass(frozen=True)
class _Plan:
    key: str
    generation: str
    token: int
    start: tuple
    goal: tuple  # exact wire values in microradians
    speed: int
    expires: float


class PointMoveMixin:
    _pending_point = None
    _validating_point = None
    _held_point = None

    def _point_feedback(self, generation):
        d = self.latest
        if (self.generation != generation or self.phase != 'connected' or
                self.proc is None or self.proc.poll() is not None or not d or
                not 0 <= time.monotonic()-self.received < .080):
            raise ValueError('尚未收到本次连接的新鲜实测反馈，请稍候重新操作')
        if d.get('point_move') is not True:
            raise ValueError('当前工控机版本未提供按住移至点位功能')
        if self.reset_pending or self.gripper_pending or d['token'] != self.token:
            raise ValueError('控制器忙，请等待当前操作结束')
        return d

    def _point_idle(self, generation):
        d = self._point_feedback(generation)
        if self.owner is not None or d['state'] != 1 or d['stationary'] is not True:
            raise ValueError('请先松开按键并等待机械臂停稳')
        return _joints(d['q'])

    def plan_point(self, obj):
        if (set(obj) != {'generation', 'target', 'speed'} or
                type(obj['speed']) is not int or not 1 <= obj['speed'] <= 40):
            raise ValueError('请指定目标和 1–40°/s 的关节速度')
        goal = tuple(round(x*1_000_000) for x in _joints(obj['target']))
        target = list(_joints([x/1_000_000 for x in goal]))
        speed = obj['speed']
        generation = obj['generation']
        with self.lock:
            if self._validating_point is not None:
                raise ValueError('已有规划或上传进行中，请稍候')
            start = self._point_idle(generation)
            token = self.token
            self._pending_point = None
            self._pending_program = None
            self._validating_point = attempt = object()
        try:
            distance = _distance(start, target)
            if distance <= START_TOLERANCE:
                raise ValueError('目标与当前实测位置重合')
            peak = min(math.radians(speed), math.sqrt(distance*.40))
            duration = distance/peak + peak/.40
            if duration > 85.:
                raise ValueError('预计行程超过单次按住时限，请拆分点位')
            # Planning may take several cycles. Never block feedback or a release.
            if self.validate_segment(list(start), target.copy()) is False:
                raise ValueError('路径未通过模型检查')
            with self.lock:
                actual = self._point_idle(generation)
                if (self._validating_point is not attempt or self.token != token or
                        _distance(start, actual) > START_TOLERANCE):
                    raise ValueError('规划期间起点或操作已改变，请重新规划')
                key = secrets.token_hex(16)
                self._pending_point = _Plan(key, generation, token, start, goal, speed,
                                            time.monotonic()+PLAN_LIFETIME)
                return dict(ok=True, plan=key, start=list(start), target=target, speed=speed,
                            duration=duration, expires_ms=int(PLAN_LIFETIME*1000))
        finally:
            with self.lock:
                if self._validating_point is attempt:
                    self._validating_point = None

    def apply_point(self, obj):
        if (set(obj) != {'op', 'generation', 'id', 'seq', 't', 'plan'} or
                obj['op'] not in ('start', 'keep') or
                any(type(obj[k]) is not str or not re.fullmatch('[0-9a-f]{32}', obj[k])
                    for k in ('id', 'plan')) or
                any(type(obj[k]) is not int or not 0 < obj[k] < 2**53 for k in ('seq', 't'))):
            raise ValueError('点位按住指令格式错误')
        user, stamp, seq = obj['id'], obj['t'], obj['seq']
        with self.lock:
            d = self._point_feedback(obj['generation'])
            now = time.monotonic()
            if self.expired.get(user, 0) > now or not 0 <= d['t']-stamp < 90000:
                raise ValueError('按住指令已过期')
            if obj['op'] == 'start':
                plan = self._pending_point
                if (not plan or plan.key != obj['plan'] or plan.generation != self.generation or
                        plan.token != self.token or seq != 1 or now >= plan.expires or self._validating_point is not None):
                    raise ValueError('规划已失效，请重新规划')
                self._pending_point = None
                actual = self._point_idle(obj['generation'])
                if _distance(plan.start, actual) > START_TOLERANCE:
                    raise ValueError('实测起点已改变，请重新规划')
                self._held_point = plan
                self.owner, self.direction = user, ('point', plan.key)
                self.token += 1
            else:
                plan = self._held_point
                if (not plan or self.owner != user or self.direction != ('point', plan.key) or
                        plan.generation != self.generation or plan.key != obj['plan'] or
                        self.token != plan.token+1 or d['state'] != 2 or
                        seq != self.sequence+1 or stamp <= self.stamp):
                    raise ValueError('按住已结束或指令顺序发生变化')
            self.stamp, self.sequence = stamp, seq
            packet = COMMAND.pack(60, POINT_TYPE, 2, plan.speed, self.token, seq, stamp, *plan.goal)
            try:
                if self.proc.stdin.write(packet) != len(packet):
                    raise OSError('incomplete point command')
                self.proc.stdin.flush()
            except OSError as error:
                self.disconnect('点位连接中断，已停止续发，请检查现场状态。', error=True)
                raise ValueError(self.message) from error
            return dict(ok=True, token=self.token)
