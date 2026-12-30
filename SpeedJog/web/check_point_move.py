"""Offline point planner, single-owner hold and binary protocol tests."""
from dataclasses import replace
from io import BytesIO
import json
import math
import time
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import ipc_link as ipc
from relay import Session


class PointMoveTest(unittest.TestCase):
    def setUp(self):
        self.wire = BytesIO()
        self.s = s = Session()
        s.phase = 'connected'
        s.proc = SimpleNamespace(stdin=self.wire, poll=lambda: None)
        s.validate_segment = Mock(return_value=None)
        s.latest = dict(q=[0.]*6, state=1, stationary=True, token=0, t=100000, point_move=True)
        s.received = time.monotonic()
        self.req = dict(generation=s.generation, target=[.1000004, -.05, 0, .01, 0, .2], speed=10)
        self.stop = dict(generation=s.generation, id='a'*32, op='stop')

    def start(self, plan):
        return dict(self.stop, op='start', plan=plan['plan'], seq=1, t=100000)

    def test_fixed_target_and_release(self):
        s = self.s
        plan = s.plan_point(self.req)
        target = [.1, -.05, 0, .01, 0, .2]
        s.validate_segment.assert_called_once_with([0.]*6, target)
        self.assertEqual(plan['target'], target)
        self.assertAlmostEqual(plan['duration'], .2/math.radians(10)+math.radians(10)/.4)
        self.assertEqual(plan['expires_ms'], 30000)
        self.req['target'][0] = plan['target'][0] = .35
        start = self.start(plan)
        self.assertEqual(self.wire.getvalue(), b'')
        self.assertEqual(s.apply_point(start), dict(ok=True, token=1))
        s.latest.update(token=1, state=2, stationary=False, t=110000)
        keep = dict(start, op='keep', seq=2, t=110000)
        for bad in (start, dict(keep, id='b'*32), dict(keep, plan='0'*32), dict(keep, seq=3),
                    dict(keep, t=100000), dict(keep, speed=1), dict(keep, target=target)):
            self.assertRaises(ValueError, s.apply_point, bad)
        jog = dict(self.stop, op='keep', seq=2, t=110000, frame=0, axis=0, sign=1, speed=1)
        self.assertRaises(ValueError, s.apply, jog)
        s.apply_point(keep)
        self.assertRaises(ValueError, s.apply_point, keep)
        s.latest.update(state=4, t=120000)
        self.assertRaises(ValueError, s.apply_point, dict(keep, seq=3, t=120000))
        s.apply(self.stop)
        self.assertIsNone(s.owner)
        s.latest.update(state=1, stationary=True)
        self.assertRaises(ValueError, s.apply_point, dict(start, id='b'*32))
        frames = list(ipc.CMD.iter_unpack(self.wire.getvalue()))
        self.assertEqual(len(frames), 3)
        for i, stamp in enumerate((100000, 110000)):
            self.assertEqual(frames[i], (60, ipc.POINT_MAGIC, 2, 10, 1, i+1, stamp,
                                         100000, -50000, 0, 10000, 0, 200000))
        self.assertEqual(frames[2], (60, ipc.MAGIC, 2, 0, 1, 2, 0, 3, 0, 0, 0, 1, 0))

    def test_no_joint_angle_stop_and_speed_allow_multiturn_and_40(self):
        goal = [9.0, -9.0, 20.0, -20.0, 3.0, -3.0]
        plan = self.s.plan_point(dict(self.req, target=goal, speed=40))
        self.assertEqual(plan['speed'], 40)
        self.assertEqual(plan['target'], goal)
        self.assertGreater(plan['duration'], 0)

    def test_invalid_plans(self):
        for changes in (dict(speed=True), dict(speed=0), dict(speed=41), dict(speed=2.5),
                        dict(generation='old'), dict(target=[0]*6), dict(target=[1]*5),
                        dict(target=[True]*6), dict(target=[math.nan]*6),
                        dict(target=[2000., 0, 0, 0, 0, 0]), dict(target=[2000.]*6),
                        dict(target=[1.5]*6, speed=1)):
            self.assertRaises(ValueError, self.s.plan_point, dict(self.req, **changes))
        self.s.validate_segment.assert_not_called()
        self.assertEqual(self.wire.getvalue(), b'')

    def test_start_requires_live_idle_session(self):
        s = self.s
        start = self.start(s.plan_point(self.req))
        for change in (dict(state=5), dict(state=2), dict(stationary=False),
                       dict(token=1), dict(point_move=False)):
            with patch.dict(s.latest, change):
                self.assertRaises(ValueError, s.plan_point, self.req)
                self.assertRaises(ValueError, s.apply_point, start)
            start = self.start(s.plan_point(self.req))
        for attr, value in [('owner', 'b'*32), ('generation', 'old'), ('proc', None),
                            ('received', 0.), ('reset_pending', True), ('gripper_pending', True)]:
            with patch.object(s, attr, value):
                self.assertRaises(ValueError, s.plan_point, self.req)
                self.assertRaises(ValueError, s.apply_point, start)
            start = self.start(s.plan_point(self.req))
        s.latest['q'][0] = .001
        self.assertRaises(ValueError, s.apply_point, start)
        self.assertEqual(self.wire.getvalue(), b'')

    def test_races_and_expiration(self):
        s = self.s
        s.validate_segment.return_value = False
        self.assertRaises(ValueError, s.plan_point, self.req)
        s.validate_segment.side_effect = lambda *_: s.latest.update(q=[.01]*6)
        self.assertRaises(ValueError, s.plan_point, self.req)
        def refuse_nested(*_):
            attempt = s._validating_point
            with self.assertRaisesRegex(ValueError, '已有规划或上传进行中'):
                s.plan_point(self.req)
            self.assertIs(s._validating_point, attempt)
            return True
        s.validate_segment.side_effect = refuse_nested
        newest = s.plan_point(self.req)
        self.assertEqual(s._pending_point.key, newest['plan'])
        self.assertIsNone(s._validating_point)
        s.validate_segment = Mock(return_value=None)
        s._pending_point = replace(s._pending_point, expires=0.)
        self.assertRaises(ValueError, s.apply_point, self.start(newest))
        start = self.start(s.plan_point(self.req))
        self.assertRaises(ValueError, s.apply_point, dict(start, t=10000))
        s.apply(self.stop)
        self.assertRaises(ValueError, s.apply_point, start)
        start = dict(start, id='c'*32)
        s.apply(dict(self.stop, op='start', seq=1, t=100000, frame=1, axis=0, sign=-1,
                     speed=1, id='d'*32))
        s.latest.update(token=1, state=2, stationary=False, t=110000)
        self.assertRaises(ValueError, s.apply_point, dict(start, op='keep', seq=2, t=110000))
        s.apply(dict(self.stop, id='d'*32))
        s.latest.update(state=1, stationary=True)
        self.assertRaises(ValueError, s.apply_point, start)
        self.assertEqual(len(self.wire.getvalue()), 128)


def replay(*events, capable=True):
    """Each event is one fake stdout sample or one stdin packet. No sockets."""
    sent, lines = [], []
    queue = list(events)
    sock = SimpleNamespace(setblocking=lambda _: None, recv=lambda _: queue.pop(0),
                           send=lambda b: sent.append(bytes(b)) or len(b))
    def ready(*_):
        return ([sock if len(queue[0]) == ipc.SAMPLE.size else 0] if queue else [], [], [])
    fake_os = SimpleNamespace(set_blocking=lambda *_: None, read=lambda *_: queue.pop(0),
                              write=lambda _, b: lines.append(json.loads(b)) or len(b))
    with patch.object(ipc, 'select', SimpleNamespace(select=ready)), patch.object(ipc, 'os', fake_os):
        ipc.relay(sock, point_move=capable)
    return sent, lines


class LinkTest(unittest.TestCase):
    def test_capability(self):
        snapshot = dict(pid=23, fresh=True, point_move=True)
        with patch.object(ipc, 'read_observation', return_value=snapshot):
            self.assertTrue(ipc.point_capable(23))
            self.assertFalse(ipc.point_capable(24))
            snapshot['fresh'] = False
            self.assertFalse(ipc.point_capable(23))
            snapshot.pop('point_move')
            snapshot['fresh'] = True
            self.assertFalse(ipc.point_capable(23))

    def test_packet_gating_and_late_renewal(self):
        idle = ipc.SAMPLE.pack(100, 0, 1, 0, 1, 1, *[0.]*9)
        moving = ipc.SAMPLE.pack(120, 1, 2, 0, 0, 1, *[0.]*9)
        start = ipc.CMD.pack(60, ipc.POINT_MAGIC, 2, 4, 1, 1, 100, 123, 0, 0, 0, 0, 0)
        keep = ipc.CMD.pack(60, ipc.POINT_MAGIC, 2, 4, 1, 2, 120, 123, 0, 0, 0, 0, 0)
        stop = ipc.CMD.pack(60, ipc.MAGIC, 2, 0, 1, 2, 0, 3, 0, 0, 0, 1, 0)
        legacy, lines = replay(idle, start, capable=False)
        self.assertEqual(legacy, [])
        self.assertNotIn('point_move', lines[0])
        self.assertEqual(replay(moving, start)[0], [])
        self.assertEqual(replay(idle, start, moving, keep)[0], [start, keep])
        for state in (4, 1):
            arrival = ipc.SAMPLE.pack(140, 1, state, 1, 1, 1, *[0.]*9)
            sent, lines = replay(idle, start, moving, arrival, keep, stop)
            self.assertTrue(lines[0]['point_move'])
            self.assertEqual(sent, [start, stop])


if __name__ == '__main__':
    unittest.main()
