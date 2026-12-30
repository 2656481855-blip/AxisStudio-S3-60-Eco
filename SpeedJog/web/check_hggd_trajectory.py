import copy
import json
import math
from pathlib import Path
import unittest
from hggd_trajectory import ViewJointLimit, check_view_motion, convert_segments


class ViewTravelTests(unittest.TestCase):
    def test_signed_relative_limit_on_all_axes_without_wrapping(self):
        origin=[math.radians(-170),0.,0.,0.,math.radians(-210),0.]
        for j in range(6):
            for sign in (-1,1):
                q=origin.copy()
                q[j]+=sign*math.pi/2
                check_view_motion(origin,origin,goal=q)
                for extra in (1e-6, 2*math.pi):
                    bad=q.copy()
                    bad[j]+=sign*extra
                    with self.assertRaisesRegex(ViewJointLimit,f'J{j+1} '):
                        check_view_motion(origin,origin,goal=bad)

    def test_cross_side_and_accumulated_travel(self):
        main=[0.]*6
        start=[math.radians(60)]*6
        with self.assertRaisesRegex(ViewJointLimit,'本次换位起点'):
            check_view_motion(start,main,goal=[math.radians(-60)]*6)
        with self.assertRaisesRegex(ViewJointLimit,'主拍照位'):
            check_view_motion(start,main,goal=[math.radians(100)]*6)

    def test_between_node_extrema(self):
        # Both knots and the 10 ms sample grid are inside the limit.
        for sign in (1,-1):
            for ratio in (1., .5):
                nodes=[dict(q=[sign*(math.pi/2-1e-6)]*6,v=[sign*v]*6,t_us=t)
                       for t,v in [(0,.001),(10000,-.001*ratio)]]
                with self.assertRaises(ViewJointLimit):
                    check_view_motion([0.]*6,[0.]*6,nodes=nodes)
                for n in nodes:
                    n['q']=[sign*(math.pi/2-3e-6)]*6
                check_view_motion([0.]*6,[0.]*6,nodes=nodes)


class TrajectoryTests(unittest.TestCase):
    def assert_native_contract(self, nodes):
        self.assertLessEqual(len(nodes),4097)
        self.assertEqual(nodes[0]['t_us'],0)
        self.assertLessEqual(nodes[-1]['t_us'],85000000)
        self.assertEqual(nodes[0]['v'],[0.]*6)
        self.assertEqual(nodes[-1]['v'],[0.]*6)
        peak_speed=peak_accel=0.
        # Independent transcription of AxisJog/program.cpp's cubic checks.
        for first,last in zip(nodes,nodes[1:]):
            interval=last['t_us']-first['t_us']
            self.assertTrue(0<interval<=50000)
            h=interval*1e-6
            for x,y,v,w in zip(first['q'],last['q'],first['v'],last['v']):
                b=h*v;c=3*(y-x)-h*(2*v+w);d=2*(x-y)+h*(v+w)
                peak_speed=max(peak_speed,abs(v),abs(w))
                if abs(d)>1e-18:
                    u=-c/(3*d)
                    if 0<u<1:peak_speed=max(peak_speed,abs((b+u*(2*c+3*u*d))/h))
                peak_accel=max(peak_accel,abs(2*c)/(h*h),abs(2*c+6*d)/(h*h))
        self.assertLessEqual(peak_speed,math.radians(10)+1e-10)
        self.assertLessEqual(peak_accel,.40+1e-10)
        return peak_speed,peak_accel

    def test_time_scaling_preserves_curve_and_enforces_transport_speed(self):
        raw=[dict(time_ms=0,q=[0.]*6,vel=[0.]*6),dict(time_ms=500,q=[.5]*6,vel=[0.]*6)]
        nodes=convert_segments([dict(raw_points=raw)])
        for node in nodes:
            u=node['t_us']/nodes[-1]['t_us']
            self.assertAlmostEqual(node['q'][0],.5*(3*u*u-2*u*u*u),places=12)
            self.assertLessEqual(max(map(abs,node['v'])),math.radians(10)+1e-8)
        self.assertEqual(nodes[0]['t_us'],0)
        self.assertEqual(nodes[-1]['q'],[.5]*6)
        self.assertTrue(all(0<b['t_us']-a['t_us']<=50000 for a,b in zip(nodes,nodes[1:])))
        self.assert_native_contract(nodes)

    def test_integer_rounding_does_not_exceed_native_acceleration(self):
        # The previous converter yielded .20000256541949 rad/s², rejected by
        # native even though the source float-time curve had been scaled.
        raw=[dict(time_ms=t,q=[q]*6,vel=[v]*6) for t,q,v in (
            (0.,0.,0.),
            (774.3852600713938,.11076719771708372,.23801541401655626),
            (1336.7953386850381,.12087585798139298,0.))]
        nodes=convert_segments([dict(raw_points=raw)])
        self.assert_native_contract(nodes)
        for point in raw:self.assertIn(point['q'],[node['q'] for node in nodes])

    def test_stage_boundary_velocities_become_zero_without_mutating_source(self):
        segments=[dict(raw_points=[dict(time_ms=t,q=[q]*6,vel=[v]*6)
            for t,q,v in ((0,a,.0001),(1000,b,-1e-17))])
            for a,b in ((0.,.03),(.03,.06))]
        original=copy.deepcopy(segments)
        nodes=convert_segments(segments)
        self.assertEqual(segments,original)
        middle=next(node for node in nodes if node['q']==[.03]*6)
        self.assertEqual(middle['v'],[0.]*6)
        self.assert_native_contract(nodes)

    def test_frozen_four_stage_moveit_result(self):
        path=Path(__file__).resolve().parents[1]/'tests/trajectory_fixture.json'
        if not path.is_file():self.skipTest('Frozen MoveIt fixture not available')
        fixture=json.loads(path.read_text(encoding='utf-8-sig'))
        cycle=next(r['result'] for r in fixture['responses'] if r['id']=='frozen-plan')
        self.assertTrue(cycle['ok'])
        self.assertEqual(len(cycle['segments']),4)
        for phases in (cycle['segments'][:2],cycle['segments'][2:]):
            nodes=convert_segments(phases)
            self.assert_native_contract(nodes)
            self.assertEqual(nodes[0]['q'],phases[0]['raw_points'][0]['q'])
            self.assertEqual(nodes[-1]['q'],phases[-1]['raw_points'][-1]['q'])

    def test_unparameterized_path_is_not_invented(self):
        with self.assertRaisesRegex(ValueError,'时间参数化'):
            convert_segments([dict(raw_points=[dict(time_ms=0,q=[0.]*6,vel=[0.]*6),dict(time_ms=0,q=[.1]*6,vel=[0.]*6)])])

    def test_disconnected_segments_are_rejected(self):
        def segment(a,b):return dict(raw_points=[dict(time_ms=0,q=[a]*6,vel=[0.]*6),dict(time_ms=1000,q=[b]*6,vel=[0.]*6)])
        with self.assertRaisesRegex(ValueError,'不连续'):convert_segments([segment(0,.1),segment(.2,.3)])


if __name__=='__main__':unittest.main()
