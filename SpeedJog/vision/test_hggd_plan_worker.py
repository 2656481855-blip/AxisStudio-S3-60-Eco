"""Offline strategy/trajectory regressions. Never initializes ROS or hardware."""
import ast
import copy
import math
from pathlib import Path
import types
import unittest
from unittest.mock import patch

import numpy as np

import hggd_plan_worker as worker


CONFIG = dict(home_pose_001=dict(joints_rad=[0.]*6),
              calibration=dict(tcp_link6_to_link_e={}),
              safety=dict(max_j6_delta_deg=120., planning_group="manipulator", velocity_scaling=.1,
                          acceleration_scaling=.1),
              frames=dict(base_frame="base_link"),
              table_and_workspace=dict(safe_grasp_z_min_m=-.033))


class Core:
    class RobotModel:
        def fk(self, q, *_):
            t = np.eye(4)
            t[2, 3] = .2
            return t

    @staticmethod
    def calibration_transforms(config):
        return np.eye(4), np.eye(4)

    @staticmethod
    def make_transform(rotation, position):
        t = np.eye(4)
        t[:3, :3], t[:3, 3] = rotation, position
        return t

    @staticmethod
    def pose_dict_from_matrix(t):
        return dict(matrix=np.asarray(t).tolist(), xyz_m=t[:3, 3].tolist(),
                    xyz_mm=(t[:3, 3]*1000).tolist(), quat_xyzw=[0., 0., 0., 1.])

    @staticmethod
    def load_simple_yaml(path):
        return copy.deepcopy(CONFIG)


def candidate(x=.1):
    t = np.diag([-1., 1., -1., 1.])
    t[:3, 3] = [x, .4, .1]
    grasp = Core.pose_dict_from_matrix(t)
    t[2, 3] += .1
    return dict(id="g1", score=.8, width_m=.04, tcp_grasp=grasp,
                tcp_pregrasp=Core.pose_dict_from_matrix(t))


def points(start, end, count=11):
    return [dict(q=(np.array(start)+(np.array(end)-start)*i/(count-1)).tolist(),
                 vel=[0.]*6, acc=[0.]*6, time_ms=float(i*100)) for i in range(count)]


class Backend:
    def __init__(self, config=None):
        self.calls, self.ik_poses = [], []
        self.fraction = 1.
        self.solve = lambda seed, pose: (np.asarray(seed)+.01).tolist()
        self.valid = lambda q: True

    def prepare_scene(self, *_):
        self.calls.append("scene")

    def solve_ik(self, seed, pose):
        self.calls.append("ik")
        self.ik_poses.append(copy.deepcopy(pose))
        return self.solve(seed, pose)

    def plan_joint(self, stage, start, end):
        self.calls.append(stage)
        path = points(start, end)
        return dict(stage=stage, ok=True, raw_points=path, raw_waypoints=len(path), end_q=end)

    def plan_cartesian(self, stage, start, _goal):
        self.calls.append(stage)
        path = points(start, (np.asarray(start)+.01).tolist(), 101)
        return dict(stage=stage, ok=True, raw_points=path, raw_waypoints=len(path),
                    end_q=path[-1]["q"], fraction=self.fraction)

    def state_valid(self, q):
        self.calls.append(("state", q))
        return dict(valid=self.valid(q), contacts=[])


class PlannerTests(unittest.TestCase):
    def setUp(self):
        self.backend = Backend()
        self.planner = worker.Planner(self.backend, CONFIG, Core)

    def test_side_preference_then_diverse_alternative_and_return(self):
        w=object.__new__(worker.Worker)
        w.backend,w.planner=self.backend,self.planner
        poses={0:np.eye(4)}
        def ik(seed, pose):
            T=np.asarray(pose['matrix'])
            if T[0,3]<0 and not allow_left:
                return None
            i=len(poses)
            poses[i]=T
            return [i*.0001]+[0.]*5
        self.backend.solve=ik
        self.planner.robot_model.fk=lambda q,*args: poses[round(q[0]*10000)]
        self.planner.validate_nodes=lambda nodes: dict(valid=True)
        request=dict(mode='triple',main_camera=np.eye(4).tolist(),start_q=[0.]*6,main_q=[0.]*6,
                     target_xyz_m=[0,0,.30],role='left')
        allow_left=True
        preferred=w.plan_viewpoint(request)
        self.assertTrue(preferred['ok'],preferred)
        self.assertFalse(preferred['adaptive'])
        self.assertEqual(preferred['physical_side'],'left')
        allow_left=False
        first=w.plan_viewpoint(request)
        self.assertTrue(first['ok'],first)
        self.assertTrue(first['adaptive'])
        self.assertEqual(first['physical_side'],'right')
        previous=self.planner.robot_model.fk(first['goal_q'])
        request.update(role='right',adaptive=True,start_q=first['goal_q'],other_cameras={'left':previous.tolist()})
        second=w.plan_viewpoint(request)
        self.assertTrue(second['ok'],second)
        self.assertGreater(second['separation_deg'],30.)
        self.assertEqual(second['physical_side'],'right')
        request.update(role='main',goal_q=[0.]*6,start_q=second['goal_q'])
        self.assertEqual(w.plan_viewpoint(request)['goal_q'],[0.]*6)

    def test_joint_compensation_keeps_view_path_in_measured_coordinates(self):
        w=object.__new__(worker.Worker)
        w.backend,w.planner=self.backend,self.planner
        bias=np.array([0.,3.,-2.,-5.,-.4,0.])
        poses=[np.eye(4)]
        def ik(seed,pose):
            np.testing.assert_allclose(seed,np.deg2rad(bias))
            poses.append(np.array(pose['matrix']))
            return (np.asarray(seed)+[.01,0,0,0,0,0]).tolist()
        def fk(q,*args):
            np.testing.assert_allclose(q[1:],np.deg2rad(bias)[1:])
            return poses[-1]
        self.backend.solve=ik
        self.planner.robot_model.fk=fk
        self.planner.validate_nodes=lambda nodes: dict(valid=True)
        out=w.plan_viewpoint(dict(main_camera=np.eye(4).tolist(),start_q=[0.]*6,role='left',
                                  target_xyz_m=[0,0,.30],vision_offsets_deg=bias.tolist()))
        self.assertTrue(out['ok'],out)
        np.testing.assert_allclose(out['goal_q'],[.01,0,0,0,0,0],atol=1e-9)

    def test_model_offset_once_and_round_trip_all_stages(self):
        offset=[0.,2.,-1.,-3.,.5,0.]
        bias=np.deg2rad(offset)
        start=np.array([.1,-.3,.05,.4,-.2,.3])
        p=self.planner
        p.set_offsets(offset)
        seen=[]
        def record(seed,pose):
            seen.append(seed)
            return (np.asarray(seed)+.01).tolist()
        self.backend.solve=record
        joints=[]
        joint=self.backend.plan_joint
        def trace(stage,a,b):
            joints.append((stage,a,b))
            return joint(stage,a,b)
        self.backend.plan_joint=trace
        result=p.plan(start.tolist(),[candidate()],fixed_pose=True)
        self.assertTrue(result['ok'],result.get('message'))
        np.testing.assert_allclose(seen[0],start+bias)
        np.testing.assert_allclose(joints[0][1],start+bias)
        np.testing.assert_allclose(joints[1][2],start+bias)
        s1,s2,s3,s4=[s['raw_points'] for s in result['segments']]
        np.testing.assert_allclose(s1[0]['q'],start)
        np.testing.assert_allclose(s2[0]['q'],s1[-1]['q'])
        np.testing.assert_allclose(s2[-1]['q'],np.array(s1[-1]['q'])+.01)
        np.testing.assert_allclose(s3[-1]['q'],s1[-1]['q'])
        np.testing.assert_allclose(s4[-1]['q'],start)
        native=[]
        self.backend.validate_native=lambda nodes:native.append(nodes[0]['q']) or dict(valid=True)
        for delta in [bias,np.zeros(6)]:
            if not delta.any():p.set_offsets(None)
            self.backend.calls.clear()
            checked=p.validate_nodes([dict(t_us=0,q=start.tolist(),v=[0.]*6)])
            self.assertTrue(checked['valid'])
            np.testing.assert_allclose(native[-1],start)
            np.testing.assert_allclose(self.backend.calls[-1][1],start+delta)

    def test_unreachable_views_report_all_attempts(self):
        w=object.__new__(worker.Worker)
        w.backend,w.planner=self.backend,self.planner
        self.backend.solve=lambda *_:None
        r=w.plan_viewpoint(dict(main_camera=np.eye(4).tolist(),start_q=[0.]*6,
                               target_xyz_m=[0,0,.30],role='left'))
        self.assertFalse(r['ok'])
        self.assertEqual(r['failures'],{'逆解未找到':3*6+5*8})
        self.assertNotIn('VIEW_LEFT',self.backend.calls)

    def test_view_shrinks_after_large_ik_and_path_detour(self):
        w=object.__new__(worker.Worker)
        w.backend,w.planner=self.backend,self.planner
        poses=[np.eye(4)]
        start=[math.radians(-170),0.,0.,0.,0.,0.]
        def ik(seed,pose):
            poses.append(np.asarray(pose['matrix']))
            # First solution winds J5. Later solutions use equivalent
            # J1 encoder coordinates near -170, not an absolute 90° limit.
            return [math.radians(191),0.,0.,0.,1.8 if len(poses)==2 else 0.,0.]
        self.backend.solve=ik
        self.planner.robot_model.fk=lambda *_: poses[-1]
        self.planner.validate_nodes=lambda nodes: dict(valid=True)
        original=self.backend.plan_joint
        def detour(stage,q,goal):
            r=original(stage,q,goal)
            if self.backend.calls.count(stage)==1:
                path=points(q,[q[0],0.,0.,0.,0.,1.6],3)+points([q[0],0.,0.,0.,0.,1.6],goal,3)[1:]
                for i,p in enumerate(path):
                    p['time_ms']=i*8000.
                r['raw_points']=path
            return r
        self.backend.plan_joint=detour
        result=w.plan_viewpoint(dict(main_camera=np.eye(4).tolist(),start_q=start,main_q=start,
                                     target_xyz_m=[0,0,.30],role='left'))
        self.assertTrue(result['ok'],result.get('error'))
        self.assertEqual(result['angle_deg'],15.)
        self.assertEqual(self.backend.calls.count('ik'),3)
        self.assertEqual(self.backend.calls.count('VIEW_LEFT'),2)
        self.assertAlmostEqual(math.degrees(result['goal_q'][0]),-169.)

    def test_view_refuses_excess_even_in_fallback_and_on_return(self):
        w=object.__new__(worker.Worker)
        w.backend,w.planner=self.backend,self.planner
        self.backend.solve=lambda *_:[0.,0.,0.,0.,0.,1.9]
        request=dict(main_camera=np.eye(4).tolist(),start_q=[0.]*6,main_q=[0.]*6,
                     target_xyz_m=[0,0,.30],role='right')
        out=w.plan_viewpoint(request)
        self.assertFalse(out['ok'])
        self.assertIn('J6',out['error'])
        self.assertIn('±90°',out['error'])
        self.assertNotIn('VIEW_RIGHT',self.backend.calls)
        request.update(role='main',start_q=[1.8]+[0.]*5,goal_q=[0.]*6)
        out=w.plan_viewpoint(request)
        self.assertFalse(out['ok'])
        self.assertIn('J1',out['error'])
        self.assertNotIn('VIEW_MAIN',self.backend.calls)

    def test_preserves_four_stages_and_all_raw_points(self):
        result = self.planner.plan([.2]*6, [candidate()], return_q=[.12]*6)
        self.assertTrue(result["ok"])
        self.assertTrue(result["plan_only"])
        self.assertEqual([s["stage"] for s in result["segments"]],
                         ["1_PREGRASP", "2_APPROACH", "3_LIFT", "4_RETURN_CAPTURE"])
        self.assertEqual(len(result["segments"][1]["raw_points"]), 101)
        self.assertEqual(result["segments"][0]["raw_points"][0]["q"], [.2]*6)
        self.assertEqual(result["segments"][-1]["raw_points"][-1]["q"], [.12]*6)
        self.assertEqual(self.backend.calls[0], "scene")
        self.assertEqual(result["max_j6_delta_deg"], 120.)

    def test_partial_cartesian_is_never_arrived_or_lifted(self):
        for fraction in (.9, .999, float("nan")):
            self.backend.fraction = fraction
            result = self.planner.plan([0.]*6, [candidate()])
            self.assertFalse(result["ok"])
            self.assertEqual(result["segments"], [])
            self.assertNotIn("4_RETURN_CAPTURE", self.backend.calls)

    def test_smaller_weighted_symmetric_solution_wins(self):
        def solve(seed, pose):
            q = list(seed)
            q[0] = .2 if pose["matrix"][1][1] > 0 else .1
            return q
        self.backend.solve = solve
        result = self.planner.plan([0.]*6, [candidate()])
        self.assertEqual(result["flip_deg"], 180)
        self.assertEqual(result["tilt_deg"], 0)

    def test_full_path_cost_beats_first_feasible_and_cheapest_pregrasp(self):
        def solve(seed, pose):
            tilt = round(math.degrees(math.acos(-pose['matrix'][2][2])))
            x = .02 if tilt == 0 else .08 if tilt == 25 and pose['matrix'][1][1]<0 else .25
            return [x,0.,0.,0.,0.,0.]
        self.backend.solve = solve
        original = self.backend.plan_joint
        def detour(stage, start, end):
            path = original(stage, start, end)
            if stage == '4_RETURN_CAPTURE' and abs(start[0]-.02)<1e-6:
                path['raw_points'][5]['q'][1] = .7
            return path
        self.backend.plan_joint = detour
        result = self.planner.plan([0.]*6,[candidate()])
        self.assertTrue(result['ok'])
        self.assertEqual((result['tilt_deg'],result['flip_deg']),(25,180))
        self.assertAlmostEqual(result['motion_cost'], 2*(.08*3+.01*sum(worker.BIG_ARM_WEIGHTS)))

    def test_both_depths_compete_even_after_a_valid_fitted_path(self):
        c = dict(candidate(), approach_m=.02, depth_profile=dict(
            xy=[.1,.4],table=.04,height=.08,slope=[0.,0.],noise=.001))
        # At this fixed angle both the 48 mm fit and 20 mm prediction are valid.
        # The fit looks easiest at the pregrasp, but its return makes a large detour.
        def solve(seed,pose):
            fitted = min(abs(pose['xyz_m'][2]-z) for z in (.072,.172)) < 1.e-6
            return [.01 if fitted else .04]+[0.]*5
        self.backend.solve = solve
        original = self.backend.plan_joint
        def detour(stage,start,end):
            path = original(stage,start,end)
            if stage=='4_RETURN_CAPTURE' and start[0]<.02:
                path['raw_points'][5]['q'][4] = 1.7
            return path
        self.backend.plan_joint = detour
        result = self.planner.plan([0.]*6,[c],fixed_pose=True)
        self.assertTrue(result['ok'],result['message'])
        self.assertEqual(self.backend.calls.count('4_RETURN_CAPTURE'),2)
        self.assertEqual(result['selected_candidate']['depth_fit']['mode'],'prediction')
        self.assertAlmostEqual(result['target_tcp_mm'][2],100.)
        self.assertAlmostEqual(result['route_score'],sum(result['score_terms'].values()))
        self.backend.plan_joint = original
        result = self.planner.plan([0.]*6,[c],fixed_pose=True)
        self.assertEqual(result['selected_candidate']['depth_fit']['mode'],'fitted')

    def test_score_tracks_tcp_wrist_and_insertion_without_changing_joint_cost(self):
        score = lambda length,wrist,depth: worker.route_score(3.,length,wrist,
            dict(insertion_mm=depth,fitted_insertion_mm=40.))[0]
        baseline = score(.5,.1,40.)
        self.assertGreater(score(1.,.1,40.),baseline)
        self.assertGreater(score(.5,1.,40.),baseline)
        self.assertGreater(score(.5,.1,20.),baseline)
        self.assertGreater(score(.5,.1,50.),baseline)
        self.assertEqual(worker.route_score(3.,.5,.1,{})[0],baseline)

    def test_original_non_grid_tilt_is_searchable_with_symmetry(self):
        c = candidate()
        a = math.radians(27.37)
        r = np.array([[math.cos(a),0,math.sin(a)],[0,-1,0],[math.sin(a),0,-math.cos(a)]])
        c['tcp_grasp']=Core.pose_dict_from_matrix(Core.make_transform(r,[.1,.4,.1]))
        self.backend.solve=lambda seed,p: [0.]*6 if np.allclose(
            np.array(p['matrix'])[:3,:3],r@np.diag([-1,-1,1])) else None
        result=self.planner.plan([0.]*6,[c])
        self.assertTrue(result['ok'])
        self.assertAlmostEqual(result['tilt_deg'],27.37)
        self.assertEqual(result['flip_deg'],180)
        np.testing.assert_allclose(np.subtract(result['target_tcp_mm'],result['pregrasp_tcp_mm']),r[:,2]*100)

    def test_vertical_reprojects_tilted_jaws_and_keeps_symmetric_search(self):
        c = candidate()
        # Tilted input with non-axis-aligned jaw heading and a 100 mm backoff.
        rot = np.array([[-.6, -.64, .48], [-.8, .48, -.36], [0., -.6, -.8]])
        origin = np.array([.1,.4,.1])
        c['tcp_grasp'] = Core.pose_dict_from_matrix(Core.make_transform(rot,origin))
        c['tcp_pregrasp'] = Core.pose_dict_from_matrix(Core.make_transform(rot,origin-.1*rot[:,2]))
        saved = copy.deepcopy(c)
        self.backend.solve = lambda seed,pose: [.01]*6 if pose['matrix'][0][1]>0 else None
        with patch.object(self.backend,'plan_cartesian',wraps=self.backend.plan_cartesian) as cart:
            result = self.planner.plan([0.]*6,[c],vertical=True)
        self.assertTrue(result['ok'],result['message'])
        self.assertTrue(result['vertical'])
        self.assertEqual((result['tilt_deg'],result['flip_deg']),(0,180))
        chosen = result['selected_candidate']
        goal = np.array(chosen['tcp_grasp']['matrix'])
        pre = np.array(chosen['tcp_pregrasp']['matrix'])
        np.testing.assert_allclose(goal[:3,1],[.8,-.6,0])
        np.testing.assert_allclose(goal[:3,2],[0,0,-1])
        np.testing.assert_allclose(goal[:3,3],origin)
        np.testing.assert_allclose(pre[:3,:3],goal[:3,:3])
        np.testing.assert_allclose(pre[:3,3]-origin,[0,0,.1])
        self.assertEqual(cart.call_args.args[0],'2_APPROACH')
        self.assertEqual(cart.call_args.args[1],result['segments'][0]['raw_points'][-1]['q'])
        np.testing.assert_allclose(cart.call_args.args[2]['matrix'],goal)
        self.assertEqual(c,saved)

    def test_vertical_never_falls_back_to_tilt(self):
        self.backend.solve = lambda seed,pose: None if pose['matrix'][2][2]<-.99 else seed
        result=self.planner.plan([0.]*6,[candidate()],vertical=True)
        self.assertFalse(result['ok'])
        self.assertIn('竖直抓取',result['message'])
        self.assertNotIn('1_PREGRASP',self.backend.calls)
        self.assertTrue(self.planner.plan([0.]*6,[candidate()])['ok'])

    def test_tilt_order_and_first_viable_candidate_match_source(self):
        def solve(seed, pose):
            tilt = math.degrees(math.acos(-pose["matrix"][2][2]))
            return list(seed) if tilt >= 24.9 else None
        self.backend.solve = solve
        result = self.planner.plan([0.]*6, [candidate(), candidate(.11)])
        self.assertEqual(result["tilt_deg"], 25)
        self.assertEqual(result["selected_candidate_rank"], 1)
        self.assertEqual(result["flip_deg"], 0)
        for pose in self.backend.ik_poses:
            r = np.array(pose["matrix"])[:3, :3]
            np.testing.assert_allclose(r.T@r, np.eye(3), atol=1e-12)
            self.assertAlmostEqual(np.linalg.det(r), 1.)

    def test_only_first_eight_candidates(self):
        self.backend.solve = lambda seed, pose: None
        result = self.planner.plan([0.]*6, [candidate(.01*i) for i in range(9)])
        self.assertFalse(result["ok"])
        distinct = {tuple(np.array(p["matrix"]).ravel()) for p in self.backend.ik_poses}
        self.assertEqual(len(distinct), 8*6*2)

    def test_wrist_limit_relative_to_start_not_absolute(self):
        start = [0.]*5+[math.radians(120)]
        self.backend.solve = lambda seed, pose: [0.]*5+[math.radians(140)]
        self.assertTrue(self.planner.plan(start, [candidate()])["ok"])
        self.backend.solve = lambda seed, pose: [0.]*5+[math.radians(271)]
        result = self.planner.plan(start, [candidate()])
        self.assertFalse(result["ok"])
        self.assertIn('接近点 J6 超范围', result['message'])
        self.assertNotIn('无有效逆解', result['message'])

    def test_failed_ik_reports_actual_stage_only(self):
        self.backend.solve = lambda seed, pose: None
        result = self.planner.plan([0.]*6,[candidate()])
        self.assertIn('接近点无有效逆解',result['message'])
        self.assertNotIn('J6',result['message'])
        self.assertNotIn('抓取点无有效逆解',result['message'])
        self.assertEqual(result['segments'],[])

    def test_160_degree_solution_seeds_equivalent_minus_20_before_limit(self):
        def solve(seed, pose):
            if pose["matrix"][1][1] > 0:
                return [0.]*5+[math.radians(120)]
            # Only the partner solution's short equivalent seed finds this branch.
            if abs(math.degrees(seed[5])+60) < .01:
                return [0.]*5+[math.radians(-60)]
            return None
        self.backend.solve = solve
        result = self.planner.plan([0.]*5+[math.radians(-40)], [candidate()])
        self.assertTrue(result["ok"])
        self.assertEqual(result["flip_deg"], 180)
        self.assertAlmostEqual(math.degrees(result["segments"][0]["raw_points"][-1]["q"][5])+40, -20)

    def test_weighted_arm_motion_can_outweigh_a_shorter_wrist_turn(self):
        def solve(seed, pose):
            if pose["matrix"][1][1] > 0:
                return [0.]*5+[math.radians(110)]
            return [math.radians(36)]+[0.]*4+[math.radians(-70)]
        self.backend.solve = solve
        result = self.planner.plan([0.]*6, [candidate()])
        self.assertTrue(result["ok"])
        # Reference cost in degrees: 275 vs 283. J6 alone would pick 180.
        self.assertEqual(result["flip_deg"], 0)

    def test_closest_wrist_wins_when_other_axes_are_equal(self):
        def solve(seed, pose):
            return [0.]*5+[math.radians(110 if pose["matrix"][1][1] > 0 else -70)]
        self.backend.solve = solve
        result = self.planner.plan([0.]*6, [candidate()])
        self.assertTrue(result["ok"])
        self.assertEqual(result["flip_deg"], 180)
        self.assertAlmostEqual(math.degrees(result["segments"][0]["raw_points"][-1]["q"][5]), -70)

    def test_360_periodic_representation_respects_physical_limits(self):
        # General periodicity test with a hypothetical +/-200 degree wrist.
        # The actual controller has the narrower bounds from model_config.hpp.
        self.planner.bounds[5] = (-math.radians(200), math.radians(200))
        start = [0.]*5+[math.radians(170)]
        q = self.planner._nearest_periodic([0.]*5+[math.radians(-170)], start)
        self.assertAlmostEqual(math.degrees(q[5]), 190)
        # The +210 representation is outside the actual J6 upper bound.
        q = self.planner._nearest_periodic([0.]*5+[math.radians(-150)], start)
        self.assertAlmostEqual(math.degrees(q[5]), -150)

    def test_offset_tcp_flips_orientation_without_moving_grasp_point(self):
        tcp = Core.make_transform(np.eye(3), [.0282, .00834, .25627])
        self.planner.tcp = tcp
        self.planner.tcp_flange = np.linalg.inv(tcp)
        rotation = np.diag([-1., 1., -1.])
        position = np.array([.1, .4, .2])
        flanges = []
        for flip in (np.eye(3), np.diag([-1., -1., 1.])):
            flange = np.array(self.planner._flange(rotation@flip, position)["matrix"])
            np.testing.assert_allclose((flange@tcp)[:3, 3], position, atol=1e-12)
            flanges.append(flange)
        self.assertGreater(np.linalg.norm(flanges[0][:3, 3]-flanges[1][:3, 3]), .05)

    def test_pedestal_is_retained(self):
        self.planner.robot_model.fk = lambda *_: Core.make_transform(np.eye(3), [0., 0., -.04])
        result = self.planner.plan([0.]*6, [candidate()])
        self.assertFalse(result["ok"])
        self.assertIn("底座", result["message"])

    def test_unplannable_branch_does_not_discard_remaining_choices(self):
        original=self.backend.plan_joint
        rejected=[]
        def plan(stage,start,end):
            if not rejected:
                rejected.append(stage)
                return dict(stage=stage,ok=False,error='offline blocked branch')
            return original(stage,start,end)
        self.backend.plan_joint=plan
        result=self.planner.plan([0.]*6,[candidate()])
        self.assertTrue(result['ok'])
        self.assertEqual(rejected,['1_PREGRASP'])

    def test_native_rejection_cannot_be_reported_as_clear(self):
        self.backend.validate_native=lambda nodes: dict(valid=False,clear=False,message='controller rejected')
        result=self.planner.validate_nodes([dict(q=[0.]*6,v=[0.]*6,t_us=0),dict(q=[0.]*6,v=[0.]*6,t_us=40000)])
        self.assertFalse(result['clear'])
        self.assertFalse(any(isinstance(call,tuple) for call in self.backend.calls))

    def test_reverse_lift_is_exact_full_time_reversal(self):
        original = [dict(q=[i]*6, vel=[i+.1]*6, acc=[i+.2]*6, time_ms=t)
                    for i, t in enumerate([0., 120., 500.])]
        saved = copy.deepcopy(original)
        reverse = worker.reverse_path(original)
        self.assertEqual([p["time_ms"] for p in reverse], [0., 380., 500.])
        for before, after in zip(original, reversed(reverse)):
            self.assertEqual(before["q"], after["q"])
            self.assertEqual(before["acc"], after["acc"])
            self.assertEqual(before["vel"], [-v for v in after["vel"]])
        self.assertEqual(original, saved)

    def test_validate_actual_hermite_interior_not_just_endpoints(self):
        nodes = [dict(q=[0.]*6, v=[2.]*6, t_us=0),
                 dict(q=[0.]*6, v=[-2.]*6, t_us=1_000_000)]
        self.backend.valid = lambda q: q[0] <= .4
        result = self.planner.validate_nodes(nodes)
        self.assertFalse(result["valid"])
        self.assertGreater(result["checked_points"], 2)
        self.assertLess(result["time_s"], 1.)
        self.backend.valid = lambda q: True
        result = self.planner.validate_nodes(nodes)
        self.assertTrue(result["clear"])
        self.assertEqual(result["checked_points"], 101)

    def test_cached_worker_drops_previous_camera_correction(self):
        with patch.object(worker,'load_original',return_value=Core):
            process=worker.Worker(config_path='fixture.yaml',backend_factory=Backend)
        q=[.1]*6
        offsets=[0,2,-1,3,.5,0]
        request=dict(cmd='validate_nodes',nodes=[dict(t_us=0,q=q,v=[0.]*6)])
        result=process.dispatch(dict(request,vision_offsets_deg=offsets))
        self.assertEqual(result['path_frame'],'encoder')
        self.assertEqual(result['vision_offsets_deg'],offsets)
        np.testing.assert_allclose(process.backend.calls[-1][1],q+np.deg2rad(offsets))
        planner=process.planner
        result=process.dispatch(request)
        self.assertIs(planner,process.planner)
        self.assertNotIn('vision_offsets_deg',result)
        np.testing.assert_allclose(process.backend.calls[-1][1],[.1]*6)

    def test_missing_or_invalid_real_start_never_opens_ros(self):
        factory = unittest.mock.Mock(side_effect=AssertionError("must not initialize ROS"))
        with patch.object(worker, "load_original", return_value=Core):
            process = worker.Worker(backend_factory=factory)
        for q in (None, [], [0.]*5, [float("nan")]*6):
            with self.assertRaises((ValueError, TypeError)):
                process.dispatch(dict(cmd="plan", q_rad=q, candidates=[candidate()]))
        with self.assertRaises(ValueError):
            process.dispatch(dict(cmd="execute"))
        factory.assert_not_called()


class BoundaryTests(unittest.TestCase):
    def test_ros_trajectory_names_are_mapped_and_not_decimated(self):
        names = list(reversed(worker.JOINT_ORDER))
        path = types.SimpleNamespace(joint_names=names, points=[types.SimpleNamespace(
            positions=[6., 5., 4., 3., 2., 1.], velocities=[.6, .5, .4, .3, .2, .1],
            accelerations=[0.]*6, time_from_start=types.SimpleNamespace(sec=0, nanosec=i*1000000))
            for i in range(101)])
        result = worker.RosBackend._points(path)
        self.assertEqual(len(result), 101)
        self.assertEqual(result[0]["q"], [1., 2., 3., 4., 5., 6.])
        self.assertEqual(result[0]["vel"], [.1, .2, .3, .4, .5, .6])

    def test_untimed_moveit_trajectory_is_explicit_failure(self):
        p = types.SimpleNamespace(positions=[0.]*6, velocities=[], accelerations=[],
                                 time_from_start=types.SimpleNamespace(sec=0, nanosec=0))
        trajectory = types.SimpleNamespace(joint_names=worker.JOINT_ORDER, points=[p, p])
        with self.assertRaisesRegex(ValueError, "严格递增"):
            worker.RosBackend._points(trajectory)

    def test_invalid_final_nodes_do_not_get_silently_reordered(self):
        for nodes in ([], [dict(q=[0.]*6, v=[0.]*6, t_us=0)]*2,
                      [dict(q=[0.]*6, v=[0.]*5, t_us=0)]):
            with self.assertRaises(ValueError):
                list(worker.interpolated_nodes(nodes))

    def test_gpu_endpoint_and_joint_order_checked_before_adaptation(self):
        backend=object.__new__(worker.RosBackend)
        a,b=[0.]*6,[.1]*6
        data=dict(names=worker.JOINT_ORDER,plan_only=True,q=[a,b],vel=[a,a],
                  t_ms=[0,100],compute_ms=1.,source='test')
        backend.gpu=types.SimpleNamespace(status='ready',call=lambda *args:data)
        plan=backend.plan_joint('test',a,b)
        self.assertEqual(plan['planner'],'cuRobo')
        self.assertEqual(plan['end_q'],b)
        self.assertGreater(plan['raw_points'][-1]['time_ms'],100)
        self.assertFalse(backend.plan_joint('test',b,a)['ok'])
        data['names']=worker.JOINT_ORDER[::-1]
        self.assertFalse(backend.plan_joint('test',a,b)['ok'])

    def test_gpu_joint_planning_and_no_execution_client(self):
        source = Path(worker.__file__).read_text(encoding="utf8")
        tree = ast.parse(source)
        clients = [n for n in ast.walk(tree) if isinstance(n, ast.Call) and
                   isinstance(n.func, ast.Name) and n.func.id == "ActionClient"]
        self.assertEqual(clients, [])
        self.assertIn("self.gpu.call('grasp_joint'", source)
        self.assertIn("result.get('plan_only') is not True", source)
        self.assertNotIn("socket", [n.names[0].name for n in ast.walk(tree) if isinstance(n, ast.Import)])
        launch = Path(worker.__file__).with_name("hggd_plan_only.launch.py").read_text(encoding="utf8")
        self.assertIn('"allow_trajectory_execution": False', launch)
        self.assertNotIn("s360eco_comm", launch)


if __name__ == "__main__":
    unittest.main()
