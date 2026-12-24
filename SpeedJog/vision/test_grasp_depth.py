"""No devices. Synthetic aligned depths in metres and reference-planner doubles."""
import copy
import json
import unittest
import numpy as np
import grasp_depth as gd
from test_hggd_plan_worker import Core, Backend, CONFIG, candidate, worker


def scene(height=.04):
    y,x = np.indices((240, 320))
    mask = (abs(x-160)<21) & (abs(y-120)<25)
    depth = np.where(mask, .5-height, .5)
    depth[::13] = 0
    depth[100:102, 145:160] = .2
    depth[60:90, 210:230] = .36
    transform = np.diag([1., -1., -1., 1.])
    transform[:3, 3] = [.1,.4,.5]
    c = candidate()
    c['width_m'] = .04
    return c, depth, mask, [500,500,160,120], transform


class Tests(unittest.TestCase):
    def test_lower_platform_uses_local_support_through_final_validation(self):
        c,d,m,k,t = scene(.04)
        t[:3,3] = [.489,-.045,.325]
        rot = np.diag([-1.,1.,-1.])
        c['tcp_grasp'] = Core.pose_dict_from_matrix(Core.make_transform(rot,[.489,-.045,-.14]))
        c['tcp_pregrasp'] = Core.pose_dict_from_matrix(Core.make_transform(rot,[.489,-.045,-.04]))
        gd.annotate([c],d,m,k,t)
        planner = worker.Planner(Backend(),CONFIG,Core)
        result = planner.plan([0.]*6,[c],fixed_pose=True)
        self.assertTrue(result['ok'])
        np.testing.assert_allclose(result['target_tcp_mm'],[489,-45,-159])
        nodes = [dict(q=[0.]*6,v=[0.]*6,t_us=i) for i in (0,20000)]
        for z,valid in [(-.159,True),(-.174,False)]:
            planner.robot_model.fk = lambda *_: Core.make_transform(rot,[.489,-.045,z])
            check = planner.validate_nodes(nodes,depth_profile=c['depth_profile'])
            self.assertEqual(check['valid'],valid)

    def test_gripper_straddling_worktop_edge_still_checks_worktop(self):
        planner = worker.Planner(Backend(),CONFIG,Core)
        rot = np.diag([-1.,1.,-1.])
        for y,blocked in [(.06,False),(.08,True),(.15,True)]:
            pose = Core.make_transform(rot,[.38,y,-.055])
            self.assertEqual(bool(planner._surface_error(pose,None)),blocked)

    def test_profile_does_not_change_candidates(self):
        c, *args = scene()
        original = copy.deepcopy(c)
        pool = [c, copy.deepcopy(c)]
        gd.annotate(pool, *args)
        self.assertEqual(len(pool), 2)
        for item in pool:
            profile = item.pop('depth_profile')
            self.assertAlmostEqual(profile['table'], 0.)
            self.assertAlmostEqual(profile['height'], .04)
            self.assertEqual(item, original)

    def test_ambiguous_background_preserves_original(self):
        c,d,m,k,t = scene()
        d[:, :180] = 0
        gd.annotate([c], d,m,k,t)
        self.assertIsNone(c['depth_profile'])
        points = list(gd.options(c,np.diag([-1.,1.,-1.]),0.))
        self.assertEqual(len(points), 1)
        np.testing.assert_allclose(points[0][0],c['tcp_grasp']['xyz_m'])

    def test_raise_or_deepen_for_same_height_and_keep_safe_backup(self):
        c, *args = scene()
        gd.annotate([c], *args)
        for old in [-.01,.035]:
            c['tcp_grasp']['xyz_m'][2] = old
            points = list(gd.options(c,np.diag([-1.,1.,-1.]),0.))
            self.assertAlmostEqual(points[0][0][2],.016)
            self.assertEqual(points[0][1]['insertion_mm'],24.)
            self.assertAlmostEqual(points[-1][0][2],max(old,.006))
            self.assertEqual(c['tcp_grasp']['xyz_m'][2],old)

    def test_open_jaw_slope_tilt_and_flip(self):
        c,*args = scene(.016)
        gd.annotate([c],*args)
        p = c['depth_profile']
        p['slope'] = [.1,.04]
        r = np.array([[1,0,0],[0,-.8,.6],[0,-.6,-.8]])
        for rot in [r,r@np.diag([-1,-1,1])]:
            pos,fit = next(gd.options(c,rot,0))
            self.assertAlmostEqual(fit['clearance_mm'],6.)
            tcp = Core.make_transform(rot,pos)
            self.assertFalse(gd.near_table(p,tcp))
            tcp[2,3] -= .002
            self.assertTrue(gd.near_table(p,tcp))

    def test_local_estimate_below_nominal_does_not_lower_the_table(self):
        c,*args = scene(.02)
        gd.annotate([c],*args)
        p = c['depth_profile']
        p['table'] = -.05
        rot = np.diag([-1.,1.,-1.])
        pos,fit = next(gd.options(c,rot,0.))
        self.assertAlmostEqual(pos[2],.006)
        self.assertEqual(fit['clearance_mm'],6.)
        self.assertTrue(gd.near_table(p,Core.make_transform(rot,[.1,.4,.003]),0.))

    def test_real_planner_order_and_fallback(self):
        c,*args = scene()
        gd.annotate([c],*args)
        for fail in (False,True):
            backend = Backend()
            if fail:
                backend.solve = lambda seed,pose: None if pose['xyz_m'][2] < .05 else seed
            planner = worker.Planner(backend,CONFIG,Core)
            result = planner.plan([0.]*6,[c])
            self.assertTrue(result['ok'])
            json.dumps(result, allow_nan=False)
            self.assertAlmostEqual(result['target_tcp_mm'][2],100 if fail else 16)
            self.assertAlmostEqual(result['pregrasp_tcp_mm'][2]-result['target_tcp_mm'][2],100)
            self.assertEqual(result['selected_candidate_rank'],1)
            self.assertEqual(result['selected_candidate']['depth_fit']['mode'],'original' if fail else 'fitted')

    def test_fixed_axis_with_tilt_and_sloped_support(self):
        c,*args = scene()
        gd.annotate([c],*args)
        c['depth_profile'].update(slope=[.1,0],height=.08)
        rot=np.array([[-.8,0,.6],[0,1,0],[-.6,0,-.8]])
        origin=np.array([.1,.4,.06])
        c['tcp_grasp']=Core.pose_dict_from_matrix(Core.make_transform(rot,origin))
        c['tcp_pregrasp']=Core.pose_dict_from_matrix(Core.make_transform(rot,origin+[0,0,.10]))
        saved=copy.deepcopy(c)
        result=worker.Planner(Backend(),CONFIG,Core).plan([0.]*6,[c],fixed_pose=True)
        self.assertTrue(result['ok'])
        chosen=result['selected_candidate']
        grasp=np.array(chosen['tcp_grasp']['matrix'])
        pre=np.array(chosen['tcp_pregrasp']['matrix'])
        np.testing.assert_array_equal(grasp[:3,:3],rot)
        np.testing.assert_array_equal(pre[:3,:3],rot)
        np.testing.assert_allclose(rot.T@(grasp[:3,3]-origin),[0,0,.028/.86],atol=1e-10)
        np.testing.assert_allclose(rot.T@(grasp[:3,3]-pre[:3,3]),[0,0,.10],atol=1e-10)
        self.assertEqual(c,saved)

    def test_fixed_pose_does_not_change_tilt_flip_or_candidate_to_force_ik(self):
        backend=Backend()
        backend.solve=lambda seed,pose: None
        c=candidate()
        result=worker.Planner(backend,CONFIG,Core).plan([0.]*6,[c,candidate(.3)],fixed_pose=True)
        self.assertFalse(result['ok'])
        self.assertTrue(backend.ik_poses)
        for pose in backend.ik_poses:
            np.testing.assert_allclose(pose['matrix'],c['tcp_pregrasp']['matrix'])


if __name__ == '__main__':
    unittest.main()
