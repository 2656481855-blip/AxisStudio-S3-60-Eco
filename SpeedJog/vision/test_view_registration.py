import unittest

import numpy as np
from scipy.spatial.transform import Rotation

import multiview as mv
from view_registration import register, _consensus


class RegistrationTests(unittest.TestCase):
    def test_orbit_from_fixed_optical_center(self):
        main = mv.make_transform(Rotation.from_euler('x', 180, degrees=True).as_matrix(),
                                 np.array([.31, -.03, .44]))
        for target in (np.array([.31,-.03,.10]), np.array([.38,-.09,.10])):
            for diagonal in (0., 35., -35.):
                for role, sign in [('left', -1), ('right', 1)]:
                    pose = mv.observation_pose(main, target, role, 25, diagonal)
                    ray = target - pose[:3,3]
                    np.testing.assert_allclose(ray/np.linalg.norm(ray), pose[:3,2], atol=1e-10)
                    self.assertAlmostEqual(np.linalg.norm(ray), np.linalg.norm(target-main[:3,3]))
                    np.testing.assert_allclose(pose[:3,:3].T@pose[:3,:3], np.eye(3), atol=1e-10)
                    self.assertGreater(sign*(pose[0,3]-main[0,3]), 0)
                    self.assertIsNone(mv.duplicate_view(pose, {'main':main}, target))

    def test_roll_and_range_only_not_new_view(self):
        target = [.0,.0,.35]
        pose = np.diag([-1.,-1.,1.,1.])
        for dz in (0., .01):
            pose[2,3] = dz
            self.assertEqual(mv.duplicate_view(pose, {'left': np.eye(4)}, target), 'left')

    def test_fit_is_local_and_uses_background(self):
        rgb = np.random.default_rng(9).integers(0,256,(180,240,3),dtype=np.uint8)
        depth = np.full(rgb.shape[:2],.35,np.float32)
        intr = dict(fx=240.,fy=240.,ppx=120.,ppy=90.)
        mask = np.zeros_like(depth,bool)
        mask[50:120,60:130] = True
        raw = mv.make_transform(Rotation.from_rotvec([.04,-.03,.02]).as_matrix(),
                                np.array([.035,.008,.004]))
        original = raw.copy()
        # 12 pixels on a plane at 350 mm correspond to 17.5 mm.
        side = np.roll(rgb,-12,axis=1)
        fit, info = register((rgb,depth,intr,np.eye(4)), (side,depth,intr,raw), mask)
        np.testing.assert_array_equal(raw, original)
        self.assertLess(info['after_mm'],info['before_mm'])
        np.testing.assert_allclose(fit[:3,3], [.0175,0.,0.], atol=.001)
        np.testing.assert_allclose(fit[:3,:3], np.eye(3), atol=.003)
        for image, excluded in ((np.zeros_like(rgb),mask), (rgb,np.ones_like(mask))):
            fit, info = register((image,depth,intr,np.eye(4)), (side,depth,intr,raw), excluded)
            self.assertEqual(info['method'],'handeye')
            np.testing.assert_array_equal(fit, raw)

    def test_outliers_and_degeneracy(self):
        rng = np.random.default_rng(42)
        a = rng.uniform(0,.2,(27,3))
        b = a + [.015,.012,-.008]
        b[:11] = rng.uniform(0,.2,(11,3))
        T, keep = _consensus(a,b)
        self.assertEqual(keep.sum(),16)
        np.testing.assert_allclose(T[:3,3],[.015,.012,-.008],atol=1e-8)
        self.assertIsNone(_consensus(a*0,b))
