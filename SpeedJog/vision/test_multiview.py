"""Offline multi-view maths: known-pose alignment, voxel fusion, side prompts, symmetry."""
import math
import unittest

import numpy as np

from multiview import (base_from_camera, base_points_to_camera, camera_points, dedupe_candidates, expected_roles,
                       fuse_views, rigid_inverse, role_labels, sample_display, side_prompt_points, transform_points,
                       view_cloud, voxel_fuse)


def rotation_y(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]], float)


def rotation_z(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]], float)


class Renderer:
    """Tiny synthetic RGB-D renderer: enough to test geometry without a camera."""
    W, H = 160, 120
    K = dict(width=W, height=H, fx=300.0, fy=300.0, ppx=80.0, ppy=60.0, coeffs=[0.0] * 5)

    def __init__(self):
        self.points, self.colors, self.target = [], [], []
        x = np.linspace(-.03, .03, 100)
        y = np.linspace(-.03, .03, 100)
        gx, gy = np.meshgrid(x, y)
        p = np.column_stack((gx.ravel(), gy.ravel(), np.full(gx.size, .28)))
        self.points.append(p)
        self.colors.append(np.tile([40, 190, 120], (len(p), 1)).astype(np.uint8))
        self.target.append(np.ones(len(p), bool))
        xb = np.linspace(-.09, .09, 180); yb = np.linspace(-.08, .08, 180)
        gx, gy = np.meshgrid(xb, yb)
        bg = np.column_stack((gx.ravel(), gy.ravel(), np.full(gx.size, .34)))
        self.points.append(bg)
        self.colors.append(np.tile([90, 100, 120], (len(bg), 1)).astype(np.uint8))
        self.target.append(np.zeros(len(bg), bool))
        self.points = np.vstack(self.points); self.colors = np.vstack(self.colors); self.target = np.concatenate(self.target)

    def render(self, base_from_camera_pose):
        cam = transform_points(rigid_inverse(base_from_camera_pose), self.points)
        z = cam[:, 2]
        ok = z > .05
        u = np.rint(cam[:, 0] / z * self.K["fx"] + self.K["ppx"]).astype(int)
        v = np.rint(cam[:, 1] / z * self.K["fy"] + self.K["ppy"]).astype(int)
        ok &= (u >= 0) & (u < self.W) & (v >= 0) & (v < self.H)
        u, v, z = u[ok], v[ok], z[ok]
        cols = self.colors[ok]; tgt = self.target[ok]
        depth = np.full((self.H, self.W), np.inf, np.float32)
        rgb = np.zeros((self.H, self.W, 3), np.uint8)
        mask = np.zeros((self.H, self.W), bool)
        for i in np.argsort(-z):  # far first, near overwrites (z-buffer)
            depth[v[i], u[i]] = z[i]; rgb[v[i], u[i]] = cols[i]; mask[v[i], u[i]] = tgt[i]
        depth[~np.isfinite(depth)] = 0
        return dict(rgb=rgb, depth=depth, mask=mask, intrinsics=dict(self.K))


class MultiviewMathTests(unittest.TestCase):
    def poses(self):
        main = np.eye(4)
        left = np.eye(4); left[:3, :3] = rotation_y(.22); left[:3, 3] = [-.055, .004, -.012]
        right = np.eye(4); right[:3, :3] = rotation_y(-.20) @ rotation_z(.10); right[:3, 3] = [.06, -.006, -.01]
        return main, left, right

    def test_mode_roles_default_single_and_labels(self):
        self.assertEqual(expected_roles("single"), ("main",))
        self.assertEqual(expected_roles("dual"), ("main", "left"))
        self.assertEqual(expected_roles("triple"), ("main", "left", "right"))
        self.assertEqual(role_labels("single"), {"main": "主视角"})
        self.assertEqual(role_labels("triple")["right"], "右侧")
        with self.assertRaises(ValueError): expected_roles("nbv")

    def test_rigid_inverse_and_base_from_camera(self):
        cam = np.eye(4); cam[:3, :3] = rotation_y(.3) @ rotation_z(.2); cam[:3, 3] = [.1, -.03, .2]
        link = np.eye(4); link[:3, :3] = rotation_z(.4); link[:3, 3] = [.3, .1, .5]
        T = base_from_camera(link, cam)
        np.testing.assert_allclose(T, link @ cam)
        np.testing.assert_allclose(rigid_inverse(T) @ T, np.eye(4), atol=1e-12)
        p = np.array([[.1, -.2, .3], [0, 0, 0]])
        np.testing.assert_allclose(transform_points(T, rigid_inverse(T) @ np.eye(4), p) if False else
                                   transform_points(rigid_inverse(T), transform_points(T, p)), p, atol=1e-12)
        with self.assertRaises(ValueError): base_from_camera(np.eye(4) * 2, np.eye(4))

    def test_projection_matches_pixel_round_trip(self):
        K = Renderer.K
        pts = np.array([[.01, -.02, .3], [-.04, .03, .5]], np.float32)
        from multiview import project_points
        u, v, z = project_points(pts, K)
        cam, valid = camera_points(np.array([[0, 0, .28], [0, .5, 0]], np.float32), K)
        self.assertEqual(cam.shape, (2, 3))
        np.testing.assert_allclose(u, pts[:, 0] / pts[:, 2] * K["fx"] + K["ppx"])
        self.assertAlmostEqual(cam[0, 2], .28, places=5)
        with self.assertRaises(ValueError): camera_points(np.ones((2, 2), np.float32), dict(K, coeffs=[.1, 0, 0, 0, 0]))

    def test_known_pose_multiview_fusion_recovers_same_base_scene(self):
        scene = Renderer(); main, left, right = self.poses()
        frames = {role: scene.render(T) for role, T in (("main", main), ("left", left), ("right", right))}
        specs = [dict(role=role, rgb=frames[role]["rgb"], depth=frames[role]["depth"], mask=frames[role]["mask"],
                      intrinsics=frames[role]["intrinsics"], base_from_camera=T)
                 for role, T in (("main", main), ("left", left), ("right", right))]
        fused = fuse_views(specs, voxel_size_m=.005)
        self.assertEqual(fused["views_used"], ["main", "left", "right"])
        self.assertGreater(len(fused["points"]), 300)
        self.assertTrue(0 < fused["target_points"] if "target_points" in fused else fused["target"].sum() > 50)
        target = fused["points"][fused["target"]]
        # Every fused target voxel lies on the same synthetic plane in base_link.
        self.assertLess(float(np.abs(target[:, 2] - .28).max()), .004)
        self.assertLess(float(np.abs(target[:, 0]).max()), .031)
        self.assertLess(float(np.abs(target[:, 1]).max()), .031)
        # Environment-only voxels are far behind the plane and not mislabelled.
        env = fused["points"][~fused["target"]]
        self.assertGreater(float(np.percentile(env[:, 2], 10)), .31)
        # Overlap exists and every contributing view is recorded by bit.
        self.assertGreater(int(fused["overlap_points"]), 20)
        self.assertTrue(np.any(fused["view_mask"] == 3))
        self.assertTrue(np.any(fused["view_mask"] == 7))
        # Raw per-view alignment also lands on the known base geometry.
        cloud = view_cloud(frames["left"]["rgb"], frames["left"]["depth"], frames["left"]["mask"],
                           frames["left"]["intrinsics"], left, "left")
        self.assertEqual(cloud["bit"], 2)
        self.assertLess(float(np.abs(cloud["points"][cloud["target"]][:, 2] - .28).max()), .002)

    def test_adaptive_resolution_and_display_budget(self):
        c = dict(points=[[.0001,0,0],[.0011,0,0],[.0001,0,0],[.0011,0,0],[.0031,0,0]],
                 colors=[[20,40,60]]*5,target=[True,True,False,False,False],bit=1)
        fused = voxel_fuse([c,dict(c,bit=2)])
        self.assertEqual(fused["voxel_size_m"],.003)
        self.assertEqual(fused["target_voxel_size_m"],.001)
        self.assertEqual(fused["target"].sum(),2)
        self.assertEqual(len(fused["points"]),4)
        np.testing.assert_array_equal(sorted(fused["counts"]),[2,2,2,4])
        self.assertTrue((fused["view_mask"]==3).all())
        dense = dict(points=np.zeros((151000,3)),colors=np.zeros((151000,3)),target=np.arange(151000)<29000)
        display=sample_display(dense)
        self.assertEqual(len(display['points']),150000)
        self.assertEqual(display['target'].sum(),29000)
        with self.assertRaises(ValueError): voxel_fuse([c],target_voxel_size_m=0)

    def test_voxel_mean_and_target_separation(self):
        c1 = dict(points=[[0, 0, 0], [.001, 0, 0], [.02, 0, 0]], colors=[[10, 20, 30], [30, 40, 50], [70, 80, 90]],
                  target=[True, True, False], bit=1)
        c2 = dict(points=[[.002, 0, 0], [.003, 0, 0]], colors=[[50, 60, 70], [70, 80, 90]],
                  target=[True, True], bit=2)
        fused = voxel_fuse([c1, c2], voxel_size_m=.005)
        self.assertEqual(len(fused["points"]), 2, "target and environment never share a voxel")
        targets = fused["points"][fused["target"]]
        self.assertEqual(len(targets), 1)
        np.testing.assert_allclose(targets[0], [.0015, 0, 0], atol=1e-7)
        row = fused["target"] & (np.abs(fused["points"][:, 0] - .002) < .004)
        np.testing.assert_allclose(fused["colors"][row][0], [40, 50, 60], atol=1.01)
        self.assertEqual(int(fused["view_mask"][row][0]), 3)
        with self.assertRaises(ValueError): voxel_fuse([c1], voxel_size_m=.2)

    def test_display_sampling_is_bounded_and_deterministic(self):
        pts = np.random.default_rng(1).normal(size=(1000, 3)).astype(np.float32) * .001
        cols = np.zeros((1000, 3), np.uint8); target = np.arange(1000) < 300
        fused = dict(points=pts, colors=cols, target=target, view_mask=np.ones(1000, np.int32))
        a = sample_display(fused, 100); b = sample_display(fused, 100)
        self.assertLessEqual(len(a["points"]), 100)
        np.testing.assert_array_equal(a["points"], b["points"])
        self.assertGreater(int(a["target"].sum()), 0)
        self.assertLessEqual(int(a["target"].sum()), 33)

    def test_side_prompt_uses_depth_checked_projection_and_rejects_occlusion(self):
        scene = Renderer(); main, left, right = self.poses()
        m = scene.render(main); s = scene.render(left)
        main_cloud = view_cloud(m["rgb"], m["depth"], m["mask"], m["intrinsics"], main)
        target_base = main_cloud["points"][main_cloud["target"]].astype(np.float64)
        prompt = side_prompt_points(target_base, left, s["depth"], s["intrinsics"])
        self.assertGreater(prompt["visible"], 100)
        self.assertTrue(1 <= len(prompt["points"]) <= 10)
        self.assertEqual(prompt["box"][0] < prompt["box"][2], True)
        for u, v in prompt["points"]:
            self.assertTrue(s["mask"][v, u], "SAM seeds must land on the side-view target")
        self.assertTrue(prompt["visible_mask"].any())
        self.assertLessEqual(int(prompt["visible_mask"].sum()), int(s["mask"].sum()))
        # If a closer object is visible only in the side view it blocks the projection.
        occluded = dict(s, depth=np.full_like(s["depth"], .20))
        blocked = side_prompt_points(target_base, left, occluded["depth"], s["intrinsics"])
        self.assertEqual(blocked["visible"], 0)
        self.assertEqual(blocked["points"], [])
        self.assertIsNone(blocked["box"])

    def test_far_target_from_other_views_uses_real_alignment(self):
        # A wrong side pose (e.g. stale hand-eye) must not pass the known-plane check.
        scene = Renderer(); main, left, _ = self.poses()
        cloud = view_cloud(scene.render(main)["rgb"], scene.render(main)["depth"], scene.render(main)["mask"],
                           scene.render(main)["intrinsics"], left, "main")  # deliberately wrong pose
        err = float(np.abs(cloud["points"][cloud["target"]][:, 2] - .28).max())
        self.assertGreater(err, .005)

    def candidate(self, R, t, width=.03, score=.9, role="main", cid="c"):
        M = np.eye(4); M[:3, :3] = R; M[:3, 3] = t
        return dict(score=score, width_m=width, depth_m=.01, view_role=role, view_capture_id=cid,
                    tcp_grasp=dict(matrix=M.tolist()))

    def test_symmetric_candidates_keep_one_and_union_sources(self):
        R = rotation_z(.4)
        a = self.candidate(R, [.1, .2, .3], score=.95, role="main")
        b = self.candidate(R @ np.diag([-1., -1., 1.]), [.101, .201, .3], score=.88, role="left", cid="f2")
        c = self.candidate(R, [.12, .2, .3], score=.80, role="right", cid="f3")
        out = dedupe_candidates([c, b, a], pos_tol_m=.012, angle_tol_deg=8, limit=12)
        self.assertEqual(out["removed"], 1)
        self.assertEqual(len(out["candidates"]), 2)
        best = out["candidates"][0]
        self.assertEqual(best["id"] if "id" in best else best["score"], .95)
        self.assertEqual(best["sources"], ["main", "left"])
        self.assertTrue(best.get("symmetric_duplicate"))
        self.assertEqual([x["view_role"] for x in out["candidates"]], ["main", "right"])
        # A 30-degree orientation difference or a width difference is not a duplicate.
        d = self.candidate(R @ rotation_z(.5), [.1, .2, .3], score=.7, role="left")
        e = self.candidate(R, [.1, .2, .3], width=.04, score=.6, role="right")
        out2 = dedupe_candidates([a, d, e])
        self.assertEqual(out2["removed"], 0)
        self.assertEqual(len(out2["candidates"]), 3)
        # limit keeps the best score-ranked candidates.
        many = [self.candidate(R, [.1 + .05 * i, .2, .3], score=.9 - i * .01) for i in range(15)]
        self.assertEqual(len(dedupe_candidates(many, limit=12)["candidates"]), 12)


if __name__ == "__main__":
    unittest.main()
