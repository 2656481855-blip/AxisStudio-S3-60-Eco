"""Reference parity checks, no camera/GPU/network/robot I/O."""
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import numpy as np

from hggd_worker import Worker, upstream_engine, infer_target


class HggdTests(unittest.TestCase):
    def test_masked_heat_in_vga_coordinates(self):
        rgb=np.zeros((480,640,3),np.uint8)
        depth=np.ones((480,640))
        mask=np.zeros_like(depth,bool)
        mask[80:100,430:450]=True
        class Engine:
            def anchor_output_process(self):
                return np.ones((640,360)),42
            def infer_rgbd(self,color,z,k):
                self.inputs=(color,z)
                self.result=self.anchor_output_process()
                return [],np.full((360,640,3),127,np.uint8),None,1
        engine=Engine()
        _,heat,_,_=infer_target(engine,rgb,depth,[],mask)
        self.assertIs(engine.inputs[0],rgb)
        self.assertIs(engine.inputs[1],depth)
        np.testing.assert_array_equal(engine.result[0],mask[60:420].T)
        self.assertEqual(engine.result[1],42)
        self.assertEqual(heat.shape,rgb.shape)
        self.assertTrue((heat[90,440]==127).all())
        self.assertFalse(heat[30,440].any())
        self.assertTrue(engine.anchor_output_process()[0].all())
        with self.assertRaises(ValueError):infer_target(engine,rgb,depth,[],mask.T)

    def test_extracts_original_engine_without_ros_imports(self):
        engine=upstream_engine()
        self.assertEqual(engine.__name__, 'HGGDEngine')
        self.assertTrue(hasattr(engine, 'infer_rgbd'))

    def test_rgbd_passthrough_and_exact_upstream_filter_output(self):
        state=json.loads((Path(__file__).resolve().parents[1]/'tests/grasp_fixture.json').read_text(encoding='utf-8-sig'))
        raw=np.array([state['candidates'][0]['raw_grasp']])
        received=[]
        class Engine:
            def __init__(self, source, checkpoint, args):
                self.args=args
            def infer_rgbd(self, rgb, depth, intrinsics):
                received.append((rgb.copy(),depth.copy(),intrinsics,self.args))
                image=np.zeros((360,640,3),np.uint8)
                return raw,image,image,3
        worker=Worker(engine_factory=Engine)
        q=state['frame']['robot_q']
        expected,counts=worker.core.adapt_graspnet_candidates(raw,worker.camera_frame(q),worker.tcp,worker.config)
        self.assertTrue(expected)
        with tempfile.TemporaryDirectory() as temp:
            path=Path(temp)/'input.npz'
            rgb=np.full((480,640,3),37,np.uint8);depth=np.full((480,640),.4,np.float32)
            # Empty mask deliberately proves the original full-image HGGD input is retained.
            np.savez(path,rgb=rgb,depth_m=depth,mask=np.zeros_like(depth,dtype=bool),
                     intrinsics=[608.,607.,323.,244.],q_rad=q)
            result=worker.dispatch(dict(cmd='infer',snapshot=str(path),max_opening_mm=100))
            self.assertEqual(result['rejected'],counts)
            for key,value in expected[0].items():self.assertEqual(result['candidates'][0][key],value)
            self.assertEqual(result['candidates'][0]['width_m'],expected[0]['width_m'])
            self.assertGreater(result['candidates'][0]['width_m'],.046)
            for params in ({'max_opening_mm':46},{}):
                narrow=worker.dispatch(dict(cmd='infer',snapshot=str(path),**params))
                self.assertFalse(narrow['candidates'])
                self.assertEqual(narrow['rejected']['rej_width'],1)
            self.assertTrue((Path(temp)/'heatmap.jpg').is_file())
            np.testing.assert_array_equal(received[0][0],rgb)
            np.testing.assert_array_equal(received[0][1],depth)
            self.assertEqual(received[0][3].top_k,25)

    def test_no_execution_or_fallback_joint_api(self):
        worker=Worker()
        for command in ('execute','close','enable','solve'):
            with self.assertRaises(ValueError):worker.dispatch(dict(cmd=command))
        for q in (None,[0]*5,[0,0,0,0,0,float('nan')]):
            with self.assertRaises(ValueError):worker.dispatch(dict(cmd='camera_frame',q_rad=q))

    def test_multiview_inference_runs_every_view_and_merges_in_base(self):
        class Engine:
            def __init__(self, source, checkpoint, args):
                self.args = args
                self.calls = []
            def anchor_output_process(self, *args, **kwargs):
                return np.ones((640, 360), np.float32), 0
            def infer_rgbd(self, rgb, depth, intrinsics):
                self.anchor_output_process()
                self.calls.append((intrinsics, float(depth.mean())))
                return [], np.zeros((360, 640, 3), np.uint8), None, 1
        worker = Worker(engine_factory=Engine)
        q_main = [0.0] * 6; q_left = [0.1] * 6
        base_main = worker.camera_frame(q_main); base_left = worker.camera_frame(q_left)
        R = np.diag([1.0, -1.0, -1.0])
        def matrix(rot, t):
            M = np.eye(4); M[:3, :3] = rot; M[:3, 3] = t; return M.tolist()
        main_matrix = matrix(R, [.30, .10, .05])
        sym_matrix = matrix(R @ np.diag([-1.0, -1.0, 1.0]), [.30, .10, .05])
        other_matrix = matrix(R, [.36, .10, .05])
        def adapt(rows, base_camera, tcp, cfg):
            if np.allclose(base_camera, base_main):
                return [dict(score=.9, width_m=.03, depth_m=.01, tcp_grasp=dict(matrix=main_matrix, xyz_m=[.30,.10,.05]))], dict(input=1, accepted=1)
            return [dict(score=.8, width_m=.03, depth_m=.01, tcp_grasp=dict(matrix=sym_matrix, xyz_m=[.30,.10,.05])),
                    dict(score=.7, width_m=.03, depth_m=.01, tcp_grasp=dict(matrix=other_matrix, xyz_m=[.36,.10,.05]))], dict(input=2, accepted=2)
        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp); views = []
            for role, cid, q in (('main', 'frame-main', q_main), ('left', 'frame-left', q_left)):
                d = root / cid; d.mkdir()
                np.save(d / 'rgb.npy', np.full((480, 640, 3), 80 if role == 'main' else 120, np.uint8))
                np.save(d / 'depth.npy', np.full((480, 640), .3, np.float32))
                mask = np.zeros((480, 640), bool); mask[150:300, 200:400] = True
                np.save(d / 'mask.npy', mask)
                (d / 'meta.json').write_text(json.dumps(dict(intrinsics=dict(fx=600, fy=600, ppx=320, ppy=240))), encoding='utf8')
                views.append(dict(role=role, capture_id=cid, capture_dir=str(d), mask_path=str(d / 'mask.npy'), q_rad=q))
            corrected = base_left.copy()
            corrected[0,3] += .012
            views[1]['registered_camera'] = corrected.tolist()
            with patch.object(worker.core, 'adapt_graspnet_candidates', side_effect=adapt) as adapt_mock, \
                 patch('grasp_depth.annotate'):
                result = worker.dispatch(dict(cmd='infer', views=views))
            self.assertEqual(adapt_mock.call_count, 2)
            np.testing.assert_allclose(adapt_mock.call_args_list[0].args[1], base_main)
            np.testing.assert_allclose(adapt_mock.call_args_list[1].args[1], corrected)
            self.assertTrue(result['multiview']); self.assertEqual(result['engine'], 'HGGD')
            self.assertEqual(result['stats']['merged_removed'], 1)
            self.assertEqual(len(result['stats']['views']), 2)
            self.assertEqual(result['images'], {'heatmap': True, 'rectangles': False})
            self.assertTrue((root / 'frame-main' / 'heatmap.jpg').is_file())
            self.assertTrue((root / 'frame-left' / 'heatmap.jpg').is_file())
            self.assertEqual(result['rejected']['accepted'], 3)
            self.assertEqual([c['score'] for c in result['candidates']], [.9, .7])
            best, other = result['candidates']
            self.assertEqual(best['sources'], ['main', 'left'])
            self.assertTrue(best.get('symmetric_duplicate'))
            self.assertEqual(other['view_role'], 'left')
            # camera_grasp is always relative to the MAIN camera, including the side-view candidate.
            expected_cam = np.linalg.inv(base_main) @ np.array(other_matrix)
            rotation = expected_cam[:3, :3] @ worker.core.R_GRASPNET_TO_TCP.T
            center = expected_cam[:3, 3] - expected_cam[:3, 2] * (.01 + worker.config['gripper_z_efg_c50'].get('approach_depth_offset_m', 0))
            np.testing.assert_allclose(other['camera_grasp']['rotation'], rotation, atol=1e-10)
            np.testing.assert_allclose(other['camera_grasp']['translation_m'], center, atol=1e-10)
            self.assertEqual(len(worker.engine.calls), 2)
            self.assertEqual({tuple(c[0]) for c in worker.engine.calls}, {(600, 600, 320, 240)})
            # a multi-view request without a measured pose for a view is rejected before inference
            bad = [dict(views[0]), dict(views[1], q_rad=None)]
            with self.assertRaises(ValueError): worker.dispatch(dict(cmd='infer', views=bad))


if __name__=='__main__':unittest.main()
