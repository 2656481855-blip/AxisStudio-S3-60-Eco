"""Reference parity checks, no camera/GPU/network/robot I/O."""
import json
from pathlib import Path
import tempfile
import unittest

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
            result=worker.dispatch(dict(cmd='infer',snapshot=str(path)))
            self.assertEqual(result['rejected'],counts)
            for key,value in expected[0].items():self.assertEqual(result['candidates'][0][key],value)
            self.assertEqual(result['candidates'][0]['width_m'],expected[0]['width_m'])
            self.assertGreater(result['candidates'][0]['width_m'],.046)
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


if __name__=='__main__':unittest.main()
