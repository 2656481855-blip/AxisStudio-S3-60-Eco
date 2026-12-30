import json
import tempfile
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

import numpy as np
from graspnet_bridge import Worker, cloud


class Tests(unittest.TestCase):
    def test_deprojection_keeps_rgb_alignment_and_discards_missing_depth(self):
        rgb=np.arange(12,dtype=np.uint8).reshape(2,2,3)
        depth=np.array([[.5,0],[float('nan'),1.]],dtype=np.float32)
        xyz,colors=cloud(rgb,depth,dict(fx=2,fy=2,ppx=0,ppy=0))
        np.testing.assert_allclose(xyz,[[0,0,.5],[.5,.5,1.]])
        np.testing.assert_equal(colors,[rgb[0,0],rgb[1,1]])

    def test_candidate_outside_old_rectangle_is_kept_without_changing_planner_config(self):
        worker=Worker();original=json.dumps(worker.config,sort_keys=True)
        config=worker.candidate_config()
        rotation=np.diag([1.,-1.,-1.]) @ worker.core.R_GRASPNET_TO_TCP.T
        row=np.array([[.9,.02,.02,.01,*rotation.ravel(),.6,.8,.3,-1.]])
        candidates,counts=worker.core.adapt_graspnet_candidates(row,np.eye(4),worker.tcp,config)
        self.assertTrue(candidates);self.assertEqual(counts['rej_xy_bounds'],0)
        self.assertEqual(json.dumps(worker.config,sort_keys=True),original)

    def test_lower_platform_preserves_raw_grasp_and_backoff(self):
        worker=Worker()
        config=worker.candidate_config()
        rotation=np.diag([1.,-1.,-1.]) @ worker.core.R_GRASPNET_TO_TCP.T
        row=np.array([[.9,.02,.02,.01,*rotation.ravel(),.489,-.045,-.09,-1.]])
        adapt=worker.core.adapt_graspnet_candidates
        previous=worker.candidate_config()
        previous['table_and_workspace']['safe_grasp_z_min_m']=worker.config['table_and_workspace']['safe_grasp_z_min_m']
        _,old=adapt(row,np.eye(4),worker.tcp,previous)
        self.assertEqual(old['rej_floor_z'],1)
        candidates,counts=adapt(row,np.eye(4),worker.tcp,config)
        self.assertEqual(counts['rej_floor_z'],0)
        self.assertEqual(len(candidates),1)
        c=candidates[0]
        self.assertLess(c['tcp_grasp']['xyz_m'][2],-.08)
        self.assertAlmostEqual(c['tcp_pregrasp']['xyz_m'][2]-c['tcp_grasp']['xyz_m'][2],.1)
        json.dumps(candidates,allow_nan=False)

    def test_previous_engine_feeds_existing_pose_adapter(self):
        row=np.zeros((1,17));row[0,0:4]=[.9,.03,.02,.01]
        row[0,4:13]=np.eye(3).ravel();row[0,13:16]=[0,0,.5]
        engine=Mock();engine.infer.return_value=(row,{'network_predictions':1})
        worker=Worker(engine_factory=lambda:engine)
        camera=np.eye(4);worker.camera_frame=lambda q,override=None:camera
        worker.config['table_and_workspace'].update(table_z_avg_m=10,max_object_z_m=-10,x_min_m=1,x_max_m=2,y_min_m=1,y_max_m=2)
        tcp=np.eye(4);tcp[2,3]=.5
        accepted=dict(score=.9,width_m=.03,depth_m=.01,tcp_grasp={'matrix':tcp.tolist()})
        worker.core.adapt_graspnet_candidates=Mock(return_value=([accepted],{'accepted':1}))
        with tempfile.TemporaryDirectory() as temp:
            directory=Path(temp)
            np.save(directory/'rgb.npy',np.zeros((4,4,3),dtype=np.uint8))
            np.save(directory/'depth.npy',np.full((4,4),.5,dtype=np.float32))
            mask=np.zeros((4,4),dtype=bool);mask[:2]=True
            np.save(directory/'mask.npy',mask)
            (directory/'meta.json').write_text(json.dumps(dict(intrinsics=dict(fx=100,fy=100,ppx=2,ppy=2))))
            result=worker.infer(dict(capture_dir=temp,q_rad=[0.]*6,mask_path=str(directory/'mask.npy'),max_opening_mm=82.5))
            self.assertEqual(engine.infer.call_args.kwargs['max_width_m'],.0825)
            self.assertEqual(result['engine'],'GraspNet')
            self.assertEqual(len(result['candidates']),1)
            self.assertTrue((directory/'grasps.jpg').is_file())
            args=worker.core.adapt_graspnet_candidates.call_args.args
            self.assertEqual(args[3]['gripper_z_efg_c50']['max_width_m'],.0825)
            np.testing.assert_equal(args[0],row)
            np.testing.assert_equal(args[1],camera)
            self.assertEqual(result['candidates'][0]['tcp_grasp']['matrix'],tcp.tolist())
            self.assertEqual(result['images'],{'grasps':True})
            target,colors,scene=engine.infer.call_args.args
            self.assertEqual(len(target),8)
            self.assertEqual(len(colors),8)
            self.assertEqual(len(scene),16,'collision context must retain the whole scene')
            engine.infer.reset_mock()
            with self.assertRaisesRegex(ValueError,'先选择目标'):
                worker.infer(dict(capture_dir=temp,q_rad=[0.]*6))
            np.save(directory/'mask.npy',np.zeros((4,4),dtype=bool))
            with self.assertRaisesRegex(ValueError,'为空'):
                worker.infer(dict(capture_dir=temp,q_rad=[0.]*6,mask_path=str(directory/'mask.npy')))
            engine.infer.assert_not_called()

    def test_raw_approach_is_not_projected_vertical(self):
        worker=Worker()
        rotation=np.array([[.8,0,.6],[0,-1,0],[.6,0,-.8]])
        raw=rotation @ worker.core.R_GRASPNET_TO_TCP.T
        row=np.array([[.9,.02,.02,.01,*raw.ravel(),.35,.4,.2,-1.]])
        candidates,_=worker.core.adapt_graspnet_candidates(row,np.eye(4),worker.tcp,worker.candidate_config())
        np.testing.assert_allclose(np.array(candidates[0]['tcp_grasp']['matrix'])[:3,:3],rotation)

    def test_fused_base_cloud_is_transformed_back_to_main_camera(self):
        row=np.zeros((1,17));row[0,0:4]=[.9,.03,.02,.01]
        row[0,4:13]=np.eye(3).ravel();row[0,13:16]=[0,0,.5]
        engine=Mock();engine.infer.return_value=(row,{'network_predictions':1})
        worker=Worker(engine_factory=lambda:engine)
        base=np.eye(4);base[:3,:3]=np.array([[0,-1,0],[1,0,0],[0,0,1]],float);base[:3,3]=[.1,-.2,.3]
        worker.camera_frame=lambda q,override=None:base
        worker.config['table_and_workspace'].update(table_z_avg_m=10,max_object_z_m=-10,x_min_m=1,x_max_m=2,y_min_m=1,y_max_m=2)
        tcp=np.eye(4);tcp[2,3]=.5
        accepted=dict(score=.9,width_m=.03,depth_m=.01,tcp_grasp={'matrix':tcp.tolist()})
        with tempfile.TemporaryDirectory() as temp:
            directory=Path(temp)
            np.save(directory/'rgb.npy',np.zeros((4,4,3),dtype=np.uint8))
            np.save(directory/'depth.npy',np.full((4,4),.5,dtype=np.float32))
            mask=np.zeros((4,4),dtype=bool);mask[:2]=True
            np.save(directory/'mask.npy',mask)
            (directory/'meta.json').write_text(json.dumps(dict(intrinsics=dict(fx=100,fy=100,ppx=2,ppy=2))))
            fused=np.array([[.5,.6,.7],[.8,-.1,.2],[.3,.4,.5],[.9,.1,.2]],np.float32)
            colors=np.array([[10,20,30],[40,50,60],[70,80,90],[1,2,3]],np.uint8)
            target=np.array([True,False,True,False])
            np.savez(directory/'fused.npz',points_base=fused,colors=colors,target=target)
            with patch.object(worker.core,'adapt_graspnet_candidates',return_value=([accepted],{'accepted':1})) as adapt:
                result=worker.infer(dict(capture_dir=temp,q_rad=[0.]*6,mask_path=str(directory/'mask.npy'),
                                         multiview_path=str(directory/'fused.npz')))
            target_pts,target_cols,scene=engine.infer.call_args.args
            inv=np.linalg.inv(base)
            expected=(fused.astype(np.float64)@inv[:3,:3].T+inv[:3,3]).astype(np.float32)
            np.testing.assert_allclose(scene,expected,atol=1e-5)
            np.testing.assert_allclose(target_pts,expected[target],atol=1e-5)
            np.testing.assert_array_equal(target_cols,colors[target])
            self.assertIs(adapt.call_args.args[1],base,'the main base_from_camera is used for the single adapter pass')
            self.assertTrue(result['stats']['multiview'])
            self.assertEqual(result['candidates'][0]['tcp_grasp']['matrix'],tcp.tolist())
            self.assertEqual(result['engine'],'GraspNet')
            # A mismatched fused payload is rejected instead of silently using two points.
            np.savez(directory/'bad.npz',points_base=fused,colors=colors[:2],target=target)
            with self.assertRaisesRegex(ValueError,'颜色或目标'):
                worker.infer(dict(capture_dir=temp,q_rad=[0.]*6,mask_path=str(directory/'mask.npy'),
                                  multiview_path=str(directory/'bad.npz')))


if __name__=='__main__':unittest.main()
