"""No camera, subprocess or robot I/O: vision cancellation and program ownership."""
import json
import tempfile
import threading
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch
import numpy as np
import relay  # establishes the deployed AxisJog import path
from vision_service import VisionService


class VisionTests(unittest.TestCase):
    def test_robot_frame_stays_fixed_across_tool_and_camera_changes(self):
        v=self.service()
        robot=[0,2,-1,-3,.2,0]
        optical=[0,1,-2,-2,.1,0]
        v.robot_frame=dict(offsets_deg=robot)
        v.state['calibration']=dict(vision_offsets_deg=optical)
        v.session.tool_m=(.001,.002,.259)
        self.assertEqual(v._camera_args({})['vision_offsets_deg'],optical)
        self.assertEqual(v._planning_args(),dict(tool_m=v.session.tool_m,vision_offsets_deg=robot))
        v.state['calibration']={}
        v.session.tool_m=(-.008378,.013803,.231535)
        self.assertEqual(v._planning_args(),dict(tool_m=v.session.tool_m,vision_offsets_deg=robot))
        self.assertNotIn('vision_offsets_deg',v._camera_args({}))

    def test_camera_gap_uses_physical_finger_with_rotating_manual_tcp(self):
        import grasp_depth as gd
        delta=gd.finger_offset([-.008378,.013803,.231535])
        p=dict(slope=[.1,0],table=0.,xy=[0.,0.],noise=.001)
        tcp=np.diag([-1.,1.,-1.,1.])
        tcp[2,3]=.028
        self.assertFalse(gd.near_table(p,tcp))
        self.assertTrue(gd.near_table(p,tcp,delta))
        a,b={},{}
        for fit,flip in ((a,1),(b,-1)):
            r=tcp[:3,:3]@np.diag([flip,flip,1.])
            gd.check_target(p,tcp[:3,3],r,None,fit,delta)
        self.assertNotEqual(a['visual_clearance_mm'],b['visual_clearance_mm'])
        self.assertAlmostEqual(a['finger_center_mm'][2],1.035)

    def test_switch_retains_mask_and_invalidates_old_selection(self):
        v=self.service()
        v.frame=dict(capture_id='frame-a',robot_q=[0.]*6)
        v.state.update(camera=dict(connected=False),engine='GraspNet',selected=2,
                       masks=[dict(id=2,mask='frame-a/mask-2.npy')])
        v.hggd=SimpleNamespace(call=Mock(return_value=dict(candidates=[{'id':'h1'}],images={'heatmap':True})))
        with tempfile.TemporaryDirectory() as temp:
            v.data=Path(temp)
            state=v.submit('engine',{'engine':'HGGD'})['state']
            self.assertEqual(state['selected'],2)
            self.assertIsNone(state['plan'])
            self.assertFalse(v.closed_ack)
            v._action('predict',{},v.epoch)
            self.assertTrue(v.hggd.call.call_args.kwargs['mask_path'].endswith('/frame-a/mask-2.npy'))
            v._action('predict',{'candidate':'h1'},v.epoch)
            v._action('predict',{'candidate':None},v.epoch)
            self.assertIsNone(v.state['selected_candidate'])
            self.assertEqual(len(v.state['candidates']),1)
            self.assertEqual(v.hggd.call.call_count,1)
            state=v.submit('engine',{'engine':'GraspNet'})['state']
            self.assertFalse(state['images'].get('heatmap'))
            self.assertFalse(state['candidates'])

    def test_grasp_inference_requires_and_forwards_current_mask(self):
        v=self.service();v.frame=dict(capture_id='frame-a',robot_q=[0.]*6)
        v.session.max_opening_mm=82.5
        v.state.update(masks=[],selected=None)
        v.grasp=SimpleNamespace(call=Mock(return_value=dict(candidates=[],images={})))
        with tempfile.TemporaryDirectory() as temp:
            v.data=Path(temp)
            with self.assertRaisesRegex(ValueError,'先选择目标'):
                v._action('predict',{},0)
            v.grasp.call.assert_not_called()
            v.state.update(masks=[dict(id=2,mask='frame-a/mask-2.npy')],selected=2)
            v._action('predict',{},0)
            args=v.grasp.call.call_args
            self.assertEqual(args.kwargs['max_opening_mm'],82.5)
            self.assertEqual(args.args,('infer',))
            self.assertTrue(args.kwargs['mask_path'].endswith('/frame-a/mask-2.npy'))
            self.assertEqual(args.kwargs['q_rad'],[0.]*6)
            v.session.gripper_command.assert_not_called()

    def test_vision_speed_uses_same_planner_then_scales_time(self):
        with tempfile.TemporaryDirectory() as temp:
            v,_=self.planning_service(temp)
            v.session.tool_m=(0.01,-0.002,.25)
            v._action('plan',dict(candidate_id='old-grasp',phase='approach',speed_scale=.5),0)
            self.assertEqual(v.state['plan']['speed_scale'],.5)
            self.assertAlmostEqual(v.preview['nodes'][-1]['t_us']/1e6,4.,places=4)
            self.assertEqual(v.preview['nodes'][-1]['q'],[.02]*6)
            v.planner.call.assert_any_call('plan',timeout=180,q_rad=[0.]*6,return_q=[.005]*6,candidates=[{'id':'old-grasp'}],fixed_pose=False,vertical=False,tool_m=v.session.tool_m)
            self.assertEqual(v.planner.call.call_args.kwargs['tool_m'],v.session.tool_m)

    def service(self):
        v=object.__new__(VisionService)
        v.robot_frame=None  # no installed frame in the legacy worker fixtures
        v.lock=threading.RLock();v.epoch=0;v._job=None
        v.state=dict(busy=False,error='',stage='planned',plan={'id':'old'},run={'stage':'close_sent'},
                     candidates=[{'id':'old-grasp'}],selected_candidate='old-grasp')
        v.preview={'id':'old'};v.input_path='old.npz';v.executed={'phase':'approach','nodes':[{'q':[0.]*6}]};v.closed_ack=True
        v.session=SimpleNamespace(view=lambda _:dict(busy=False),gripper_command=Mock(return_value={'ok':True}))
        return v

    def test_new_inference_retires_old_grasp_and_closure(self):
        v=self.service()
        with patch('vision_service.threading.Thread.start'):
            v.submit('predict',{})
        self.assertEqual(v.state['candidates'],[])
        self.assertIsNone(v.executed);self.assertFalse(v.closed_ack)
        self.assertIsNone(v.preview)

    def test_selection_keeps_inference_candidates_until_selected(self):
        v=self.service()
        with patch('vision_service.threading.Thread.start'):
            v.submit('predict',{'candidate':'old-grasp'})
        self.assertEqual(v.state['candidates'],[{'id':'old-grasp'}])
        self.assertIsNone(v.preview)

    def test_stop_retire_executed_program_without_io(self):
        v=self.service();v.submit('stop',{})
        self.assertIsNone(v.preview);self.assertIsNone(v.executed);self.assertFalse(v.closed_ack)
        v.session.gripper_command.assert_not_called()

    def test_late_close_ack_cannot_restore_cancelled_task(self):
        v=self.service();v.closed_ack=False
        v._q=lambda:([0.]*6,{})
        v.session.gripper_command=lambda *_:v.submit('stop',{})
        with self.assertRaisesRegex(ValueError,'已取消'):
            v.close_gripper({'generation':'same'})
        self.assertFalse(v.closed_ack)
        self.assertEqual(v.state['run']['stage'],'stopped')

    def test_photo_feedback_can_be_stable_while_drives_not_ready(self):
        v=self.service()
        values=iter([dict(q=[0.]*6,t=1),dict(q=[0.00001]*6,t=2)])
        v.session.view=lambda _:dict(next(values),bench=False,age_ms=1,generation='same',busy=False,stationary=False)
        with patch('vision_service.time.sleep'):
            q,_=v._q()
        self.assertEqual(q,[0.00001]*6)
        v.session.gripper_command.assert_not_called()

    def test_path_traversal_rejected(self):
        v=self.service()
        with tempfile.TemporaryDirectory() as temp:
            v.data=Path(temp)
            with self.assertRaises(ValueError):v._file('../unrelated')

    def planning_service(self, directory):
        v=self.service();v.data=Path(directory);v.input_path=v.data/'frame'
        v.state.update(selected=None,plan=None);v.preview=None;v.cycle=None
        v.frame=dict(robot_q=[.005]*6);v._check_frame=lambda:'frame-a';v._q=lambda:([0.]*6,{})
        v._check_capture_pose=Mock();v._fresh_scene=Mock()
        segments=[]
        for i,(a,b) in enumerate(((0,.01),(.01,.02),(.02,.01),(.01,.005))):
            segments.append(dict(stage=str(i),raw_points=[dict(q=[a]*6,time_ms=0,vel=[0.]*6),dict(q=[b]*6,time_ms=1000,vel=[0.]*6)]))
        cycle=dict(ok=True,segments=segments,selected_candidate_rank=1,flip_deg=180,tilt_deg=15)
        v.planner=SimpleNamespace(call=Mock(side_effect=[cycle,dict(clear=True)]))
        return v,cycle

    def test_calibrated_paths_and_validation_share_model_not_encoder_bias(self):
        with tempfile.TemporaryDirectory() as temp:
            v,cycle=self.planning_service(temp)
            offset=[0,2,-1,-3,.2,0]
            v.state['calibration']=dict(id='j',vision_offsets_deg=offset)
            v.frame['meta']={}
            v.session.tool_m=(.001,.002,.259)
            request=dict(candidate_id='old-grasp',phase='approach')
            v.session.tool=dict(name='手动 TCP')
            ack=dict(vision_offsets_deg=offset,path_frame='encoder')
            cycle.update(ack)
            v.planner.call.side_effect=[cycle,dict(clear=True,**ack),dict(clear=True,**ack)]
            v._action('plan',request,0)
            self.assertEqual(v.state['plan']['vision_offsets_deg'],offset)
            self.assertEqual(v.state['plan']['frames'][0]['q'],[0.]*6)
            v.executed=v.preview;v.closed_ack=True;v._q=lambda:([.02]*6,{})
            v.session.tool=dict(calibration_id='different')
            v._action('plan',dict(request,phase='lift',confirm_grip=True),0)
            for call in v.planner.call.call_args_list:
                self.assertEqual(call.kwargs['vision_offsets_deg'],offset)
                self.assertEqual(call.kwargs['tool_m'],v.session.tool_m)
            v.session.tool_m=(.001,.002,.239)
            with self.assertRaisesRegex(ValueError,'标定'):v.execute(dict(plan_id=v.preview['id']))
            v.session.gripper_command.assert_not_called()
            with self.assertRaisesRegex(ValueError,'编码器'):
                v._verify_model(dict(clear=True),dict(vision_offsets_deg=offset))

    def test_depth_of_chosen_candidate_survives_approach_and_lift(self):
        with tempfile.TemporaryDirectory() as temp:
            v,cycle=self.planning_service(temp)
            profile=dict(table=-.01,slope=[.1,0],xy=[.1,.2],height=.05,noise=.001)
            matrix=[[1,0,0,.1],[0,-1,0,.2],[0,0,-1,.01],[0,0,0,1]]
            v.state['candidates'].append(dict(id='other',depth_profile=profile,tcp_grasp=dict(matrix=matrix)))
            cycle.update(selected_candidate_rank=1,flip_deg=0,tilt_deg=0,selected_candidate=dict(
                depth_fit=dict(mode='fitted',insertion_mm=30),tcp_grasp=dict(matrix=matrix)))
            v._action('plan',dict(candidate_id='other',phase='approach'),0)
            self.assertEqual([c['id'] for c in v.planner.call.call_args_list[0].kwargs['candidates']],['other'])
            self.assertEqual(v.state['selected_candidate'],'other')
            self.assertEqual(v.planner.call.call_args.kwargs['depth_profile'],profile)
            v.executed=v.preview
            v.closed_ack=True
            v._q=lambda:([.02]*6,{})
            v.planner.call.reset_mock(side_effect=True)
            v.planner.call.return_value=dict(clear=True)
            v._action('plan',dict(candidate_id='other',phase='lift',confirm_grip=True),0)
            self.assertEqual(v.planner.call.call_args.kwargs['depth_profile'],profile)
            self.assertEqual(v.state['plan']['depth_fit']['insertion_mm'],30)
            self.assertEqual(v.state['plan']['tcp_matrix'],matrix)
            v.session.gripper_command.assert_not_called()

    def test_original_prediction_is_recomputed_before_path_validation(self):
        with tempfile.TemporaryDirectory() as temp:
            v,cycle=self.planning_service(temp)
            raw=[[1,0,0,.1],[0,-1,0,.4],[0,0,-1,-.0132],[0,0,0,1]]
            profile=dict(table=-.0722,slope=[0,0],xy=[.1,.4],height=.084,noise=.00153)
            v.state['candidates'][0].update(tcp_grasp=dict(matrix=raw),depth_profile=profile,approach_m=.02)
            cycle.update(flip_deg=0,tilt_deg=0,selected_candidate=dict(tcp_grasp=dict(matrix=raw)))
            v._action('plan',dict(candidate_id='old-grasp',phase='approach'),0)
            fit=v.state['plan']['depth_fit']
            self.assertEqual(fit['mode'],'prediction')
            self.assertEqual(fit['prediction_mm'],20.)
            v.session.gripper_command.assert_not_called()

    def test_accepts_only_recomputed_depths_when_both_are_valid(self):
        for z,mode in ((.072,'fitted'),(.10,'prediction'),(.085,None)):
            with self.subTest(z=z),tempfile.TemporaryDirectory() as temp:
                v,cycle=self.planning_service(temp)
                raw=[[1,0,0,.1],[0,-1,0,.4],[0,0,-1,.10],[0,0,0,1]]
                actual=[row.copy() for row in raw]
                actual[2][3]=z
                depth=dict(table=.04,height=.08,xy=[.1,.4],slope=[0,0],noise=.001)
                v.state['candidates'][0].update(tcp_grasp=dict(matrix=raw),depth_profile=depth,approach_m=.02)
                cycle.update(flip_deg=0,tilt_deg=0,selected_candidate=dict(tcp_grasp=dict(matrix=actual)))
                request=dict(candidate_id='old-grasp',phase='approach')
                if mode:
                    v._action('plan',request,0)
                    self.assertEqual(v.state['plan']['depth_fit']['mode'],mode)
                else:
                    with self.assertRaisesRegex(ValueError,'偏离视觉抓取点'):
                        v._action('plan',request,0)
                    self.assertIsNone(v.preview)

    def test_raised_endpoint_from_stale_planner_is_not_executable(self):
        with tempfile.TemporaryDirectory() as temp:
            v,cycle=self.planning_service(temp)
            raw=[[1,0,0,.1],[0,-1,0,.2],[0,0,-1,.01],[0,0,0,1]]
            raised=[row.copy() for row in raw]
            raised[2][3]=.06
            profile=dict(table=-.01,slope=[0,0],xy=[.1,.2],height=.05,noise=.001)
            v.state['candidates'][0].update(tcp_grasp=dict(matrix=raw),depth_profile=profile)
            cycle.update(flip_deg=0,tilt_deg=0,selected_candidate=dict(tcp_grasp=dict(matrix=raised)))
            with self.assertRaisesRegex(ValueError,'偏离视觉抓取点'):
                v._action('plan',dict(candidate_id='old-grasp',phase='approach'),0)
            self.assertIsNone(v.preview)
            self.assertIsNone(v.state['plan'])
            self.assertEqual(v.planner.call.call_count,1)
            v.session.gripper_command.assert_not_called()

    def test_vertical_approach_requires_overhead_point_and_preserves_lift(self):
        for dx,dz in [(0.,.1),(.02,.1),(0.,-.1)]:
            with tempfile.TemporaryDirectory() as temp:
                v,cycle=self.planning_service(temp)
                raw=[[1,0,0,.1],[0,-.8,.6,.2],[0,-.6,-.8,.05],[0,0,0,1]]
                goal=[[1,0,0,.1],[0,-1,0,.2],[0,0,-1,.04],[0,0,0,1]]
                pre=[row.copy() for row in goal]
                pre[0][3]+=dx;pre[2][3]+=dz
                v.state['candidates'][0]['tcp_grasp']=dict(matrix=raw)
                cycle.update(vertical=True,tilt_deg=0,flip_deg=0,selected_candidate=dict(
                    tcp_grasp=dict(matrix=goal),tcp_pregrasp=dict(matrix=pre)))
                obj=dict(candidate_id='old-grasp',phase='approach',vertical=True)
                if dx or dz<0:
                    with self.assertRaises(ValueError):v._action('plan',obj,0)
                    self.assertIsNone(v.preview)
                    continue
                v._action('plan',obj,0)
                self.assertTrue(v.planner.call.call_args_list[0].kwargs['vertical'])
                self.assertTrue(v.state['plan']['vertical'])
                v.executed=v.preview;v.closed_ack=True;v._q=lambda:([.02]*6,{})
                v.planner.call.reset_mock(side_effect=True)
                v.planner.call.return_value=dict(clear=True)
                v._action('plan',dict(candidate_id='old-grasp',phase='lift',confirm_grip=True),0)
                self.assertTrue(v.state['plan']['vertical'])
                v.session.gripper_command.assert_not_called()

    def test_mismatched_orientation_or_lateral_change_never_publishes_plan(self):
        for i,j in [(2,2),(0,3)]:
            with tempfile.TemporaryDirectory() as temp:
                v,cycle=self.planning_service(temp)
                raw=[[1,0,0,.1],[0,-1,0,.2],[0,0,-1,.01],[0,0,0,1]]
                actual=[row.copy() for row in raw]
                actual[i][j]+=.02
                v.state['candidates'][0]['tcp_grasp']=dict(matrix=raw)
                cycle['selected_candidate']=dict(tcp_grasp=dict(matrix=actual))
                with self.assertRaisesRegex(ValueError,'姿态|Z 轴'):
                    v._action('plan',dict(candidate_id='old-grasp',phase='approach'),0)
                self.assertIsNone(v.preview)

    def test_tilt_and_flip_allow_only_final_axis_depth(self):
        from grasp_orientations import orientations
        raw=[[1,0,0,.55],[0,-1,0,.2],[0,0,-1,.01],[0,0,0,1]]
        rot=dict(orientations(raw))[25]
        for lateral in (0., .005):
            with tempfile.TemporaryDirectory() as temp:
                v,cycle=self.planning_service(temp)
                actual=[[-x,-y,z,raw[i][3]+.02*z+lateral*x] for i,(x,y,z) in enumerate(rot)]+[raw[-1]]
                v.state['candidates'][0]['tcp_grasp']=dict(matrix=raw)
                cycle.update(tilt_deg=25,flip_deg=180,stages=[dict(planner='cuRobo')],
                             selected_candidate=dict(tcp_grasp=dict(matrix=actual)))
                if lateral:
                    with self.assertRaisesRegex(ValueError,'Z 轴'):
                        v._action('plan',dict(candidate_id='old-grasp',phase='approach'),0)
                    self.assertIsNone(v.preview)
                else:
                    v._action('plan',dict(candidate_id='old-grasp',phase='approach'),0)
                    self.assertEqual(v.state['plan']['planner'],'cuRobo')
                    self.assertEqual(v.state['plan']['tcp_matrix'],actual)
                    self.assertEqual(v.state['candidates'][0]['tcp_grasp']['matrix'],raw)

    def test_original_four_stages_plan_without_graspnet_filter(self):
        with tempfile.TemporaryDirectory() as temp:
            v,cycle=self.planning_service(temp)
            v._action('plan',dict(candidate_id='old-grasp',phase='approach'),0)
            self.assertEqual([x.args[0] for x in v.planner.call.call_args_list],['plan','validate_nodes'])
            self.assertAlmostEqual(v.preview['nodes'][-1]['q'][0],.02)
            self.assertEqual(v.state['plan']['symmetry']['rotation_deg'],180)
            self.assertEqual(v.cycle['segments'],cycle['segments'])
            v.session.gripper_command.assert_not_called()

    def test_lift_uses_saved_reverse_and_return_without_new_ik(self):
        with tempfile.TemporaryDirectory() as temp:
            v,_=self.planning_service(temp)
            v._action('plan',dict(candidate_id='old-grasp',phase='approach'),0)
            v.executed=v.preview;v._q=lambda:([.02]*6,{})
            v.planner.call.reset_mock(side_effect=True);v.planner.call.return_value=dict(clear=True)
            v._action('plan',dict(candidate_id='old-grasp',phase='lift',confirm_grip=True),0)
            self.assertEqual([x.args[0] for x in v.planner.call.call_args_list],['validate_nodes'])
            self.assertAlmostEqual(v.preview['nodes'][-1]['q'][0],.005)
            v.session.gripper_command.assert_not_called()

    def test_cancelled_planning_cannot_publish_old_result(self):
        with tempfile.TemporaryDirectory() as temp:
            v,cycle=self.planning_service(temp)
            def cancelled(*args,**kwargs):
                v.submit('stop',{});return cycle
            v.planner.call.side_effect=cancelled
            with self.assertRaisesRegex(ValueError,'已取消'):
                v._action('plan',dict(candidate_id='old-grasp',phase='approach'),0)
            self.assertEqual(v.planner.call.call_count,1)
            self.assertIsNone(v.preview);v.session.gripper_command.assert_not_called()

    def test_moveit_collision_failure_never_becomes_executable(self):
        with tempfile.TemporaryDirectory() as temp:
            v,cycle=self.planning_service(temp)
            v.planner.call.side_effect=[cycle,dict(clear=False,message='MoveIt collision')]
            with self.assertRaisesRegex(ValueError,'MoveIt collision'):
                v._action('plan',dict(candidate_id='old-grasp',phase='approach'),0)
            self.assertIsNone(v.preview);self.assertIsNone(v.state['plan'])
            v.session.gripper_command.assert_not_called()

    def test_cloud_uses_capture_joints_for_base_transform(self):
        v=self.service();v.frame=dict(robot_q=[.1]*6);v.state['selected']=1
        v._check_frame=lambda:'capture-a'
        v.camera=SimpleNamespace(call=Mock(return_value=dict(xyz=[[.1,.2,.5]],rgb=[[10,20,30]],target=[True])))
        matrix=[[1,0,0,.1],[0,1,0,.2],[0,0,1,.3],[0,0,0,1]]
        v.grasp=SimpleNamespace(call=Mock(return_value=dict(base_from_camera=matrix)))
        v._load_cloud()
        v.grasp.call.assert_called_once_with('camera_frame',q_rad=[.1]*6,calibration={'confirmed':True})
        self.assertEqual(v.cloud_data['base_from_camera'],matrix)
        self.assertEqual(v.cloud_data['points'],[[.1,.2,.5]],'original camera coordinates must remain unchanged')
        self.assertEqual(v.cloud_data['target'],[True])
        v.frame=dict(robot_q=None);v.grasp.call.reset_mock();v._load_cloud()
        v.grasp.call.assert_not_called()
        self.assertNotIn('base_from_camera',v.cloud_data)
        self.assertIn('没有配对',v.cloud_data['base_frame_error'])


class MultiviewServiceTests(unittest.TestCase):
    """Two synthetic camera poses through the real service state machine (no subprocess)."""

    def setUp(self):
        from test_multiview import Renderer, rotation_y
        self.tmp=tempfile.TemporaryDirectory(); self.addCleanup(self.tmp.cleanup)
        root=Path(self.tmp.name); self.data=root/'session'; self.data.mkdir()
        self.scene=Renderer()
        self.main_pose=np.eye(4)
        self.left_pose=np.eye(4); self.left_pose[:3,:3]=rotation_y(.22); self.left_pose[:3,3]=[-.055,.004,-.012]
        self.q_main=[.1]*6; self.q_left=[.2]*6
        self.q_current=self.q_main
        self.frames={'main':self.scene.render(self.main_pose),'left':self.scene.render(self.left_pose)}
        self.meta={}
        for role,cid in (('main','cap-main'),('left','cap-left')):
            f=self.frames[role]; d=self.data/cid; d.mkdir()
            np.save(d/'rgb.npy',f['rgb'],allow_pickle=False)
            np.save(d/'depth.npy',f['depth'],allow_pickle=False)
            meta=dict(serial='serial-x',frame_id=1 if role=='main' else 2,time_unix_s=100. if role=='main' else 105.,
                      color_timestamp_ms=1000. if role=='main' else 1050.,resolution=[self.scene.W,self.scene.H],
                      intrinsics=f['intrinsics'],depth_units='m',capture_requested_monotonic_s=1.,received_monotonic_s=1.01)
            (d/'meta.json').write_text(json.dumps(meta),encoding='utf8')
            (d/'rgb.jpg').write_bytes(b'\xff\xd8fake')
            self.meta[role]=meta
        self.capture_queue=[]
        self.prompt_calls=[]
        self.v=self.make_service(root)

    def make_service(self,root):
        v=object.__new__(VisionService)
        v.robot_frame=None
        v.lock=threading.RLock(); v.epoch=0; v._job=None
        v.state=dict(stage='camera',busy=False,error='',message='',camera={'connected':True},frame=None,masks=[],
                     selected=None,candidates=[],selected_candidate=None,plan=None,run={'stage':'idle'},
                     engine='GraspNet',images={'grasps':False},
                     calibration={'confirmed':True,'name':'1','camera_serial':'serial-x',
                                  'resolution':[self.scene.W,self.scene.H],'link6_from_camera':np.eye(4).tolist()})
        v.frame=None; v.input_path=None; v.cloud_data={}; v.preview=None; v.executed=None; v.closed_ack=False; v.cycle=None
        v.data=self.data
        v.views={}; v.active_role='main'; v.group_id=None; v.group_dir=None
        v.group_root=root/'groups'; v.cloud_views={}; v.fused_summary={}
        v.session=SimpleNamespace(view=lambda _:dict(busy=False),tool_m=(0.0,0.0,0.24))
        v.camera=SimpleNamespace(call=Mock(side_effect=self.camera_call),proc=SimpleNamespace(poll=lambda:None))
        v.grasp=SimpleNamespace(call=Mock(return_value=dict(candidates=[],rejected={},stats={},images={'grasps':True},source_commit='x',message='ok')))
        v.hggd=SimpleNamespace(call=Mock(return_value=dict(candidates=[],rejected={},stats={},images={'heatmap':True},source_commit='x',message='ok')))
        import itertools
        stamps=itertools.count(1)
        v._q=lambda:(self.q_current,dict(t=next(stamps),generation='same',source='recorded'))
        v._camera_pose=lambda q:(self.main_pose.tolist() if q==self.q_main else self.left_pose.tolist() if q==self.q_left else None, '')
        return v

    def capture_result(self,role):
        cid='cap-main' if role=='main' else 'cap-left'
        return dict(capture_id=cid,frame_id=self.meta[role]['frame_id'],rgb=cid+'/rgb.npy',depth=cid+'/depth.npy',
                    image=cid+'/rgb.jpg',meta_path=cid+'/meta.json',meta=self.meta[role],targets=[])

    def mask_result(self,cid,role,tid=1,source='automatic'):
        frame=self.frames[role]; path=self.data/cid/('mask-%d.npy'%tid)
        np.save(path,frame['mask'],allow_pickle=False)
        ys,xs=np.nonzero(frame['mask']); box=[int(xs.min()),int(ys.min()),int(xs.max())+1,int(ys.max())+1]
        target=dict(id=tid,mask=cid+'/mask-%d.npy'%tid,score=.91,source=source,area_px=int(frame['mask'].sum()),
                    bbox_xyxy=box,depth_median_m=.28)
        targets=[target,dict(target,id=2,mask=cid+'/mask-2.npy',area_px=10,bbox_xyxy=box)] if source=='select' else [target]
        return dict(capture_id=cid,frame_id=self.meta[role]['frame_id'],targets=targets,selected=tid,target=target,mask=target['mask'],overlay=None)

    def camera_call(self,cmd,**kw):
        if cmd=='capture':
            role=self.capture_queue.pop(0)
            return self.capture_result(role)
        if cmd=='segment_auto':
            cid=kw['capture_id']; role='main' if cid=='cap-main' else 'left'
            return self.mask_result(cid,role,1,'automatic')
        if cmd=='prompt':
            self.prompt_calls.append(kw)
            if kw.get('capture_id')!='cap-left': raise AssertionError('side prompt expected')
            if kw.get('target_id') is not None: raise AssertionError('side SAM prompt must start fresh')
            return self.mask_result('cap-left','left',1,'prompt')
        if cmd=='select':
            cid=kw['capture_id']; role='main' if cid=='cap-main' else 'left'
            result=self.mask_result(cid,role,1,'select'); tid=kw.get('target_id')
            if tid==2:
                result=self.mask_result(cid,role,1,'automatic')
                f=self.frames[role]; np.save(self.data/cid/'mask-2.npy',f['mask'],allow_pickle=False)
                target=dict(id=2,mask=cid+'/mask-2.npy',score=.8,source='automatic',area_px=int(f['mask'].sum()),
                            bbox_xyxy=[0,0,1,1],depth_median_m=.28)
                result['targets']=[result['targets'][0],target]; result['selected']=2; result['target']=target; result['mask']=target['mask']
            return result
        raise AssertionError('unexpected camera command '+cmd)

    def start_dual(self):
        v=self.v
        r=v.submit('mode',{'mode':'dual'})
        self.assertEqual(r['state']['multiview']['mode'],'dual')
        self.assertEqual(v.state['multiview']['expected_roles'],['main','left'])
        self.capture_queue=['main']
        v._action('capture',{},v.epoch)
        self.assertEqual(v.state['frame']['id'],'cap-main')
        self.assertEqual(v.state['multiview']['views'][0]['status'],'captured')
        v._action('segment',{'frame_id':'cap-main','points':[]},v.epoch)
        self.assertEqual(v.state['selected'],1)
        self.assertEqual(v.state['multiview']['views'][0]['status'],'ready')
        self.assertTrue(v.state['multiview']['fused_ok'])
        return v

    def capture_left(self):
        v=self.v; self.q_current=self.q_left; self.capture_queue=['left']
        epoch=v.epoch
        v._action('capture_side',{'role':'left'},epoch)
        return v

    def test_auto_side_requires_expected_pose_and_new_view(self):
        v=self.start_dual()
        with self.assertRaisesRegex(ValueError,'未到达'):
            v._action('capture_side',dict(role='left',_expected_q=self.q_left),v.epoch)
        self.capture_left()
        v.state['multiview']['mode']='triple'
        v._mv_sync()
        self.capture_queue=['left']
        with self.assertRaisesRegex(ValueError,'重复'):
            v._action('capture_side',dict(role='right'),v.epoch)
        self.assertNotIn('right',v.views)
        self.assertEqual(len(self.prompt_calls),1)
        self.assertFalse(v._mv_sync()['complete'])
        with self.assertRaisesRegex(ValueError,'失效'):
            v.submit('capture_side',dict(role='right',plan_id='stale'))

    def test_view_limit_rechecked_before_upload_against_fresh_start(self):
        v=self.start_dual()
        end=self.q_main.copy()
        end[4]+=np.pi/2
        v.planner=SimpleNamespace(call=Mock(return_value=dict(ok=True,duration=10.,angle_deg=15.,
            nodes=[dict(q=self.q_main,v=[0.]*6,t_us=0),dict(q=end,v=[0.]*6,t_us=10000000)])))
        plan=v.plan_view(dict(speed_scale=1.))['view_plan']
        self.assertIn('15°',plan['label'])
        v.session.plan_program_nodes=Mock()
        self.q_current=self.q_main.copy()
        self.q_current[4]-=.00005
        with self.assertRaisesRegex(ValueError,'J5 .*90°'):
            v.execute_view(dict(plan_id=plan['id'],generation='g'))
        v.session.plan_program_nodes.assert_not_called()
        self.q_current=self.q_main
        end[4]+=.001
        with self.assertRaisesRegex(ValueError,'J5 .*90°'):
            v.plan_view(dict(speed_scale=1.))
        self.assertIsNone(v.view_preview)

    def test_view_plan_keeps_main_target_and_binds_uploaded_goal(self):
        v=self.start_dual()
        v.state['multiview']['mode']='triple'
        v._mv_sync()
        v.planner=SimpleNamespace(call=Mock(return_value=dict(ok=True,duration=3.,
            nodes=[dict(q=self.q_main,t_us=0,v=[0.]*6),dict(q=self.q_left,t_us=3000000,v=[0.]*6)])))
        v.planner.call.return_value.update(adaptive=True,physical_side='right',angle_deg=35.,
                                           diagonal_deg=-35.,separation_deg=35.)
        plan=v.plan_view(dict(speed_scale=1.))['view_plan']
        self.assertIn('右侧',plan['label'])
        first=v.planner.call.call_args.kwargs
        self.assertEqual(first['role'],'left')
        self.assertEqual(first['main_camera'],self.main_pose.tolist())
        with self.assertRaisesRegex(ValueError,'失效'):
            v.submit('capture_side',dict(role='left',plan_id=plan['id']))
        v.session.plan_program_nodes=Mock(return_value=dict(plan='test'))
        self.assertEqual(v.execute_view(dict(plan_id=plan['id'],generation='g'))['target'],self.q_left)
        with self.assertRaisesRegex(ValueError,'失效'):
            v.submit('capture_side',dict(role='right',plan_id=plan['id']))
        self.q_current=self.q_left
        self.capture_queue=['left']
        v.submit('capture_side',dict(role='left',plan_id=plan['id']))
        import time
        for _ in range(500):
            if not v.state['busy']:break
            time.sleep(.01)
        self.assertFalse(v.state['busy'])
        self.assertFalse(v.state['error'])
        self.assertIsNone(v.view_preview)
        v.plan_view(dict(speed_scale=1.))
        second=v.planner.call.call_args.kwargs
        self.assertEqual(second['role'],'right')
        self.assertTrue(second['adaptive'])
        self.assertEqual(second['mode'],'triple')
        self.assertEqual(v._mv_sync()['views'][1]['observation']['side'],'right')
        manifest=json.loads((v.group_dir/'group.json').read_text(encoding='utf8'))
        self.assertEqual(manifest['views']['left']['label'],plan['label'])
        self.assertEqual(second['target_xyz_m'],first['target_xyz_m'])
        self.assertEqual(second['other_cameras']['left'],self.left_pose.tolist())

    def test_side_photo_uses_its_own_camera_identity(self):
        v=self.start_dual()
        self.meta['left']['serial']='camera-changed'
        with self.assertRaisesRegex(ValueError,'相机序列号'):
            self.capture_left()
        self.assertEqual(v.frame['capture_id'],'cap-main')
        self.assertFalse(self.prompt_calls)

    def test_capture_side_fuses_keeps_main_and_persists_group(self):
        v=self.start_dual()
        self.capture_left()
        self.assertEqual(v.state['frame']['id'],'cap-main','main capture must stay active and unmodified')
        self.assertEqual(v.views['main']['capture']['capture_id'],'cap-main')
        self.assertEqual(v.views['left']['selected'],1)
        self.assertTrue(v.state['multiview']['complete'])
        self.assertTrue(v.state['multiview']['fused_ok'])
        cd=v.cloud_data
        self.assertTrue(cd['multiview']); self.assertEqual(cd['views_used'],['main','left'])
        self.assertGreater(len(cd['points']),300); self.assertEqual(len(cd['target']),len(cd['points']))
        self.assertGreater(cd['overlap_points'],0)
        self.assertEqual(cd['capture_id'],'cap-main'); self.assertEqual(cd['group_id'],v.group_id)
        self.assertEqual(len(self.prompt_calls),1)
        prompt=self.prompt_calls[0]
        self.assertGreaterEqual(len(prompt['points']),1); self.assertLessEqual(len(prompt['points']),10)
        self.assertTrue(all(p['label']==1 and isinstance(p['x'],int) and isinstance(p['y'],int) for p in prompt['points']))
        for p in prompt['points']: self.assertTrue(self.frames['left']['mask'][p['y'],p['x']])
        # group manifest and artifacts are self-describing and keep every view's pose/q
        gd=v.group_dir; self.assertTrue((gd/'group.json').is_file()); self.assertTrue((gd/'fused.npz').is_file())
        manifest=json.loads((gd/'group.json').read_text(encoding='utf8'))
        self.assertEqual(manifest['mode'],'dual'); self.assertEqual(set(manifest['views']),{'main','left'})
        self.assertEqual(manifest['views']['left']['robot_q'],self.q_left)
        self.assertEqual(manifest['views']['main']['robot_q'],self.q_main)
        np.testing.assert_allclose(manifest['views']['left']['base_from_camera'],self.left_pose.tolist())
        self.assertTrue((gd/'left'/'mask.npy').is_file()); self.assertTrue((gd/'left'/'rgb.npy').is_file())
        self.assertTrue((gd/'left'/'depth.npy').is_file())
        self.assertEqual(manifest['target_voxel_size_m'],.001)
        self.assertEqual(manifest['voxel_size_m'],.003)
        with np.load(gd/'fused.npz') as fused:
            self.assertAlmostEqual(fused['target_voxel_size_m'],.001)
            self.assertAlmostEqual(fused['voxel_size_m'],.003)
            self.assertEqual(fused['points_base'].shape[1],3); self.assertEqual(fused['colors'].dtype,np.uint8)
            self.assertEqual(fused['target'].dtype,bool)
        # per-view display clouds and view switching
        left_cloud=v.cloud('left'); self.assertTrue(left_cloud['multiview']); self.assertEqual(left_cloud['view'],'left')
        self.assertGreater(len(left_cloud['points']),100)
        with self.assertRaisesRegex(ValueError,'不可用'): v.cloud('right')
        v.submit('view',{'role':'left'})
        self.assertEqual(v.active_role,'left'); self.assertEqual(v.state['frame']['id'],'cap-left')
        self.assertEqual(str(v.state['selected']),'1')
        with self.assertRaisesRegex(ValueError,'切回主视角'): v._action('predict',{},v.epoch)
        v.submit('view',{'role':'main'})
        self.assertEqual(v.active_role,'main'); self.assertEqual(v.state['frame']['id'],'cap-main')
        # multi-view HGGD receives both views in one request
        v.session.max_opening_mm=88.5
        v.state['engine']='HGGD'
        v._action('predict',{},v.epoch)
        hkw=v.hggd.call.call_args.kwargs
        self.assertEqual(hkw['max_opening_mm'],88.5)
        self.assertEqual([item['role'] for item in hkw['views']],['main','left'])
        self.assertEqual(hkw['views'][1]['registered_camera'],manifest['views']['left']['registered_camera'])
        self.assertEqual(manifest['views']['left']['registration']['method'],'handeye')
        self.assertTrue(hkw['views'][0]['capture_dir'].endswith('/cap-main'))
        self.assertTrue(hkw['views'][1]['capture_dir'].endswith('/cap-left'))
        self.assertEqual(hkw['views'][1]['q_rad'],self.q_left)
        self.assertTrue(hkw['views'][1]['mask_path'].endswith('/mask-1.npy'))
        self.assertIn('link6_from_camera',hkw)
        self.assertTrue(v.state['diagnostics']['multiview_used'])
        # fused GraspNet receives the fused base cloud path plus the main view adapter inputs
        v.state['engine']='GraspNet'
        v._action('predict',{},v.epoch)
        gkw=v.grasp.call.call_args.kwargs
        self.assertEqual(gkw['max_opening_mm'],88.5)
        self.assertTrue(gkw['multiview_path'].endswith('/fused.npz'))
        self.assertTrue(gkw['mask_path'].endswith('/cap-main/mask-1.npy'))
        self.assertEqual(gkw['q_rad'],self.q_main)

    def test_main_target_change_retires_side_results(self):
        v=self.start_dual(); self.capture_left()
        self.assertTrue(v.state['multiview']['complete'])
        v._action('select',{'target_id':2},v.epoch)
        self.assertEqual(str(v.state['selected']),'2')
        self.assertEqual(set(v.views),{'main'})
        left=v.state['multiview']['views'][1]
        self.assertEqual(left['status'],'pending'); self.assertFalse(v.state['multiview']['complete'])
        self.assertEqual(v.cloud_data['views_used'],['main'])
        self.assertNotIn('left',v.cloud_views)
        self.assertTrue((v.group_dir/'fused.npz').exists(),'main-only re-fusion should still be stored')

    def test_missing_side_pose_keeps_main_and_reports_failure(self):
        v=self.start_dual()
        v._camera_pose=lambda q:(None,'模拟缺少实测位姿')
        v.state['multiview']['last_side_error']=''
        self.capture_left()
        self.assertEqual(v.views['left']['status'],'failed')
        self.assertEqual(v.state['multiview']['views'][1]['status'],'failed')
        self.assertFalse(v.state['multiview']['complete'])
        self.assertIn('补拍未成功',v.state['message'])
        self.assertEqual(v.state['frame']['id'],'cap-main')
        self.assertEqual(v.state['selected'],1)
        self.assertEqual(v.cloud_data['views_used'],['main'])
        self.assertIn('模拟缺少实测位姿',v.views['left']['error'])

    def test_stop_while_side_capture_in_flight_publishes_nothing(self):
        v=self.start_dual()
        self.q_current=self.q_left; self.capture_queue=['left']
        original=v.camera.call
        triggered=[False]
        def stopping(cmd,**kw):
            if cmd=='capture' and not triggered[0]:
                triggered[0]=True; v.submit('stop',{})
                return self.capture_result('left')
            return original(cmd,**kw)
        v.camera.call=Mock(side_effect=stopping)
        epoch=v.epoch
        with self.assertRaisesRegex(ValueError,'已取消'):
            v._action('capture_side',{'role':'left'},epoch)
        self.assertNotIn('left',v.views)
        self.assertEqual(v.state['stage'],'stopped')
        self.assertEqual(len(self.prompt_calls),0,'no SAM call may follow a stop')
        self.assertEqual(v.state['selected'],1)


if __name__=='__main__':unittest.main()
