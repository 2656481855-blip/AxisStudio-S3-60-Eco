"""No camera, subprocess or robot I/O: vision cancellation and program ownership."""
import tempfile
import threading
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch
import relay  # establishes the deployed AxisJog import path
from vision_service import VisionService


class VisionTests(unittest.TestCase):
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
            v.planner.call.assert_any_call('plan',timeout=180,q_rad=[0.]*6,return_q=[.005]*6,candidates=[{'id':'old-grasp'}],fixed_pose=False,tool_m=v.session.tool_m)
            self.assertEqual(v.planner.call.call_args.kwargs['tool_m'],v.session.tool_m)

    def service(self):
        v=object.__new__(VisionService)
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


if __name__=='__main__':unittest.main()
