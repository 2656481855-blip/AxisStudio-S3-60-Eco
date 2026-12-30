"""Synthetic eye-in-hand regression, no camera, GPU, network or motion."""
from pathlib import Path
import tempfile
import time
import unittest
import numpy as np
import cv2 as cv
from scipy.spatial.transform import Rotation
from camera_calibration import BOARD, Library, detect, flange, solve, solve_joint

DEFAULT=dict(camera_serial='mock',mode='eye_in_hand',confirmed=True)

def transform(r,t):
    out=np.eye(4)
    out[:3,:3]=Rotation.from_euler('xyz',r,degrees=True).as_matrix()
    out[:3,3]=t
    return out

X=transform([2,-4,80],[-.04,-.02,.17])
K=np.array([[620.,0,320],[0,620.,240],[0,0,1.]])
q0=np.deg2rad([90,53,-20,-39,87,84])
Y=flange(q0.tolist())@X@transform([0,0,0],[-.05,-.07,.47])

def fixture(i):
    q=q0.copy()
    q[3:]+=np.deg2rad([(0,0,0),(5,0,0),(0,-6,0),(-5,3,10),(3,6,3),
                         (2,-4,12),(-4,0,-10),(-1,4,-15),(6,4,-5),(-5,-6,7)][i%10])
    B=np.linalg.inv(flange(q.tolist())@X)@Y
    pattern=cv.aruco.CharucoBoard((5,7),.02,.015,cv.aruco.getPredefinedDictionary(cv.aruco.DICT_5X5_1000))
    image=pattern.generateImage((500,700))
    H=K@B[:3,[0,1,3]]@np.diag([.0002,.0002,1.])
    gray=cv.warpPerspective(image,H,(640,480),borderValue=255)
    meta=dict(serial='mock',time_unix_s=time.time(),resolution=[640,480],frame_id=i,
        intrinsics=dict(fx=620.,fy=620.,ppx=320.,ppy=240.,coeffs=[0.]*5))
    return cv.cvtColor(gray,cv.COLOR_GRAY2RGB),meta,q.tolist()


class CalibrationTests(unittest.TestCase):
    def test_joint_fit_switch_and_restore(self):
        rng=np.random.default_rng(42)
        bias=np.array([0.,3.2,-1.7,-5.,-.4,0.])
        template=detect(*fixture(0),BOARD)
        samples=[]
        for i in range(24):
            q=q0+rng.normal(size=6)*.08
            B=np.linalg.inv(flange(q+np.deg2rad(bias))@X)@Y
            uv=cv.projectPoints(np.array(template['object_points']),B[:3,:3].copy(),
                                B[:3,3].copy(),K,None)[0].reshape(-1,2)
            samples.append(dict(template,id=str(i),q_rad=q.tolist(),base_from_link6=flange(q).tolist(),
                                camera_from_board=B.tolist(),corners=uv.tolist()))
        with tempfile.TemporaryDirectory() as folder:
            lib=Library(folder,DEFAULT)
            lib.data['samples']=samples
            def change(op,**params):
                return lib.change(dict(op=op,revision=lib.data['revision'],**params),{},None)
            change('solve')
            prev=change('save',name='standard')['profiles'][-1]
            change('apply',id=prev['id'])
            result=change('solve_joint')['result']
            np.testing.assert_allclose(result['vision_offsets_deg'],bias,atol=.001)
            np.testing.assert_allclose(result['link6_from_camera'],X,atol=1e-5)
            self.assertLess(result['rms_mm'],.001)
            joint=change('save',name='joint')['profiles'][-1]
            self.assertNotIn('vision_offsets_deg',lib.active())
            change('apply',id=joint['id'])
            lib=Library(folder,DEFAULT)
            np.testing.assert_allclose(lib.active()['vision_offsets_deg'],bias,atol=.001)
            self.assertEqual(lib.data['restore_id'],prev['id'])
            change('apply',id=lib.data['restore_id'])
            self.assertNotIn('vision_offsets_deg',lib.active())
            self.assertEqual(lib.active()['link6_from_camera'],prev['link6_from_camera'])
            self.assertEqual(lib.data['samples'],samples)
            self.assertEqual(lib.data['profiles'][0],prev)

    def test_unobservable_joint_offsets(self):
        with self.assertRaisesRegex(ValueError,'关节变化不足'):
            solve_joint([detect(*fixture(i),BOARD) for i in range(10)])

    def test_recovery_and_persistence(self):
        with tempfile.TemporaryDirectory() as folder:
            lib=Library(folder,DEFAULT)
            def change(op,**fields):
                return lib.change(dict(op=op,revision=lib.data['revision'],**fields),{},lambda:fixture(i))
            for i in range(10):
                change('capture')
            res=change('solve')['result']
            self.assertLess(np.linalg.norm(np.array(res['xyz_mm'])-X[:3,3]*1000),5.)
            self.assertLess(res['rms_px'],1.)
            self.assertLess(Rotation.from_matrix(np.array(res['link6_from_camera'])[:3,:3]@X[:3,:3].T).magnitude(),.015)
            sid=lib.data['samples'][0]['id']
            self.assertTrue(lib.image(sid).startswith(b'\x89PNG'))
            profile=change('save',name='模拟相机')['profiles'][-1]
            self.assertEqual(lib.active()['id'],'default')
            with self.assertRaisesRegex(ValueError,'序列号'):
                lib.change(dict(op='apply',revision=lib.data['revision'],id=profile['id']),
                    dict(connected=True,serial='different'),None)
            change('apply',id=profile['id'])
            lib=Library(folder,DEFAULT)
            self.assertEqual(lib.active()['link6_from_camera'],res['link6_from_camera'])
            with self.assertRaises(ValueError):change('delete',id=profile['id'])
            self.assertIsNone(change('remove',id=sid)['result'])
            self.assertEqual(change('clear')['samples'],[])
            change('apply',id='default')
            self.assertEqual(len(change('delete',id=profile['id'])['profiles']),1)
            self.assertEqual(Library(folder,DEFAULT).active()['id'],'default')

    def test_degenerate_or_missing_board(self):
        rgb,meta,q=fixture(0)
        s=detect(rgb,meta,q,BOARD)
        with self.assertRaisesRegex(ValueError,'不同轴'):solve([s]*4)
        with self.assertRaisesRegex(ValueError,'角点'):detect(rgb*0,meta,q,BOARD)

    def test_motion_during_capture(self):
        import relay
        from vision_service import VisionService
        from unittest.mock import Mock
        v=object.__new__(VisionService)
        v._q=Mock(side_effect=[([0.]*6,dict(t=1)),([.05]*6,dict(t=2))])
        v.camera=Mock()
        v.camera.call.return_value={'meta':{}}
        with self.assertRaisesRegex(ValueError,'停稳'):v._calibration_sample()

    def test_camera_pair_rejects_changed_source_and_old_frame(self):
        from vision_service import VisionService
        v=object.__new__(VisionService)
        q=[0.]*6
        a=dict(t=1,generation='a',source='one')
        meta=dict(received_monotonic_s=2.,capture_requested_monotonic_s=1.)
        for b,m in [(dict(a,t=2,generation='b'),meta),(dict(a,t=2,source='two'),meta),
                    (dict(a,t=2),dict(meta,received_monotonic_s=.9))]:
            v._q=lambda:(q,b)
            with self.assertRaisesRegex(ValueError,'停稳'):
                v._pair_capture(q,a,m)
            self.assertNotIn('pose_pair',m)

    def test_both_workers_use_active_extrinsics(self):
        import sys
        sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'vision'))
        import hggd_worker, graspnet_bridge
        for cls in (hggd_worker.Worker,graspnet_bridge.Worker):
            worker=cls()
            original=worker.camera_frame(q0.tolist())
            view=worker.dispatch(dict(cmd='camera_frame',q_rad=q0.tolist(),link6_from_camera=X.tolist()))
            np.testing.assert_allclose(view['base_from_camera'],flange(q0.tolist())@X)
            bias=[0.,3.,-2.,-5.,-.4,0.]
            joint=worker.dispatch(dict(cmd='camera_frame',q_rad=q0.tolist(),link6_from_camera=X.tolist(),
                                       vision_offsets_deg=bias))
            np.testing.assert_allclose(joint['base_from_camera'],flange(q0+np.deg2rad(bias))@X)
            with self.assertRaises(ValueError):
                worker.request_camera(q0,dict(link6_from_camera=X.tolist(),vision_offsets_deg=[1.]*6))
            np.testing.assert_allclose(worker.camera_frame(q0.tolist()),original)
            with self.assertRaises(ValueError):worker.camera_frame(q0.tolist(),np.zeros((4,4)))

    def test_wrong_camera_or_resolution(self):
        import relay
        from vision_service import VisionService
        v=object.__new__(VisionService)
        v.state=dict(calibration=dict(DEFAULT,resolution=[640,480],link6_from_camera=X.tolist()))
        v.frame=dict(meta=dict(serial='mock',resolution=[640,480]))
        self.assertEqual(v._camera_args()['link6_from_camera'],X.tolist())
        v.frame['meta']['serial']='changed'
        with self.assertRaisesRegex(ValueError,'不匹配'):v._camera_args()


if __name__=='__main__':unittest.main()
