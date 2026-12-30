"""Stationary ChArUco target, wrist camera. All transformations use metres."""
import copy
import json
import os
from functools import lru_cache
from pathlib import Path
import secrets
import time

REFERENCE = Path(__file__).resolve().parents[2] / 'Heatmap-grasp-reference'
BOARD = dict(columns=5, rows=7, square_mm=20., marker_mm=15., dictionary='DICT_5X5_1000')


@lru_cache(maxsize=1)
def robot_model():
    # Load the very same link6 model used by both inference engines, independent of TCP.
    import importlib.util
    import sys
    name = 'axis_camera_link6'
    spec = importlib.util.spec_from_file_location(name, REFERENCE/'tcp_calibration/kinematics.py')
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    spec.loader.exec_module(module)
    return module.RobotModel()


def flange(q):
    return robot_model().fk(q, 'base_link', 'link6')


def detect(rgb, meta, q, board):
    import cv2 as cv
    import numpy as np
    intr = meta.get('color_intrinsics') or meta['intrinsics']
    if list(rgb.shape) != [meta['resolution'][1], meta['resolution'][0], 3]:
        raise ValueError('照片与相机分辨率不一致')
    pattern = cv.aruco.CharucoBoard((board['columns'], board['rows']), board['square_mm']/1000,
        board['marker_mm']/1000, cv.aruco.getPredefinedDictionary(cv.aruco.DICT_5X5_1000))
    gray = cv.cvtColor(rgb, cv.COLOR_RGB2GRAY)
    corners, ids, _, _ = cv.aruco.CharucoDetector(pattern).detectBoard(gray)
    if ids is None or len(ids) < 4:
        raise ValueError('未识别到足够角点，请让标定板清晰入镜并检查格长')
    obj = pattern.getChessboardCorners()[ids.ravel()].astype(float)
    uv = corners.reshape(-1, 2).astype(float)
    if np.linalg.matrix_rank(obj-obj.mean(0)) < 2:
        raise ValueError('角点共线，请多拍入几行标定板')
    K = np.array([[intr['fx'],0,intr['ppx']],[0,intr['fy'],intr['ppy']],[0,0,1.]],float)
    dist = np.asarray(intr.get('coeffs',[0.]*5),float)
    if np.any(dist) and 'inverse' in intr.get('model','').lower():
        raise ValueError('该相机使用逆畸变参数，不能按普通彩色镜头求解')
    ok, r, t = cv.solvePnP(obj, uv, K, dist)
    if not ok or not np.isfinite(t).all() or t.ravel()[2] <= 0:
        raise ValueError('无法确定标定板朝向，请调整观察角度')
    T = np.eye(4)
    T[:3,:3] = cv.Rodrigues(r)[0]
    T[:3,3] = t.ravel()
    px = cv.projectPoints(obj,r,t,K,dist)[0].reshape(-1,2)
    rms = float(np.sqrt(np.mean(np.sum((px-uv)**2, axis=1))))
    return dict(id=secrets.token_hex(10), time=meta['time_unix_s'], q_rad=q,
        frame_id=meta['frame_id'], color_timestamp_ms=meta.get('color_timestamp_ms'),
        pose_pair=meta.get('pose_pair'), camera_serial=meta['serial'], resolution=meta['resolution'],
        intrinsics=intr, board=board, base_from_link6=flange(q).tolist(), camera_from_board=T.tolist(),
        ids=ids.ravel().tolist(), corners=uv.tolist(), object_points=obj.tolist(), rms_px=rms)


def solve(samples):
    """AX=XB seed followed by joint reprojection refinement of X and the fixed board."""
    import numpy as np
    from scipy.spatial.transform import Rotation as Rot
    from scipy.optimize import least_squares
    import cv2 as cv
    if len(samples) < 3:
        raise ValueError('至少需要 3 个不同姿态，建议采集 10–15 组')
    A = np.array([s['base_from_link6'] for s in samples])
    B = np.array([s['camera_from_board'] for s in samples])
    # A_i X B_i = Y.  inv(A_0) A_i X = X B_0 inv(B_i).
    a = np.linalg.inv(A[0]) @ A[1:]
    b = B[0] @ np.linalg.inv(B[1:])
    def rotvec(t):
        return Rot.from_matrix(t[..., :3,:3].copy()).as_rotvec()
    u,v = rotvec(a),rotvec(b)
    for axes in (u,v):
        if np.linalg.svd(axes,compute_uv=False)[1] < np.deg2rad(2):
            raise ValueError('转动方向不足，请绕两个不同轴倾斜相机后补拍，保持标定板不动')
    R = Rot.align_vectors(u,v)[0].as_matrix()
    t = np.linalg.lstsq((a[:,:3,:3]-np.eye(3)).reshape(-1,3),
        (b[:,:3,3]@R.T-a[:,:3,3]).ravel(),rcond=None)[0]
    def matrix(p):
        M = np.eye(4)
        M[:3,:3] = Rot.from_rotvec(p[:3]).as_matrix()
        M[:3,3] = p[3:]
        return M
    X = matrix(np.r_[Rot.from_matrix(R).as_rotvec(),t])
    boards = A @ X @ B
    p0 = np.r_[rotvec(X), t, Rot.from_matrix(boards[:,:3,:3]).mean().as_rotvec(),
               np.median(boards[:,:3,3],axis=0)]
    observations = []
    for s in samples:
        k = s['intrinsics']
        K = np.array([[k['fx'],0,k['ppx']],[0,k['fy'],k['ppy']],[0,0,1.]],float)
        observations.append((np.array(s['object_points']), np.array(s['corners']), K,
                             np.array(k.get('coeffs',[0.]*5),float)))
    invA = np.linalg.inv(A)
    def residual(p):
        poses = np.linalg.inv(matrix(p[:6])) @ invA @ matrix(p[6:])
        return np.concatenate([cv.projectPoints(o,T[:3,:3].copy(),T[:3,3].copy(),K,d)[0].reshape(-1,2)-xy
            for T,(o,xy,K,d) in zip(poses,observations)]).ravel()
    fit = least_squares(residual,p0,loss='soft_l1',f_scale=1.,max_nfev=150)
    if not fit.success or not np.isfinite(fit.x).all():
        raise ValueError('计算未收敛，请核对标定板尺寸、拍照姿态和角点')
    X,Y = matrix(fit.x[:6]),matrix(fit.x[6:])
    return _report(samples, A, B, X, Y, fit.fun.reshape(-1,2))


def _report(samples, A, B, X, Y, px):
    import numpy as np
    from scipy.spatial.transform import Rotation as Rot
    estimates = A @ X @ B
    errors = np.linalg.norm(estimates[:,:3,3] - Y[:3,3],axis=1)*1000
    angles = np.rad2deg(Rot.from_matrix((np.linalg.inv(Y) @ estimates)[:,:3,:3].copy()).magnitude())
    parts = np.split(px,np.cumsum([len(s['ids']) for s in samples])[:-1])
    def rms(a):
        return float(np.sqrt(np.mean(np.sum(a*a,axis=1))))
    diagnostics = {s['id']:dict(px=rms(part),mm=float(e),deg=float(d))
                   for s,part,e,d in zip(samples,parts,errors,angles)}
    return dict(camera_serial=samples[0]['camera_serial'],resolution=samples[0]['resolution'],
        intrinsics=samples[0]['intrinsics'], board=samples[0]['board'], count=len(samples),
        link6_from_camera=X.tolist(), xyz_mm=(X[:3,3]*1000).tolist(),
        rpy_deg=Rot.from_matrix(X[:3,:3]).as_euler('xyz',degrees=True).tolist(),
        base_from_board=Y.tolist(), rms_px=rms(px), rms_mm=float(np.sqrt(np.mean(errors**2))),
        rms_deg=float(np.sqrt(np.mean(angles**2))), diagnostics=diagnostics, time=time.time())


def joint_report(samples, X, offsets_deg):
    """Evaluate a fixed camera model on one batch with its own stationary board."""
    import cv2 as cv
    import numpy as np
    from scipy.spatial.transform import Rotation as Rot
    bias = np.deg2rad(offsets_deg)
    A = np.array([flange((s['q_rad'] + bias).tolist()) for s in samples])
    B = np.array([s['camera_from_board'] for s in samples])
    boards = A @ X @ B
    Y = np.eye(4)
    Y[:3,:3] = Rot.from_matrix(boards[:,:3,:3]).mean().as_matrix()
    Y[:3,3] = boards[:,:3,3].mean(axis=0)
    px = []
    for s,T in zip(samples, np.linalg.inv(A @ X) @ Y):
        k = s['intrinsics']
        K = np.array([[k['fx'],0,k['ppx']],[0,k['fy'],k['ppy']],[0,0,1.]],float)
        uv = cv.projectPoints(np.asarray(s['object_points'],float),T[:3,:3].copy(),
                              T[:3,3].copy(),K,np.array(k.get('coeffs',[0.]*5),float))[0]
        px.append(uv.reshape(-1,2)-s['corners'])
    return _report(samples,A,B,X,Y,np.concatenate(px))


def solve_joint(samples):
    """Vision-only joint bias and hand-eye fit, in one fixed-board session."""
    import numpy as np
    from scipy.optimize import least_squares
    from scipy.spatial.transform import Rotation as Rot
    if len(samples)<3:
        raise ValueError('联合标定需要多组不同姿态，建议采集 15–30 组')
    if any(s[k]!=samples[0][k] for s in samples for k in ('camera_serial','resolution','intrinsics','board')):
        raise ValueError('请使用同一相机和标定板的一组记录')
    seed = solve(samples)
    q = np.array([s['q_rad'] for s in samples],float)
    if q.shape!=(len(samples),6) or not np.isfinite(q).all():
        raise ValueError('缺少有效的六轴实测关节角')
    B = np.array([s['camera_from_board'] for s in samples])
    # Batch FK from the same URDF as flange(). Check against recorded FK before fitting.
    origins = []
    for i in range(1,7):
        j = robot_model().joints_by_name['Joint'+str(i)]
        if not np.allclose(j.axis,[0,0,1]):
            raise ValueError('当前关节轴与联合标定模型不一致')
        M = np.eye(4)
        M[:3,:3] = Rot.from_euler('xyz',j.origin_rpy).as_matrix()
        M[:3,3] = j.origin_xyz
        origins.append(M)
    def fk(bias):
        T = np.tile(np.eye(4),(len(q),1,1))
        J = T.copy()
        for M,theta in zip(origins,(q+bias).T):
            J[:,:3,:3] = Rot.from_euler('z',theta).as_matrix()
            T = T @ M @ J
        return T
    if not np.allclose(fk(np.zeros(6)),[s['base_from_link6'] for s in samples],atol=1e-7,rtol=0):
        raise ValueError('记录中的法兰位姿与当前模型不一致，请核对采集来源')
    # J1 and J6 are indistinguishable from base/board and camera rotation.
    def unpack(v):
        X = np.eye(4)
        X[:3,:3] = Rot.from_rotvec(v[:3]).as_matrix()
        X[:3,3] = v[3:6]
        return X,np.r_[0.,v[6:10],0.]
    def residual(v):
        X,bias = unpack(v)
        T = fk(bias) @ X @ B
        r = Rot.from_matrix(T[:,:3,:3])
        # Balance positional scatter in mm with 2 mm per degree of rotation.
        return np.c_[(T[:,:3,3]-T[:,:3,3].mean(axis=0))*1000,
                     np.rad2deg((r.mean().inv()*r).as_rotvec())*2].ravel()
    X0 = np.array(seed['link6_from_camera'])
    v0 = np.r_[Rot.from_matrix(X0[:3,:3]).as_rotvec(),X0[:3,3],np.zeros(4)]
    fit = least_squares(residual,v0,loss='soft_l1',f_scale=2.,max_nfev=150)
    if not fit.success or not np.isfinite(fit.x).all():
        raise ValueError('联合标定未收敛，请检查记录')
    sv = np.linalg.svd(fit.jac,compute_uv=False)
    if sv[-1] < sv[0]*1e-6:
        raise ValueError('关节变化不足以区分零位和相机安装偏差，请改变肩、肘和腕部姿态后补拍')
    X,bias = unpack(fit.x)
    offsets = np.rad2deg(bias).tolist()
    result = joint_report(samples,X,offsets)
    result.update(method='joint_v1',vision_offsets_deg=offsets,
                  standard={k:seed[k] for k in ('rms_mm','rms_deg','rms_px')})
    return result


def atomic(path, raw):
    path.parent.mkdir(parents=True,exist_ok=True)
    temp = path.with_suffix('.'+secrets.token_hex(6)+'.tmp')
    try:
        temp.write_bytes(raw)
        os.replace(temp,path)
    finally:
        temp.unlink(missing_ok=True)


class Library:
    def __init__(self, root, original):
        self.root = Path(root)
        self.original = dict(original, id='default',name='原机手眼标定')
        self.index = self.root/'library.json'
        self.data = json.loads(self.index.read_text(encoding='utf8')) if self.index.exists() else dict(
            revision=secrets.token_hex(8),samples=[],result=None,profiles=[],active='default',board=BOARD)

    def active(self):
        if self.data['active']=='default':
            return self.original.copy()
        item = next(p for p in self.data['profiles'] if p['id']==self.data['active'])
        extra = {'vision_offsets_deg':item['vision_offsets_deg']} if item.get('method')=='joint_v1' else {}
        return dict(id=item['id'],name=item['name'],confirmed=True,mode='eye_in_hand',**extra,
                    camera_serial=item['camera_serial'],resolution=item['resolution'],
                    link6_from_camera=item['link6_from_camera'],source='相机库')

    def view(self):
        d = copy.deepcopy(self.data)
        d['profiles'].insert(0,self.original.copy())
        return d

    def image(self, sid):
        if not any(s['id']==sid for s in self.data['samples']):
            raise ValueError('记录已变化，请刷新')
        return (self.root/'samples'/(sid+'.png')).read_bytes()

    def change(self, obj, camera, capture):
        if obj.get('revision')!=self.data['revision']:
            raise ValueError('记录已更新，请刷新后操作')
        d = copy.deepcopy(self.data)
        op, key = obj.get('op'),obj.get('id')
        samples, profiles = d['samples'], d['profiles']
        if op=='capture':
            import cv2 as cv
            import numpy as np
            board = dict(BOARD)
            for name in ('square_mm','marker_mm'):
                board[name] = float(obj.get(name,board[name]))
            if not 0 < board['marker_mm'] < board['square_mm'] or not np.isfinite(board['square_mm']):
                raise ValueError('标记边长应小于方格边长，单位为毫米')
            rgb,meta,q = capture()
            s = detect(rgb,meta,q,board)
            if samples and any(samples[0][k]!=s[k] for k in ('camera_serial','resolution','intrinsics','board')):
                raise ValueError('相机或板参数已改变，请新建一组记录')
            ok,image = cv.imencode('.png',cv.cvtColor(rgb,cv.COLOR_RGB2BGR))
            if not ok:
                raise ValueError('照片编码失败')
            base = self.root/'samples'/s['id']
            atomic(base.with_suffix('.png'), image.tobytes())
            atomic(base.with_suffix('.json'), json.dumps(s,allow_nan=False).encode())
            samples.append(s)
            d.update(result=None,board=board)
        elif op in ('remove','clear'):
            if op=='remove' and not any(x['id']==key for x in samples):
                raise ValueError('找不到记录')
            d.update(samples=[] if op=='clear' else [x for x in samples if x['id']!=key],result=None)
        elif op in ('solve','solve_joint'):
            d['result'] = (solve_joint if op=='solve_joint' else solve)(samples)
        elif op=='save':
            name = obj.get('name')
            if not isinstance(name,str) or not 1<=len(name.strip())<=40:
                raise ValueError('请填写相机名称，最多 40 个字符')
            if any(p['name']==name.strip() for p in [self.original]+profiles):
                raise ValueError('相机名称已存在')
            if not d['result']:
                raise ValueError('请先计算标定')
            profiles.append(dict(d['result'],id=secrets.token_hex(10),name=name.strip()))
        elif op in ('apply','delete'):
            item = next((p for p in [self.original]+profiles if p['id']==key),None)
            if not item:
                raise ValueError('未找到此相机')
            if op=='delete':
                if key in ('default',d['active']):
                    raise ValueError('原机标定和正在应用的相机不能删除')
                profiles.remove(item)
            else:
                if camera.get('connected') and item['camera_serial']!=camera.get('serial'):
                    raise ValueError('当前连接的相机序列号不匹配')
                if key!=d['active'] and item.get('method')=='joint_v1':
                    if 'vision_offsets_deg' not in self.active():
                        d['restore_id']=d['active']
                elif item.get('method')!='joint_v1':
                    d.pop('restore_id',None)
                d['active']=key
        else:
            raise ValueError('未知标定操作')
        d['revision']=secrets.token_hex(8)
        atomic(self.index,json.dumps(d,ensure_ascii=False,allow_nan=False).encode())
        self.data=d
        return self.view()
