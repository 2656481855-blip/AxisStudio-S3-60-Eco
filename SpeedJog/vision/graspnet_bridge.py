"""Previous GraspNet inference, current grasp conversion/planner contract.

Offline RGB-D only. Does not import the old GraspNet IK/path execution methods.
"""
import hashlib
import json
import sys
from pathlib import Path

import cv2
import numpy as np

from grasp_worker import Engine
from hggd_worker import Worker as ReferenceWorker, joints, COMMIT


def cloud(rgb, depth, intrinsics):
    if rgb.dtype != np.uint8 or rgb.shape != (*depth.shape, 3):
        raise ValueError('彩色图和对齐深度的尺寸不一致')
    k = [intrinsics[n] for n in ('fx', 'fy', 'ppx', 'ppy')]
    if not np.isfinite(k).all() or min(k[:2]) <= 0:
        raise ValueError('相机内参无效')
    if np.any(intrinsics.get('coeffs', [0]*5)):
        # Current aligned D435i frames have zero distortion coefficients.
        from camera_sam_worker import deproject
        indices = np.flatnonzero(np.isfinite(depth) & (depth > .15) & (depth < 1.2))
        xyz = deproject(depth, indices, intrinsics)
        return xyz, rgb.reshape(-1, 3)[indices]
    y, x = np.nonzero(np.isfinite(depth) & (depth > .15) & (depth < 1.2))
    z = depth[y, x]
    xyz = np.column_stack(((x-k[2])/k[0]*z, (y-k[3])/k[1]*z, z)).astype(np.float32)
    return xyz, rgb[y, x]


def draw_grasps(rgb, candidates, intrinsics):
    image = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
    palette = [(145,170,39), (232,126,78), (60,163,227), (212,113,155)]
    for index, candidate in enumerate(candidates):
        grasp = candidate['camera_grasp']
        rotation = np.asarray(grasp['rotation'])
        center = np.asarray(grasp['translation_m'])
        half = candidate['width_m']/2
        # GraspNet x is approach; y is opening. Keep their actual 3D pose.
        local = np.array([[-.035,-half,0],[.02,-half,0],[-.035,half,0],[.02,half,0]])
        points = local @ rotation.T + center
        if np.any(points[:,2] <= 0):
            continue
        uv = np.column_stack((points[:,0]/points[:,2]*intrinsics['fx']+intrinsics['ppx'],
                              points[:,1]/points[:,2]*intrinsics['fy']+intrinsics['ppy']))
        if not np.isfinite(uv).all() or np.max(np.abs(uv)) > 100000:
            continue
        uv = np.rint(uv).astype(int)
        color = palette[index % len(palette)]
        for a,b in ((0,1),(2,3),(0,2)):
            cv2.line(image, tuple(uv[a]), tuple(uv[b]), color, 2, cv2.LINE_AA)
        cv2.putText(image, str(index+1), tuple(uv[0]), cv2.FONT_HERSHEY_SIMPLEX, .6, color, 2)
    return image


class Worker(ReferenceWorker):
    def __init__(self, engine_factory=Engine):
        super().__init__(engine_factory=engine_factory)

    def infer(self, request):
        self.last = None
        directory = Path(request['capture_dir']).resolve()
        rgb = np.load(directory/'rgb.npy', allow_pickle=False)
        depth = np.load(directory/'depth.npy', allow_pickle=False)
        meta = json.loads((directory/'meta.json').read_text(encoding='utf8'))
        meta = meta.get('meta', meta)
        intrinsics = meta['intrinsics']
        scene, colors = cloud(rgb, depth, intrinsics)
        if not request.get('mask_path'):
            raise ValueError('请先选择目标掩膜，再生成抓姿')
        mask = np.load(request['mask_path'], allow_pickle=False)
        if mask.shape != depth.shape or mask.dtype.kind not in 'buif' or not np.isfinite(mask).all():
            raise ValueError('目标掩膜与冻结画面的尺寸不匹配')
        mask = mask > 0
        if not mask.any():
            raise ValueError('目标掩膜为空，请重新选择物体')
        valid = np.isfinite(depth) & (depth > .15) & (depth < 1.2)
        labels = mask[valid]
        q = joints(request['q_rad']) if request.get('q_rad') is not None else None
        base_camera = self.request_camera(q, request) if q is not None else None
        fused_cloud = None
        fused_path = request.get('multiview_path')
        if fused_path:
            # Multi-view: the fused voxels live in base_link.  Turn them back
            # into the MAIN camera frame and reuse the original adapter and
            # base_from_camera exactly once.
            if base_camera is None:
                raise ValueError('多视角 GraspNet 需要主视角拍摄时的实测关节位置')
            with np.load(fused_path, allow_pickle=False) as data:
                points_base = np.asarray(data['points_base'], dtype=np.float32)
                fused_colors = np.asarray(data['colors'], dtype=np.uint8)
                fused_target = np.asarray(data['target'], dtype=bool)
            if points_base.ndim != 2 or points_base.shape[1] != 3 or len(points_base) == 0:
                raise ValueError('融合点云为空，请重新检查各视角掩膜')
            if fused_colors.shape != (len(points_base), 3) or fused_target.shape != (len(points_base),):
                raise ValueError('融合点云的颜色或目标标记与点数不一致')
            if not fused_target.any():
                raise ValueError('融合目标点云为空，请重新检查各视角掩膜')
            to_main = np.linalg.inv(base_camera)
            scene = (points_base.astype(np.float64) @ to_main[:3, :3].T + to_main[:3, 3]).astype(np.float32)
            colors = fused_colors
            labels = fused_target
            fused_cloud = (points_base, fused_colors, fused_target)
        target, target_colors = scene[labels], colors[labels]
        if self.engine is None:
            self.engine = self.engine_factory()
        config = self.candidate_config(request)
        rows, rejected = self.engine.infer(target, target_colors, scene,
                                          max_width_m=config['gripper_z_efg_c50']['max_width_m'])
        # Same calibration/conversion and candidate structure as the current planner.
        candidates, counts = [], {}
        if base_camera is not None:
            from tcp_profile import with_tool
            config = with_tool(config, request.get('tool_m'))
            tcp = self.tcp if request.get('tool_m') is None else self.core.calibration_transforms(config)[0]
            candidates, counts = self.core.adapt_graspnet_candidates(rows, base_camera, tcp, config)
        digest = hashlib.sha256(rgb.tobytes()+depth.tobytes()+mask.tobytes())
        if fused_cloud is not None:
            digest.update(fused_cloud[0].tobytes()+fused_cloud[1].tobytes()+fused_cloud[2].tobytes())
        fingerprint = digest.hexdigest()
        candidates = candidates[:12]
        for index, candidate in enumerate(candidates):
            camera_tcp = np.linalg.inv(base_camera) @ np.asarray(candidate['tcp_grasp']['matrix'])
            rotation = camera_tcp[:3,:3] @ self.core.R_GRASPNET_TO_TCP.T
            candidate['approach_m'] = candidate['depth_m'] + self.config['gripper_z_efg_c50'].get('approach_depth_offset_m',0)
            center = camera_tcp[:3,3] - camera_tcp[:3,2]*candidate['approach_m']
            candidate.update(id='g'+fingerprint[:12]+'-'+str(index+1),
                camera_grasp=dict(rotation=rotation.tolist(),translation_m=center.tolist()),base_pose_valid=True)
        from grasp_depth import annotate, annotate_cloud
        if fused_cloud is not None:
            annotate_cloud(candidates, points_base, fused_target)
        else:
            annotate(candidates, depth, mask, [intrinsics[key] for key in ('fx','fy','ppx','ppy')], base_camera)
        overlay = draw_grasps(rgb, candidates, intrinsics)
        if not cv2.imwrite(str(directory/'grasps.jpg'), overlay):
            raise ValueError('无法保存 GraspNet 抓姿图')
        self.last = dict(q_rad=q,candidates=candidates,frame_hash=fingerprint)
        return dict(engine='GraspNet',source_commit=COMMIT,candidates=candidates,
            rejected=dict(rejected,**counts),images={'grasps':True},
            stats=dict(scene_points=len(scene),target_points=len(target),mask_pixels=int(mask.sum()),
                       multiview=fused_cloud is not None),calibrated=q is not None,
            message=('已生成 GraspNet 抓姿' if candidates else '未生成可用抓姿，请查看目标与场景') if q is not None
                    else '需要拍摄时的实测关节位置才能转换抓姿')

    def dispatch(self, request):
        if request.get('cmd') == 'status':
            return dict(engine='GraspNet',loaded=self.engine is not None)
        return super().dispatch(request)


def main():
    protocol = sys.stdout
    sys.stdout = sys.stderr
    worker = Worker()
    for line in sys.stdin:
        request = None
        try:
            request = json.loads(line)
            reply = dict(id=request.get('id'),ok=True,result=worker.dispatch(request))
        except Exception as exc:
            reply = dict(id=request.get('id') if isinstance(request,dict) else None,ok=False,error=str(exc))
        protocol.write(json.dumps(reply,ensure_ascii=False,allow_nan=False)+'\n')
        protocol.flush()


if __name__ == '__main__':
    main()
