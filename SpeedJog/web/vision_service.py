"""SAM target selection with GraspNet or HGGD and a shared motion planner."""
import copy
import json
import math
import os
from pathlib import Path, PurePosixPath
import queue
import secrets
import subprocess
import sys
import threading
import time

from camera_calibration import Library
from point_move import START_TOLERANCE, _distance
from hggd_trajectory import check_view_motion, convert_segments, scale_nodes, speed_factor
from grasp_orientations import orientations, verify_pose

ROOT = Path(__file__).resolve().parents[1]
VISION = ROOT / 'vision'
if str(VISION) not in sys.path:
    sys.path.append(str(VISION))
import multiview
from controller_path_check import checker, installed_frame
import grasp_depth
from tcp_profile import DEFAULT_OPENING_MM
import numpy as np
ROBOT_FRAME = installed_frame(checker())
SAM_PYTHON = Path(os.environ.get('AXIS_SAM_PYTHON', ROOT.parent / '.venv-sam2-gpu/Scripts/python.exe'))


def contact_preview(candidate, boxes, tool_m=None):
    """Show the inferred target even when a tool is not ready to plan."""
    raw=candidate['tcp_grasp']['matrix']
    previews={}
    for vertical,key in ((False,'original'),(True,'vertical')):
        _,basis=next(orientations(raw,vertical=vertical))
        rotation=np.asarray(basis)
        point,fit,conflict=grasp_depth.resolve_target(candidate,rotation,boxes,grasp_depth.finger_offset(tool_m))
        matrix=np.eye(4)
        matrix[:3,:3],matrix[:3,3]=rotation,point
        previews[key]=dict(matrix=matrix.tolist(),fit=fit,conflict=conflict)
    return previews


def wsl_path(path):
    p = Path(path).resolve()
    return str(PurePosixPath('/mnt', p.drive[0].lower(), *p.parts[1:])) if os.name == 'nt' else str(p)


class Worker:
    def __init__(self, command, log):
        self.command, self.log = command, log
        self.proc = None
        self.lock = threading.Lock()
        self.lines = queue.Queue()

    def _start(self):
        self.lines = queue.Queue()
        with self.log.open('ab') as log:
            self.proc = subprocess.Popen(self.command, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                stderr=log, creationflags=getattr(subprocess, 'CREATE_NO_WINDOW', 0))
        proc, lines = self.proc, self.lines
        def read():
            try:
                while True:
                    line = proc.stdout.readline(16_000_001)
                    if not line or len(line)>16_000_000:break
                    lines.put(line)
            finally:lines.put(None)
        threading.Thread(target=read, daemon=True).start()

    def call(self, cmd, timeout=120, **fields):
        with self.lock:
            if self.proc is None or self.proc.poll() is not None:self._start()
            key = secrets.token_hex(8)
            try:
                self.proc.stdin.write((json.dumps(dict(id=key,cmd=cmd,**fields),allow_nan=False)+'\n').encode())
                self.proc.stdin.flush()
                raw = self.lines.get(timeout=timeout)
                if raw is None:raise ValueError('视觉进程已退出，请重新连接相机')
                result = json.loads(raw)
                if result.get('id') != key:raise ValueError('视觉任务回执不匹配')
                if not result.get('ok'):raise ValueError(result.get('error','视觉处理失败'))
                return result.get('result',result)
            except queue.Empty:
                self.proc.kill()
                raise ValueError('视觉处理超时，请重新拍摄')

    def close(self,graceful=False):
        if graceful and self.proc and self.proc.poll() is None:
            try:self.call('shutdown',timeout=10)
            except (ValueError,OSError):pass
        with self.lock:
            if self.proc and self.proc.poll() is None:
                try:self.proc.wait(2 if graceful else .05)
                except subprocess.TimeoutExpired:
                    self.proc.terminate()
                    try:self.proc.wait(3)
                    except subprocess.TimeoutExpired:self.proc.kill()


class DuplicateView(ValueError):
    pass


class VisionService:
    def __init__(self, session):
        self.session=session
        self.robot_frame=ROBOT_FRAME
        self.lock=threading.RLock()
        self.epoch=0
        self.data=VISION/'runtime'/secrets.token_hex(8)
        self.data.mkdir(parents=True,exist_ok=True)
        self.camera=Worker([str(SAM_PYTHON),'-B','-X','utf8',str(VISION/'camera_sam_worker.py'),
                            '--root',str(self.data)],self.data/'camera.log')
        self.grasp=Worker(['wsl.exe','-d','Ubuntu-24.04','--exec',
                          '/home/'+self._wsl_user()+'/ESTUN_ros_ws/deploy/gpu/bin/python',
                          '-B',wsl_path(VISION/'graspnet_bridge.py')],self.data/'grasp.log')
        self.hggd=Worker(['wsl.exe','-d','Ubuntu-24.04','--exec',
                          '/home/'+self._wsl_user()+'/venvs/hggd/bin/python',
                          '-B',wsl_path(VISION/'hggd_worker.py')],self.data/'hggd.log')
        self.planner=Worker(['wsl.exe','-d','Ubuntu-24.04','--exec','bash',
                            wsl_path(VISION/'start_hggd_plan_worker.sh')],self.data/'planner.log')
        self.state=dict(stage='disconnected',busy=False,error='',message='连接 D435i 开始 GraspNet 抓取',
            camera={'connected':False},frame=None,masks=[],selected=None,candidates=[],
            selected_candidate=None,plan=None,view_plan=None,run={'stage':'idle'},
            engine='GraspNet',images={'grasps':False},supports_vertical=True,
            calibration={'confirmed':True,'mode':'eye_in_hand',
                         'camera_serial':'134722070637',
                         'source':'竞赛原手眼标定；用户确认相机支架与夹爪未变'})
        self.frame=None
        self.input_path=None
        self.cloud_data={}
        self.preview=None
        self.view_preview=None
        self.executed=None
        self.closed_ack=False
        self.cycle=None
        self._job=None
        # Manual multi-view capture.  Active-view state continues to live in
        # self.frame / state['masks'] / state['selected']; the dictionary below
        # keeps every view of the current collection independent.
        self.views={}
        self.active_role='main'
        self.group_id=None
        self.group_dir=None
        self.group_root=VISION/'multiview_groups'
        self.cloud_views={}
        self.fused_summary={}
        self.state['multiview']=dict(mode='single',group_id=None,expected_roles=['main'],
            active_view='main',views=[],complete=False,ready_count=0,fused_ok=False,
            fused_error='',voxel_size_m=multiview.DEFAULT_VOXEL_SIZE_M)
        self._mv_sync()
        self.library=Library(ROOT/"run/camera_calibration", self.state["calibration"])
        self.state["calibration"]=self.library.active()

    @staticmethod
    def _wsl_user():
        if os.environ.get('AXIS_WSL_USER'):
            return os.environ['AXIS_WSL_USER']
        # WSL deployment uses the locally configured Linux home, not the IPC user.
        try:
            r=subprocess.run(['wsl.exe','-d','Ubuntu-24.04','--exec','id','-un'],capture_output=True,
                timeout=5,creationflags=getattr(subprocess,'CREATE_NO_WINDOW',0))
            name=r.stdout.decode().strip()
            if name and name.replace('_','').replace('-','').isalnum():return name
        except (OSError,subprocess.TimeoutExpired):pass
        return 'axis'

    # ---- multi-view collection helpers -------------------------------------
    def _mv(self):
        mv=self.state.get('multiview')
        if not isinstance(mv,dict):
            mv=dict(mode='single',group_id=getattr(self,'group_id',None),expected_roles=['main'],
                    active_view='main',views=[],complete=False,ready_count=0,fused_ok=False,
                    fused_error='',voxel_size_m=multiview.DEFAULT_VOXEL_SIZE_M)
            self.state['multiview']=mv
        return mv

    def _mv_sync(self, **extra):
        mv=self._mv()
        mode=mv.get('mode','single')
        roles=list(multiview.expected_roles(mode))
        labels=multiview.role_labels(mode)
        views=getattr(self,'views',None) or {}
        items=[]
        for role in roles:
            rec=views.get(role)
            item=dict(role=role,label=labels[role],status='pending',capture_id=None,frame_id=None,
                      target_id=None,area_px=None,pose_ok=False,message='')
            if isinstance(rec,dict) and rec.get('capture'):
                cap=rec['capture']; tid=rec.get('selected')
                mask=next((m for m in rec.get('masks',[]) if str(m.get('id'))==str(tid)),None) if tid is not None else None
                if rec.get('observation'):
                    item.update(label=rec['observation']['label'], observation=rec['observation'])
                item.update(capture_id=cap.get('capture_id'),frame_id=cap.get('frame_id'),target_id=tid,
                            pose_ok=bool(rec.get('base_from_camera')),area_px=(mask or {}).get('area'),
                            message=rec.get('error',''),registration=rec.get('registration'))
                if rec.get('status')=='failed':
                    item['status']='failed'
                elif tid is not None and mask is not None:
                    item['status']='ready'
                else:
                    item['status']='captured'; item['message']=item['message'] or '尚未选择目标'
            items.append(item)
        summary=getattr(self,'fused_summary',None) or {}
        mv['expected_roles']=roles; mv['views']=items
        mv['group_id']=getattr(self,'group_id',None)
        mv['active_view']=getattr(self,'active_role','main')
        mv['complete']=bool(items) and all(i['status']=='ready' and i['pose_ok'] for i in items)
        mv['ready_count']=sum(1 for i in items if i['status']=='ready')
        mv['fused_ok']=bool(summary.get('fused_ok'))
        mv['fused_error']=summary.get('fused_error','')
        for key in ('fused_points','target_points','overlap_points','views_used','display_points'):
            if key in summary: mv[key]=summary[key]
            else: mv.pop(key,None)
        mv['target_voxel_size_m']=summary.get('target_voxel_size_m',multiview.TARGET_VOXEL_SIZE_M)
        mv['voxel_size_m']=summary.get('voxel_size_m',multiview.DEFAULT_VOXEL_SIZE_M)
        mv.update(extra)
        return mv

    def _save_active_view(self):
        views=getattr(self,'views',None)
        if not isinstance(views,dict): return
        rec=views.get(getattr(self,'active_role','main'))
        if not isinstance(rec,dict): return
        if self.frame is not None: rec['capture']=self.frame
        rec['masks']=copy.deepcopy(self.state.get('masks',[]))
        rec['selected']=self.state.get('selected')
        if rec.get('selected') is not None and rec.get('status')=='failed':
            rec['status']='captured'; rec['error']=''

    @staticmethod
    def _frame_summary(cap):
        if not cap: return None
        meta=cap.get('meta',{}) or {}
        resolution=meta.get('resolution') or [0,0]
        return dict(cap,id=cap.get('capture_id',cap.get('id')),width=resolution[0],height=resolution[1],
                    timestamp=meta.get('time_unix_s'))

    def _group_root(self):
        root=getattr(self,'group_root',None)
        if root is None:
            root=VISION/'multiview_groups'; self.group_root=root
        return Path(root)

    def _group_dir(self):
        directory=getattr(self,'group_dir',None)
        if not directory:
            gid=getattr(self,'group_id',None)
            if not gid: raise ValueError('没有多视角采集组')
            directory=self._group_root()/gid
            self.group_dir=directory
        directory=Path(directory)
        directory.mkdir(parents=True,exist_ok=True)
        return directory

    def _clear_collection(self, clear_frame=False):
        self.views={}
        self.active_role='main'
        self.group_id=None; self.group_dir=None
        self.cloud_views={}; self.fused_summary={}
        if clear_frame:
            self.frame=None
            self.state.update(frame=None,masks=[],selected=None)
        self._mv_sync()

    def _drop_side_views(self):
        views=getattr(self,'views',None)
        if not isinstance(views,dict): return
        removed=[r for r in list(views) if r!='main']
        for role in removed:
            views.pop(role,None)
        self.cloud_views={}; self.fused_summary={}
        if getattr(self,'active_role','main')!='main':
            self.active_role='main'
            if 'main' in views: self.frame=views['main'].get('capture')
        directory=getattr(self,'group_dir',None)
        if directory:
            import shutil
            for role in removed:
                try: shutil.rmtree(Path(directory)/role,ignore_errors=True)
                except OSError: pass
            try: (Path(directory)/'fused.npz').unlink(missing_ok=True)
            except OSError: pass
        self._mv_sync()

    def _camera_pose(self, q):
        """Measured hand-eye pose of one frozen frame, or (None, reason)."""
        if q is None:
            return None,'拍摄时没有配对的实测关节位置'
        try:
            pose=self.grasp.call('camera_frame',q_rad=q,calibration={'confirmed':True},**self._camera_args())
            matrix=pose.get('base_from_camera') if isinstance(pose,dict) else pose
            multiview.as_rigid(matrix,'基座到相机')
            return matrix,''
        except (ValueError,KeyError,TypeError) as exc:
            return None,str(exc)[:300]

    def _load_view_arrays(self, rec):
        import numpy as np
        cap=rec.get('capture') or {}
        rgb=np.load(self._file(cap['rgb']),allow_pickle=False)
        depth=np.load(self._file(cap['depth']),allow_pickle=False)
        mask=None; tid=rec.get('selected')
        if tid is not None:
            info=next((m for m in rec.get('masks',[]) if str(m.get('id'))==str(tid)),None)
            if info: mask=np.load(self._file(info['mask']),allow_pickle=False)
        return rgb,depth,mask

    def _set_fused_failure(self, message):
        self.fused_summary={'fused_ok':False,'fused_error':str(message)[:300]}
        self.cloud_views={}
        self.cloud_data={}
        self._mv_sync()

    def view(self):
        with self.lock:
            out=copy.deepcopy(self.state)
            if out['camera'].get('connected'):
                try:
                    meta=json.loads((self.data/'live.json').read_text(encoding='utf8'))
                    if 'meta' in meta:meta=meta['meta']
                    out['camera']['fresh']=0<=time.monotonic()-meta['received_monotonic_s']<1
                except (OSError,ValueError,KeyError):pass
                if self.camera.proc is None or self.camera.proc.poll() is not None:
                    out['camera'].update(connected=False,fresh=False)
            return out

    def _file(self,value):
        if not isinstance(value,str):raise ValueError('视觉文件未生成')
        p=Path(value)
        if not p.is_absolute():p=self.data/p
        p=p.resolve()
        if self.data.resolve() not in p.parents:raise ValueError('视觉文件超出任务目录')
        return p

    def _q(self):
        s=self.session.view(0)
        def measured(d):
            return (d.get('bench') is False and isinstance(d.get('q'),list) and len(d['q'])==6 and
                all(type(x) in (int,float) and math.isfinite(x) for x in d['q']) and
                0<=d.get('age_ms',1e9)<250 and not d.get('busy'))
        if not measured(s):
            raise ValueError('需要机械臂停稳后的新鲜实测位置')
        if s.get('stationary') is not True:
            # A drive fault does not make encoder feedback unusable for a photo.
            # This only pairs visual coordinates; execution still uses _point_idle.
            time.sleep(.10)
            second=self.session.view(s.get('t',0))
            if (not measured(second) or second.get('generation')!=s.get('generation') or
                second.get('t',0)<=s.get('t',0) or _distance(s['q'],second['q'])>START_TOLERANCE):
                raise ValueError('拍摄期间关节位置仍在变化，请停稳后拍摄')
            s=second
        return s['q'],s

    def _pair_capture(self, before, a, meta):
        """Bind RGB-D to two distinct, stable samples in the same encoder stream."""
        after,b=self._q()
        if b.get('t',0)<=a.get('t',0):
            time.sleep(.08)
            after,b=self._q()
        if (a.get('generation')!=b.get('generation') or a.get('source')!=b.get('source')
            or b.get('t',0)<=a.get('t',0) or _distance(before,after)>.001
            or not (0<=meta.get('capture_requested_monotonic_s',math.inf)<=meta.get('received_monotonic_s',-1)<math.inf)):
            raise ValueError('拍照期间未取得同一会话的稳定实测位姿，请停稳后重拍')
        meta['pose_pair']=dict(before_rad=before,after_rad=after,before_t=a['t'],after_t=b['t'],
                               source=a.get('source'),received_monotonic_s=meta['received_monotonic_s'])
        return after

    def _calibration_sample(self):
        import numpy as np
        before,a=self._q()
        snap=self.camera.call('capture',timeout=12)
        meta=snap['meta']
        self._pair_capture(before,a,meta)
        return np.load(self._file(snap['rgb']),allow_pickle=False),meta,before

    def calibrate(self,obj):
        applying=obj.get('op')=='apply'
        with self.lock:
            if self.state['busy']:
                raise ValueError('视觉任务正在进行，请稍候')
            self.state['busy']=True
        try:
            if applying:
                s=self.session
                with self.lock,s.lock:
                    if (s.owner or s.power_pending or s.reset_pending or s.gripper_pending or
                            s._validating_point or s._held_program or s._held_point or
                            (s.proc is not None and not s.view(0).get('stationary'))):
                        raise ValueError('请等待机械臂和当前操作停止再应用相机')
                    result=self.library.change(obj,self.state['camera'],None)
                    if self.executed:
                        s._pending_program=None
                    self.epoch+=1
                    self._invalidate()
                    self.frame=None
                    self.cloud_data={}
                    self._clear_collection()
                    self.state.update(calibration=self.library.active(),frame=None,masks=[],selected=None,
                        stage='camera' if self.state['camera'].get('connected') else 'disconnected',
                        error='',message='相机标定已切换，请重新拍摄')
                    return result
            return self.library.change(obj,self.state['camera'],self._calibration_sample)
        except (ValueError,OSError,KeyError,TypeError):
            raise
        except ImportError as e:
            raise ValueError('网页 Python 缺少标定依赖，请安装 numpy、scipy 和 opencv-python') from e
        except Exception as e:
            raise ValueError('相机标定失败，'+str(e)[:240]) from e
        finally:
            with self.lock:
                self.state['busy']=False

    def _camera_args(self,meta=None):
        cal=self.state.get('calibration',{})
        if meta is None:meta=(self.frame or {}).get('meta',{})
        if cal.get('camera_serial') and meta.get('serial')!=cal['camera_serial']:
            raise ValueError('相机序列号不匹配，请在视觉标定页切换相机')
        if cal.get('resolution') and cal['resolution']!=meta.get('resolution'):
            raise ValueError('拍摄分辨率与标定记录不一致')
        args = {'link6_from_camera':cal['link6_from_camera']} if cal.get('link6_from_camera') else {}
        if 'vision_offsets_deg' in cal:
            args['vision_offsets_deg']=cal['vision_offsets_deg']
        return args

    def _planning_args(self):
        args=dict(tool_m=getattr(self.session,'tool_m',None))
        if self.robot_frame:
            # Camera extrinsics are tied to their own capture fit. All base-frame
            # targets, including side views, use the installed arm for IK and FK.
            args['vision_offsets_deg']=list(self.robot_frame['offsets_deg'])
        elif 'vision_offsets_deg' in self.state.get('calibration',{}):
            offsets=self._camera_args()['vision_offsets_deg']
            if offsets is None:
                raise ValueError('联合标定缺少关节修正量')
            multiview.vision_bias(offsets)
            args['vision_offsets_deg']=list(offsets)
        return args

    @staticmethod
    def _verify_model(reply, args):
        if (reply.get('vision_offsets_deg')!=args.get('vision_offsets_deg') or
            ('vision_offsets_deg' in args and reply.get('path_frame')!='encoder')):
            raise ValueError('规划器未确认相同的联合标定和编码器轨迹，需更新本机规划服务')

    def _invalidate(self):
        self.preview=None
        self.view_preview=None
        self.input_path=None
        self.executed=None
        self.closed_ack=False
        self.cycle=None
        self.state.update(candidates=[],selected_candidate=None,plan=None,view_plan=None,run={'stage':'idle'})
        self.state['images']={'grasps':False}

    def _check_frame(self):
        if not self.frame:raise ValueError('请先拍摄')
        return self.frame['capture_id']

    def _check_capture_pose(self,q):
        if self.frame and self.frame['meta']['serial']!=self.state['calibration']['camera_serial']:
            raise ValueError('相机序列号与这套手眼标定不匹配')
        saved=self.frame.get('robot_q') if self.frame else None
        if saved is None:raise ValueError('这张快照没有实测关节位置，请停稳后重新拍摄')

    def _fresh_scene(self):
        self._check_frame()
        return {'ok':True}

    def image(self,kind):
        if kind not in ('live','snapshot','overlay','grasps','heatmap'):raise ValueError('图像类型无效')
        if kind in ('grasps','heatmap'):
            cid=self._check_frame()
            if not self.state['images'].get(kind):raise ValueError('抓姿图像尚未生成')
            return self._file(cid+'/'+kind+'.jpg').read_bytes()
        if kind=='live':
            try:
                meta=json.loads((self.data/'live.json').read_text(encoding='utf8'))
                if 'meta' in meta:meta=meta['meta']
                if not 0<=time.monotonic()-meta['received_monotonic_s']<1:
                    raise ValueError('相机画面已过期，请重新连接')
                return (self.data/'live.jpg').read_bytes()
            except FileNotFoundError:pass
            # Do not queue live requests behind expensive segmentation.
            if self.camera.lock.locked():
                p=self.data/'live.jpg'
                if p.is_file():return p.read_bytes()
                raise ValueError('相机处理图像中')
            result=self.camera.call('live',timeout=5)
            value=result.get('path') or result.get('image') or result.get('file') or 'live.jpg'
        else:
            self._check_frame()
            value=self.frame.get('overlay') if kind=='overlay' else self.frame.get('image')
            if not value:raise ValueError('图像尚未生成')
        return self._file(value).read_bytes()

    def cloud(self,view='all'):
        with self.lock:
            if view in (None,'','all'):
                return copy.deepcopy(self.cloud_data)
            data=(getattr(self,'cloud_views',None) or {}).get(view)
            if not data: raise ValueError('该视角点云尚不可用')
            return copy.deepcopy(data)

    def _load_cloud(self,epoch=None):
        if getattr(self,'views',None) and self._mv().get('mode','single')!='single':
            return self._load_group_cloud(epoch)
        return self._load_single_cloud(epoch)

    def _load_single_cloud(self,epoch=None):
        cid=self._check_frame();target_id=self.state['selected']
        q=self.frame.get('robot_q') if self.frame else None
        result=self.camera.call('cloud',capture_id=cid,target_id=target_id)
        value=result.get('path') or result.get('json') or result.get('cloud_json')
        d=json.loads(self._file(value).read_text(encoding='utf8')) if value else result
        cloud_data=dict(points=d.get('points',d.get('xyz',[])),colors=d.get('colors',d.get('rgb',[])),
            target=d.get('target',[]),frame='camera',units='m',capture_id=cid,target_id=target_id)
        if q is not None:
            try:
                pose=self.grasp.call('camera_frame',q_rad=q,calibration={'confirmed':True},**self._camera_args())
                cloud_data.update(base_from_camera=pose['base_from_camera'],
                    base_frame='base_link',capture_q=q,base_frame_error='')
            except (ValueError,KeyError) as exc:
                cloud_data['base_frame_error']='未取得拍摄时基座变换：'+str(exc)
        else:
            cloud_data['base_frame_error']='拍摄时没有配对的实测关节位置'
        with self.lock:
            if epoch is not None:self._current(epoch)
            self.cloud_data=cloud_data

    def _load_group_cloud(self,epoch=None):
        import numpy as np
        views=getattr(self,'views',None) or {}
        main=views.get('main')
        if not isinstance(main,dict) or not main.get('capture'):
            raise ValueError('请先拍摄主视角')
        main_cap=main['capture']; main_pose=main.get('base_from_camera')
        gid=getattr(self,'group_id',None); mv=self._mv(); mode=mv.get('mode','single')
        if not main_pose:
            # Alignment is impossible without the measured pose; the main
            # camera-frame cloud stays usable and the reason is reported.
            self._set_fused_failure('多视角对齐需要拍摄时的实测关节位置'+
                (('：'+main.get('pose_error')) if main.get('pose_error') else ''))
            return self._load_single_cloud(epoch)
        specs=[]; skipped={}
        for role in multiview.expected_roles(mode):
            rec=views.get(role)
            if not rec: skipped[role]='未拍摄'; continue
            if rec.get('status')=='failed': skipped[role]=rec.get('error') or '识别失败'; continue
            if rec.get('selected') is None and role!='main': skipped[role]='尚未选择目标'; continue
            if not rec.get('base_from_camera'): skipped[role]=rec.get('pose_error') or '缺少实测位姿'; continue
            try:
                rgb,depth,mask=self._load_view_arrays(rec)
                if mask is None and rec.get('selected') is not None: raise ValueError('目标掩膜缺失')
                specs.append(dict(role=role,rgb=rgb,depth=depth,mask=mask,
                    intrinsics=rec['capture']['meta']['intrinsics'],
                    base_from_camera=rec.get('registered_camera',rec['base_from_camera'])))
            except (ValueError,OSError,KeyError) as exc:
                skipped[role]=str(exc)[:120]
        if not specs:
            self._set_fused_failure('没有可用于融合的有效视角')
            return
        fused=multiview.fuse_views(specs)
        sample=multiview.sample_display(fused,multiview.MAX_DISPLAY_POINTS)
        pts_cam=multiview.base_points_to_camera(sample['points'],main_pose)
        cloud_data=dict(points=pts_cam.tolist(),colors=sample['colors'].tolist(),
            target=sample['target'].astype(bool).tolist(),frame='camera',units='m',
            capture_id=main_cap['capture_id'],target_id=main.get('selected'),
            base_from_camera=main_pose,capture_q=main_cap.get('robot_q'),
            multiview=True,group_id=gid,mode=mode,voxel_size_m=fused['voxel_size_m'],
            target_voxel_size_m=fused['target_voxel_size_m'],voxel_policy=fused['voxel_policy'],
            views_used=list(fused['views_used']),per_view=fused['per_view'],
            points_total=int(len(fused['points'])),target_points=int(np.count_nonzero(fused['target'])),
            overlap_points=int(fused['overlap_points']),source_points=int(fused['source_points']),
            display_points=int(len(sample['points'])),view_mask=sample['view_mask'].astype(int).tolist(),
            skipped=skipped)
        cloud_views={}
        for spec in specs:
            vc=multiview.view_cloud(spec['rgb'],spec['depth'],spec['mask'],spec['intrinsics'],
                                    spec['base_from_camera'],spec['role'])
            chosen=multiview.sample_display(dict(points=vc['points'],colors=vc['colors'],target=vc['target']),
                                            multiview.MAX_DISPLAY_POINTS)
            cloud_views[spec['role']]=dict(points=multiview.base_points_to_camera(chosen['points'],main_pose).tolist(),
                colors=chosen['colors'].tolist(),target=chosen['target'].astype(bool).tolist(),
                frame='camera',units='m',capture_id=main_cap['capture_id'],
                target_id=views[spec['role']].get('selected'),base_from_camera=main_pose,
                capture_q=main_cap.get('robot_q'),multiview=True,view=spec['role'],group_id=gid,mode=mode,
                display_points=int(len(chosen['points'])),point_count=int(len(vc['points'])),
                target_points=int(np.count_nonzero(vc['target'])))
        summary=dict(fused_ok=True,fused_error='',fused_points=int(len(fused['points'])),
                     target_points=int(np.count_nonzero(fused['target'])),
                     overlap_points=int(fused['overlap_points']),views_used=list(fused['views_used']),
                     display_points=int(len(sample['points'])),voxel_size_m=float(fused['voxel_size_m']),
                     target_voxel_size_m=fused['target_voxel_size_m'],voxel_policy=fused['voxel_policy'])
        with self.lock:
            if epoch is not None:self._current(epoch)
            self.cloud_data=cloud_data; self.cloud_views=cloud_views; self.fused_summary=summary
            if gid:
                directory=self._group_dir()
                temporary=directory/('fused.'+secrets.token_hex(4)+'.tmp.npz')
                try:
                    np.savez(str(temporary),points_base=fused['points'],colors=fused['colors'],
                             target=fused['target'].astype(np.bool_),view_mask=fused['view_mask'],
                             voxel_size_m=np.float32(fused['voxel_size_m']),
                             target_voxel_size_m=np.float32(fused['target_voxel_size_m']))
                    os.replace(temporary,directory/'fused.npz')
                finally:
                    temporary.unlink(missing_ok=True)
            self._mv_sync()

    def _persist_group(self):
        """Write the self-describing offline replay group (never touches the calibration library)."""
        gid=getattr(self,'group_id',None); views=getattr(self,'views',None)
        if not gid or not isinstance(views,dict) or not views: return None
        import shutil
        directory=self._group_dir()
        mode=self._mv().get('mode','single')
        cal=self.state.get('calibration',{}) or {}
        summary=dict(getattr(self,'fused_summary',None) or {})
        manifest=dict(version=1,id=gid,mode=mode,updated=time.time(),
            roles=list(multiview.expected_roles(mode)),voxel_size_m=multiview.DEFAULT_VOXEL_SIZE_M,
            target_voxel_size_m=multiview.TARGET_VOXEL_SIZE_M,
            calibration=dict(id=cal.get('id'),name=cal.get('name'),source=cal.get('source'),
                             camera_serial=cal.get('camera_serial'),resolution=cal.get('resolution'),
                             link6_from_camera=cal.get('link6_from_camera'),
                             vision_offsets_deg=cal.get('vision_offsets_deg')),
            tool_m=getattr(self.session,'tool_m',None),views={},
            fused=dict(summary,file='fused.npz') if summary.get('fused_ok') and (directory/'fused.npz').is_file() else None)
        labels=multiview.role_labels(mode)
        for role,rec in views.items():
            if role not in multiview.ROLE_ORDER: continue
            cap=(rec or {}).get('capture') or {}
            if not cap: continue
            rdir=directory/role; rdir.mkdir(parents=True,exist_ok=True)
            meta=cap.get('meta',{}) or {}
            def copy_file(source,destination):
                try:
                    path=self._file(source)
                    if path.is_file(): shutil.copyfile(path,destination); return True
                except (ValueError,OSError): pass
                return False
            has_rgb=copy_file(cap.get('rgb'),rdir/'rgb.npy') if cap.get('rgb') else False
            has_depth=copy_file(cap.get('depth'),rdir/'depth.npy') if cap.get('depth') else False
            (rdir/'meta.json').write_text(json.dumps(meta,ensure_ascii=False),encoding='utf8')
            if cap.get('image'): copy_file(cap.get('image'),rdir/'rgb.jpg')
            if cap.get('overlay'): copy_file(cap.get('overlay'),rdir/'overlay.jpg')
            tid=rec.get('selected')
            info=next((m for m in rec.get('masks',[]) if str(m.get('id'))==str(tid)),None) if tid is not None else None
            has_mask=False
            if info and info.get('mask'): has_mask=copy_file(info['mask'],rdir/'mask.npy')
            manifest['views'][role]=dict(role=role,label=(rec.get('observation') or {}).get('label',labels.get(role,role)),
                observation=rec.get('observation'),
                capture_id=cap.get('capture_id'),frame_id=cap.get('frame_id'),
                time_unix_s=meta.get('time_unix_s'),color_timestamp_ms=meta.get('color_timestamp_ms'),
                robot_q=cap.get('robot_q'),base_from_camera=rec.get('base_from_camera'),
                registered_camera=rec.get('registered_camera'),registration=rec.get('registration'),
                pose_error=rec.get('pose_error',''),handeye_version=dict(id=cal.get('id'),name=cal.get('name')),
                camera_serial=meta.get('serial'),resolution=meta.get('resolution'),
                intrinsics=meta.get('intrinsics'),depth_units='m',
                rgb='rgb.npy' if has_rgb else None,depth='depth.npy' if has_depth else None,meta='meta.json',
                target_id=tid,area_px=(info or {}).get('area'),mask='mask.npy' if has_mask else None,
                status='ready' if (tid is not None and has_mask) else rec.get('status','captured'),
                error=rec.get('error',''),transfer=rec.get('transfer') if role!='main' else None)
        temporary=directory/('group.'+secrets.token_hex(4)+'.tmp')
        try:
            temporary.write_text(json.dumps(manifest,ensure_ascii=False,allow_nan=False),encoding='utf8')
            os.replace(temporary,directory/'group.json')
        finally:
            temporary.unlink(missing_ok=True)
        return manifest

    def _capture_side(self,obj,epoch):
        import numpy as np
        role=obj.get('role')
        mv=self._mv(); mode=mv.get('mode','single')
        roles=multiview.expected_roles(mode)
        if mode=='single' or role not in roles or role=='main':
            raise ValueError('当前采集模式不支持补拍该视角')
        views=getattr(self,'views',None) or {}
        main=views.get('main')
        if not isinstance(main,dict) or main.get('selected') is None:
            raise ValueError('请先拍摄主视角并选择目标，再补拍')
        if not self.state.get('camera',{}).get('connected'):
            raise ValueError('请先连接相机')
        observation=obj.get('_observation')
        label=(observation or {}).get('label',multiview.role_labels(mode).get(role,role))
        with self.lock:
            self._current(epoch)
            mv['phase']='capturing_side'
            self.state.update(message='正在补拍'+label+'并投影主视角目标…')
        try:q,before=self._q()
        except ValueError:q=None
        expected=obj.get('_expected_q')
        if expected is not None and (q is None or _distance(q,expected)>.001):
            raise ValueError('未到达对应侧拍位，已保留原视角，请重新规划补拍')
        self._current(epoch)
        result=self.camera.call('capture')
        self._camera_args(result['meta'])
        if q is not None:
            try:
                after=self._pair_capture(q,before,result['meta'])
                if expected is not None and _distance(after,expected)>.001:q=None
            except ValueError:q=None
        if expected is not None and q is None:
            raise ValueError('拍摄时实测位姿不稳定，未计入融合')
        result['robot_q']=q;result['monotonic']=time.monotonic()
        result.setdefault('capture_id',result.get('id'))
        result.setdefault('image',result.get('rgb_jpg',result.get('rgb_image')))
        self._current(epoch)
        pose,pose_error=self._camera_pose(q)
        rec=dict(capture=result,masks=[],selected=None,base_from_camera=pose,pose_error=pose_error,observation=observation,
                 status='captured',error='',transfer=None)
        try:
            if pose is None: raise ValueError('侧视图没有可用的实测位姿：'+pose_error)
            if not main.get('base_from_camera'): raise ValueError('主视角缺少实测位姿，无法投影目标')
            main_rgb,main_depth,main_mask=self._load_view_arrays(main)
            if main_mask is None: raise ValueError('主视角目标掩膜缺失，请重新选择目标')
            main_cloud=multiview.view_cloud(main_rgb,main_depth,main_mask,
                main['capture']['meta']['intrinsics'],main['base_from_camera'],'main')
            target_base=main_cloud['points'][main_cloud['target']].astype(np.float64)
            previous={k:v['base_from_camera'] for k,v in views.items() if k!=role and
                      v.get('base_from_camera') and v.get('status')!='failed'}
            duplicate=multiview.duplicate_view(pose,previous,multiview.target_center(target_base))
            if duplicate:
                other=(views[duplicate].get('observation') or {}).get('label',multiview.role_labels(mode)[duplicate])
                # Do not let a manual mask edit turn a duplicate into a valid view.
                raise DuplicateView(f'{label}与{other}观察位置重复，未计入融合。请换个观察位置再补拍')
            from view_registration import register
            self._progress(epoch,'capture_side',label+'正在与主视角配准')
            side_rgb,side_depth,_=self._load_view_arrays(rec)
            aligned,info=register(
                (main_rgb,main_depth,main['capture']['meta']['intrinsics'],main['base_from_camera']),
                (side_rgb,side_depth,result['meta']['intrinsics'],pose),main_mask)
            self._current(epoch)
            if info['method']!='handeye':
                corrected={k:views[k].get('registered_camera',raw) for k,raw in previous.items()}
                duplicate=multiview.duplicate_view(aligned,corrected,multiview.target_center(target_base))
                if duplicate:
                    other=(views[duplicate].get('observation') or {}).get('label',multiview.role_labels(mode)[duplicate])
                    raise DuplicateView(f'{label}配准后与{other}视角重复，未计入融合')
            rec.update(registered_camera=aligned.tolist(),registration=info)
            prompt=multiview.side_prompt_points(target_base,aligned,side_depth,result['meta']['intrinsics'])
            if not prompt['points']:
                raise ValueError('主视角目标投影到'+label+'后没有可见点（可能被遮挡或未入镜）')
            points=[{'x':int(u),'y':int(v),'label':1} for u,v in prompt['points']]
            res=self.camera.call('prompt',capture_id=result['capture_id'],points=points,box=prompt['box'],target_id=None)
            self._current(epoch)
            rec['masks']=[dict(t,area=t.get('area_px'),bbox=t.get('bbox_xyxy'),
                               depth_m=t.get('depth_median_m')) for t in res.get('targets',[])]
            rec['selected']=res.get('selected',res.get('target_id'))
            if res.get('overlay'): result['overlay']=res['overlay']
            rec['transfer']=dict(prompt_points=len(prompt['points']),visible=int(prompt['visible']),
                                 projected=int(prompt['projected']),box=prompt['box'])
            if rec['selected'] is None: raise ValueError('SAM 未返回有效目标掩膜')
        except DuplicateView:
            raise
        except Exception as exc:
            rec['status']='failed'; rec['error']=str(exc)[:240]; rec['masks']=[]; rec['selected']=None
        with self.lock:
            self._current(epoch)
            self.views=views
            views[role]=rec
            self._mv_sync()
        try:
            self._load_cloud(epoch)
        except Exception as exc:
            with self.lock:
                if self.epoch!=epoch: raise
                self._set_fused_failure('融合失败：'+str(exc)[:200])
        with self.lock:
            self._current(epoch)
            self._persist_group()
            self._mv_sync()
            ok=rec.get('selected') is not None
            if ok:
                message=label+'补拍完成，融合点云 '+str((self.fused_summary or {}).get('fused_points',0))+' 点（体素）'
                self.state.update(stage='selected',error='',message=message)
            else:
                message=label+'补拍未成功：'+str(rec.get('error') or '')+'；已保留主视角，可重试或直接使用单视角抓姿'
                self.state.update(stage='selected',error='',message=message)
            self.state['multiview']['last_side_error']='' if ok else str(rec.get('error') or '')
        return

    def _set_mode(self,obj):
        mode=obj.get('mode')
        if mode not in multiview.MODES: raise ValueError('未知采集模式')
        with self.lock:
            mv=self._mv()
            if mv.get('mode','single')==mode: return {'ok':True,'state':self.view()}
            if self.state.get('busy'): raise ValueError('视觉处理进行中，请稍候')
            if self.session.view(0).get('busy'): raise ValueError('请先停止当前运动再修改视觉任务')
            self.epoch+=1
            self._invalidate()
            self._clear_collection(clear_frame=True)
            self.cloud_data={}
            mv['mode']=mode
            names={'single':'单视角','dual':'双视角','triple':'三视角'}
            self.state.update(error='',message='已切换到%s采集，请重新拍摄'%names[mode],
                stage='camera' if self.state.get('camera',{}).get('connected') else 'disconnected',plan=None)
            self._mv_sync()
            return {'ok':True,'state':self.view()}

    def _set_view(self,obj):
        role=obj.get('role')
        with self.lock:
            if self.state.get('busy'): raise ValueError('视觉处理进行中，请稍候')
            if self.session.view(0).get('busy'): raise ValueError('请先停止当前运动再修改视觉任务')
            views=getattr(self,'views',None) or {}
            if role not in views or not views[role].get('capture'):
                raise ValueError('该视角尚未拍摄')
            if role==getattr(self,'active_role','main'):
                return {'ok':True,'state':self.view()}
            self._save_active_view()
            self.active_role=role
            rec=views[role]
            self.frame=rec['capture']
            self.state.update(frame=self._frame_summary(self.frame),masks=copy.deepcopy(rec.get('masks',[])),
                              selected=rec.get('selected'))
            self.epoch+=1
            self._invalidate()
            label=(rec.get('observation') or {}).get('label',multiview.role_labels(self._mv().get('mode','single')).get(role,'视角'))
            self.state.update(stage='selected' if rec.get('selected') is not None else 'captured',error='',
                              message='正在编辑'+label+'；修改掩膜后请切回主视角再生成抓姿')
            self._mv_sync()
            return {'ok':True,'state':self.view()}

    def submit(self,action,obj):
        if action=='calibration':return self.calibrate(obj)
        if action=='view_plan':return self.plan_view(obj)
        if action=='view_execute':return self.execute_view(obj)
        if action=='stop':
            with self.lock:
                self.epoch+=1
                self.view_preview=None;self.state['view_plan']=None
                self.preview=None
                self.executed=None;self.closed_ack=False;self.cycle=None
                self.state.update(plan=None,error='',run={'stage':'stopped'},
                                  message='已取消视觉任务；运动停止由当前页面发送',stage='stopped')
            return {'ok':True}
        if action=='execute':return self.execute(obj)
        if action=='close':return self.close_gripper(obj)
        if action=='mode':return self._set_mode(obj)
        if action=='view':return self._set_view(obj)
        if action not in ('engine','connect','disconnect','capture','capture_side','segment','select','predict','plan'):
            raise ValueError('未知视觉操作')
        with self.lock:
            if self.state['busy']:raise ValueError('视觉处理进行中，请稍候')
            if self.session.view(0).get('busy'):
                raise ValueError('请先停止当前运动再修改视觉任务')
            if action=='engine':
                engine=obj.get('engine')
                if engine not in ('GraspNet','HGGD'):raise ValueError('未知抓姿模型')
                if self.state['engine']!=engine:
                    self.epoch+=1
                    self._invalidate()
                    stage=('selected' if self.state['selected'] is not None else 'segmented' if self.state['masks']
                           else 'captured' if self.frame else 'camera' if self.state['camera'].get('connected') else 'disconnected')
                    self.state.update(engine=engine,stage=stage,error='',message='已切换到 SAM + '+engine,
                                      diagnostics={},rejected={},job_id=None)
                return dict(ok=True,state=self.view())
            if action=='predict' and obj.get('engine',self.state.get('engine'))!=self.state.get('engine'):
                raise ValueError('模型已切换，请重新生成抓姿')
            if action=='capture_side':
                mv=self._mv(); allowed=[r for r in multiview.expected_roles(mv.get('mode','single')) if r!='main']
                if mv.get('mode','single')=='single' or obj.get('role') not in allowed:
                    raise ValueError('当前采集模式不支持补拍该视角')
                if not self.state.get('camera',{}).get('connected'):
                    raise ValueError('请先连接相机')
                if 'plan_id' in obj:
                    plan=self.view_preview
                    if (not plan or plan['id']!=obj['plan_id'] or plan['role']!=obj['role']
                            or not plan.get('uploaded')):
                        raise ValueError('侧拍计划已失效，请重新规划')
                    obj=dict(role=plan['role'],_expected_q=plan['nodes'][-1]['q'],_observation=plan.get('observation'))
                else:
                    obj=dict(role=obj['role'])
            self.epoch+=1
            epoch=self.epoch
            self._job=secrets.token_hex(8)
            self.state.update(busy=True,error='',stage=action,job_id=self._job)
            if action in ('capture','capture_side','segment','select','disconnect') or action=='predict' and 'candidate' not in obj:
                self._invalidate()
            if action in ('capture','capture_side','segment','select','predict','plan','disconnect'):
                self.preview=None
                self.state['plan']=None
        def run():
            try:
                self._action(action,obj,epoch)
            except Exception as exc:
                with self.lock:
                    if epoch==self.epoch:self.state.update(error=str(exc)[:500],message=str(exc)[:500],
                                                          failed_stage=self.state['stage'],stage='error')
            finally:
                with self.lock:self.state['busy']=False
        threading.Thread(target=run,daemon=True).start()
        return dict(ok=True,job_id=self._job)

    def _current(self,epoch):
        if self.epoch!=epoch:raise ValueError('视觉任务已取消')

    def _progress(self,epoch,stage,message):
        with self.lock:
            self._current(epoch)
            self.state.update(stage=stage,message=message)

    def _action(self,action,obj,epoch):
        if action=='connect':
            result=self.camera.call('start_camera')
            with self.lock:
                self._current(epoch)
                self.state.update(camera=dict(result,connected=True),stage='camera',message='相机已连接')
            return
        if action=='disconnect':
            self.camera.call('stop_camera')
            with self.lock:
                self._invalidate();self.cloud_data={};self.cloud_views={}
                self._clear_collection(clear_frame=True)
                self.state.update(camera={'connected':False},frame=None,masks=[],selected=None,stage='disconnected')
            return
        if action=='capture':
            # Vision remains usable without a robot; only real planning requires the paired pose.
            try:q,before=self._q()
            except ValueError:q=None
            result=self.camera.call('capture')
            if q is not None:
                try:
                    self._pair_capture(q,before,result['meta'])
                except ValueError:q=None
            result['robot_q']=q;result['monotonic']=time.monotonic()
            with self.lock:
                self._current(epoch);self._invalidate();self.frame=result
                self.frame.setdefault('capture_id',result.get('id'))
                self.frame.setdefault('image',result.get('rgb_jpg',result.get('rgb_image')))
                self.state.update(frame=self._frame_summary(self.frame),masks=[],selected=None,
                                  stage='captured',message='已冻结 RGB-D，请分割并选择目标')
                gid=secrets.token_hex(8)
                self.views={'main':dict(capture=self.frame,masks=[],selected=None,base_from_camera=None,
                                        pose_error='',status='captured',error='')}
                self.active_role='main';self.group_id=gid
                self.group_dir=self._group_root()/gid
                self.cloud_views={};self.fused_summary={}
                self._mv_sync()
            pose,pose_error=self._camera_pose(q)
            with self.lock:
                self._current(epoch)
                self.views['main']['base_from_camera']=pose
                self.views['main']['pose_error']=pose_error
            self._load_cloud(epoch)
            with self.lock:
                self._current(epoch)
                self._mv_sync()
                self._persist_group()
            return
        if action=='capture_side':
            self._capture_side(obj,epoch)
            return
        cid=self._check_frame()
        if action in ('segment','select'):
            if obj.get('frame_id',cid)!=cid:raise ValueError('画面已更换')
            if action=='select':
                kwargs={'capture_id':cid}
                if 'target_id' in obj:kwargs['target_id']=obj['target_id']
                else:kwargs.update(x=obj.get('x'),y=obj.get('y'))
                result=self.camera.call('select',**kwargs)
            elif 'merge_ids' in obj:
                result=self.camera.call('merge',capture_id=cid,target_ids=obj['merge_ids'])
            elif obj.get('points') or obj.get('box'):
                points=[[p['x'],p['y'],p['label']] if isinstance(p,dict) else p for p in obj.get('points',[])]
                result=self.camera.call('prompt',capture_id=cid,points=points,box=obj.get('box'),
                                        target_id=self.state['selected'])
            else:result=self.camera.call('segment_auto',capture_id=cid)
            previous=self.state.get('selected')
            with self.lock:
                self._current(epoch);self._invalidate()
                if 'targets' in result:
                    self.state['masks']=[dict(t,area=t.get('area_px'),bbox=t.get('bbox_xyxy'),
                                              depth_m=t.get('depth_median_m')) for t in result['targets']]
                self.state['selected']=result.get('selected',result.get('target_id'))
                if result.get('overlay'):self.frame['overlay']=result['overlay']
                message='已合并并选中目标 '+str(self.state['selected']) if 'merge_ids' in obj else '已更新目标掩膜'
                self.state.update(stage='selected' if self.state['selected'] else 'segmented',message=message)
                self._save_active_view()
                if (action=='segment' or str(self.state['selected'])!=str(previous)) and getattr(self,'active_role','main')=='main':
                    # Target changed on the main view: side-view masks and fused
                    # results for the old target are stale and are retired.
                    self._drop_side_views()
                self._mv_sync()
            self._load_cloud(epoch)
            with self.lock:
                self._current(epoch)
                self._persist_group()
            return
        if action=='predict':
            if 'candidate' in obj:
                chosen=next((c for c in self.state['candidates'] if str(c['id'])==str(obj['candidate'])),None)
                if obj['candidate'] is not None and chosen is None:raise ValueError('抓姿已失效，请重新生成')
                with self.lock:
                    self._current(epoch)
                    self.preview=None;self.executed=None;self.closed_ack=False;self.cycle=None
                    self.state.update(selected_candidate=chosen['id'] if chosen else None,plan=None,stage='predicted',
                                      message='已选择抓姿，可规划接近路径' if chosen else '已恢复显示全部抓姿',run={'stage':'idle'})
                return
            if getattr(self,'active_role','main')!='main':
                raise ValueError('请先切回主视角再生成抓姿')
            target=next((m for m in self.state['masks'] if m['id']==self.state['selected']),None)
            if target is None:raise ValueError('请先选择目标掩膜，再生成抓姿')
            mask_path=self._file(target.get('mask'))
            if mask_path.parent.name!=cid:raise ValueError('目标掩膜不属于当前冻结画面')
            engine=self.state.get('engine','GraspNet')
            worker=self.hggd if engine=='HGGD' else self.grasp
            self._progress(epoch,'predict','正在为所选目标计算 '+engine+' 三维抓姿')
            inp=self._file(cid+'/rgb.npy').parent
            views=getattr(self,'views',None) or {}
            cloud_views=getattr(self,'cloud_views',None) or {}
            ready=[role for role in multiview.expected_roles(self._mv().get('mode','single'))
                   if role in views and views[role].get('selected') is not None
                   and views[role].get('status')!='failed' and views[role].get('base_from_camera') is not None
                   and role in cloud_views]
            fused_path=None
            if getattr(self,'group_id',None) and (getattr(self,'fused_summary',None) or {}).get('fused_ok'):
                candidate_path=self._group_dir()/'fused.npz'
                if candidate_path.is_file(): fused_path=candidate_path
            multiview_ready=len(ready)>=2 and fused_path is not None
            tool_m=getattr(self.session,'tool_m',None)
            inference=dict(tool_m=tool_m,max_opening_mm=getattr(self.session,'max_opening_mm',DEFAULT_OPENING_MM),
                           **self._camera_args())
            if engine=='HGGD' and multiview_ready:
                payload=[]
                for role in ready:
                    rec=views[role]; cap=rec['capture']
                    info=next(m for m in rec['masks'] if str(m.get('id'))==str(rec.get('selected')))
                    payload.append(dict(role=role,capture_id=cap.get('capture_id'),
                                        capture_dir=wsl_path(self._file(cap['rgb']).parent),
                                        mask_path=wsl_path(self._file(info['mask'])),
                                        q_rad=cap.get('robot_q'),registered_camera=rec.get('registered_camera')))
                inferred=worker.call('infer',views=payload,**inference)
            elif engine=='GraspNet' and multiview_ready:
                inferred=worker.call('infer',capture_dir=wsl_path(inp),mask_path=wsl_path(mask_path),
                    q_rad=self.frame.get('robot_q'),multiview_path=wsl_path(fused_path),**inference)
            else:
                inferred=worker.call('infer',capture_dir=wsl_path(inp),mask_path=wsl_path(mask_path),
                                         q_rad=self.frame.get('robot_q'),**inference)
            candidates=inferred.get('candidates',[])
            if candidates:
                from grasp_geometry import FrozenModel
                boxes=FrozenModel().boxes
                for c in candidates:
                    if c.get('tcp_grasp',{}).get('matrix'):
                        c['contact_preview']=contact_preview(c,boxes,tool_m)
            with self.lock:
                self._current(epoch)
                self.input_path=inp
                self.preview=None
                for i,c in enumerate(candidates):
                    c['id']=str(c.get('id',i))
                    cg=c.get('camera_grasp',{})
                    c['camera_rotation']=cg.get('rotation')
                    c['camera_translation']=cg.get('translation_m')
                stats=inferred.get('stats',{})
                if isinstance(stats,dict):
                    stats=dict(stats,multiview_used=bool(engine=='HGGD' and multiview_ready or
                                                         engine=='GraspNet' and multiview_ready))
                self.state.update(candidates=candidates,selected_candidate=None,plan=None,stage='predicted',
                    engine=engine,images=inferred.get('images',{}),source_commit=inferred.get('source_commit'),
                    diagnostics=stats,rejected=inferred.get('rejected',{}),
                    message=inferred.get('message','已生成 '+engine+' 抓姿') if candidates else self._rejection_message(inferred))
            return
        if action=='plan':
            if getattr(self,'active_role','main')!='main':
                raise ValueError('请先切回主视角再规划抓取路径')
            phase=obj.get('phase','approach')
            if phase not in ('approach','lift'):raise ValueError('抓取阶段无效')
            if phase=='lift' and (obj.get('confirm_grip') is not True or not self.closed_ack):
                raise ValueError('先闭合夹爪并确认物体已夹持')
            candidate=next((x for x in self.state['candidates'] if str(x['id'])==str(obj.get('candidate_id'))),None)
            if candidate is None:raise ValueError('请先选择抓姿')
            model=self._planning_args()
            q,_=self._q()
            if phase=='approach':self._check_capture_pose(q);self._fresh_scene()
            elif not self.executed or _distance(q,self.executed['nodes'][-1]['q'])>.001:
                raise ValueError('实机已离开本次抓取位置')
            if phase=='approach':
                vertical=obj.get('vertical',False)
                if type(vertical) is not bool:
                    raise ValueError('竖直抓取选项无效')
                self._progress(epoch,'planning_path','正在规划到目标正上方，再沿基座 −Z 直线下降' if vertical else
                               'cuRobo 正在比较原始抓姿、180° 等效朝向和不同倾角的关节行程')
                cycle=self.planner.call('plan',timeout=180,q_rad=q,return_q=self.frame['robot_q'],
                                        candidates=[candidate],fixed_pose=False,vertical=vertical,**model)
                self._current(epoch)
                if cycle.get('ok') is not True:
                    raise ValueError(cycle.get('message','抓取轨迹规划未成功'))
                segments=cycle.get('segments',[])
                if len(segments)!=4:raise ValueError('原版规划没有返回完整的四阶段轨迹')
                if cycle.get('selected_candidate_rank')!=1:
                    raise ValueError('规划返回的抓姿与选择不一致')
                raw=candidate.get('tcp_grasp',{}).get('matrix')
                chosen=cycle.get('selected_candidate',{})
                actual=chosen.get('tcp_grasp',{}).get('matrix')
                center=grasp_depth.contact(candidate)[0] if raw else None
                if cycle.get('vertical',False) is not vertical:
                    raise ValueError('规划器返回的抓取方式不一致，请重启本机规划服务')
                if vertical:
                    pre=chosen.get('tcp_pregrasp',{}).get('matrix')
                    if not raw or not pre or not actual or not pre[2][3]>actual[2][3]:
                        raise ValueError('竖直接近点未位于抓取点上方')
                    verify_pose(raw,pre,cycle.get('flip_deg',0),vertical=True,center=center)
                if raw:
                    verify_pose(raw,actual,cycle.get('flip_deg',0),vertical=vertical,center=center)
                    if candidate.get('depth_profile') or 'approach_m' in candidate:
                        # Recompute the goal independently of the worker's reported depth.
                        from grasp_geometry import FrozenModel
                        tcp=np.asarray(actual,dtype=float)
                        options=grasp_depth.target_options(candidate,tcp[:3,:3],FrozenModel().boxes,
                            grasp_depth.finger_offset(model.get('tool_m')))
                        if options[0][2]:raise ValueError(options[0][2])
                        fit=next((info for point,info,conflict in options if not conflict and
                                  np.allclose(point,tcp[:3,3],rtol=0,atol=1e-6)),None)
                        if fit is None:
                            raise ValueError('规划终点偏离视觉抓取点，未生成执行路径。请核对规划服务版本。')
                        chosen['depth_fit']=fit
                cycle['candidate_id']=candidate['id']
                selected_segments=segments[:2]
            else:
                cycle=self.cycle
                if not cycle or cycle.get('candidate_id')!=candidate['id']:
                    raise ValueError('没有对应的原路抬升计划，请重新规划接近')
                selected_segments=cycle['segments'][2:]
            self._verify_model(cycle,model)
            factor=speed_factor(obj.get('speed_scale',1.))
            nodes=scale_nodes(convert_segments(selected_segments),factor)
            self._current(epoch)
            self._progress(epoch,'checking_scene','MoveIt 正在核对发送轨迹')
            check=self.planner.call('validate_nodes',timeout=180,nodes=nodes,
                                    depth_profile=candidate.get('depth_profile'),**model)
            self._verify_model(check,model)
            if check.get('clear') is not True:
                raise ValueError(check.get('message','发送轨迹未通过原版 MoveIt 碰撞检查'))
            if _distance(q,nodes[0]['q'])>START_TOLERANCE:
                raise ValueError('实测起点与本阶段轨迹不一致，请重新规划')
            symmetry=dict(rotation_deg=cycle.get('flip_deg',0),tilt_deg=cycle.get('tilt_deg',0),
                          wrist_limit_deg=cycle.get('max_j6_delta_deg',120))
            with self.lock:
                self._current(epoch)
                self.cycle=cycle
                self.preview=dict(id=secrets.token_hex(16),phase=phase,start=q,nodes=nodes,
                                  created=time.monotonic(),candidate_id=candidate['id'],check=check,speed_scale=factor,
                                  symmetry=symmetry,model=model)
                self.state.update(plan=dict(id=self.preview['id'],phase=phase,speed_scale=factor,duration=nodes[-1]['t_us']/1e6,
                    frames=[dict(t=n['t_us']/1e6,q=n['q'],block=n['block']) for n in nodes],check=check,
                    vision_offsets_deg=model.get('vision_offsets_deg'),
                    symmetry=symmetry,fixed_pose=False,vertical=cycle.get('vertical',False),motion_cost=cycle.get('motion_cost'),
                    route_score=cycle.get('route_score'),score_terms=cycle.get('score_terms'),
                    planner=(cycle.get('stages') or [{}])[0].get('planner'),
                    depth_fit=cycle.get('selected_candidate',{}).get('depth_fit'),
                    tcp_matrix=cycle.get('selected_candidate',{}).get('tcp_grasp',{}).get('matrix'),
                    stages=cycle.get('stages',[])),path_check=check,
                    selected_candidate=candidate['id'],stage='planned',
                    message='规划完成，点击“'+('张开并执行接近' if phase=='approach' else '执行抬升并返回拍照位')+'”')

    @staticmethod
    def _rejection_message(result):
        counts=result.get('rejected',{})
        labels=(('input','抓姿候选'),('rej_width','开口不符'),
                ('rej_score','低分'),('rej_floor_z','低于桌面'),
                ('rej_xy_bounds','超出原工作区'),('rej_tilt','接近方向不符'))
        details=['%s %s'%(label,counts[key]) for key,label in labels if counts.get(key)]
        return result.get('message') if result.get('calibrated') is False else '没有通过原版筛选的抓姿'+('：'+'；'.join(details)+'。统计类别可重叠。' if details else '，请检查相机深度。')

    def execute(self,obj):
        with self.lock:
            if self.state['busy']:raise ValueError('视觉处理尚未完成')
            p=copy.deepcopy(self.preview)
            epoch=self.epoch
            if not p or p['id']!=obj.get('plan_id'):raise ValueError('计划已失效，请重新规划')
            if p.get('model')!=self._planning_args():
                raise ValueError('工具或标定已变化，请重新规划')
            self.state['busy']=True
        try:
            q,_=self._q()
            if _distance(q,p['start'])>START_TOLERANCE:raise ValueError('实机起点已改变，请重新规划')
            if p['phase']=='approach':
                self._check_capture_pose(q);self._fresh_scene()
            self._current(epoch)
            if p['phase']=='approach':self.session.gripper_command(obj['generation'],'open')
            self._current(epoch)
            result=self.session.plan_program_nodes(obj['generation'],p['start'],p['nodes'])
            with self.lock:
                self._current(epoch)
                self.executed=p;self.preview=None
                self.state.update(stage='uploaded',run={'stage':'uploaded','phase':p['phase']})
            return dict(result,target=p['nodes'][-1]['q'])
        finally:
            with self.lock:self.state['busy']=False

    def plan_view(self,obj):
        """Plan the next lateral observation pose and its vendor-checked path."""
        import numpy as np
        if not isinstance(obj,dict) or set(obj)!={'speed_scale'}:
            raise ValueError('侧视规划参数无效')
        factor=speed_factor(obj['speed_scale'])
        with self.lock:
            if self.state['busy']:raise ValueError('视觉处理进行中，请稍候')
            if self.session.view(0).get('busy'):raise ValueError('请先停止当前运动再修改视觉任务')
            if getattr(self,'active_role','main')!='main':raise ValueError('请先切回主视角再规划自动补拍')
            mv=self._mv(); mode=mv.get('mode','single'); roles=multiview.expected_roles(mode)
            if mode=='single':raise ValueError('单视角无需自动补拍')
            if not self.state.get('camera',{}).get('connected'):raise ValueError('请先连接相机')
            views=getattr(self,'views',None) or {}; main=views.get('main') or {}
            if main.get('selected') is None or not main.get('base_from_camera'):
                raise ValueError('请先在主视角选择目标')
            # Raw records stay 'captured'. Readiness also depends on the selected
            # mask, as in the UI. Testing rec.status here kept scheduling left.
            missing=next((item['role'] for item in self._mv_sync()['views']
                          if item['role']!='main' and (item['status']!='ready' or not item['pose_ok'])),None)
            role=missing or 'main'
            label=multiview.role_labels(mode).get(role,role) if role!='main' else '主拍照位'
            q0=main.get('capture',{}).get('robot_q')
            if not isinstance(q0,list) or len(q0)!=6 or not all(isinstance(v,(int,float)) and math.isfinite(v) for v in q0):
                raise ValueError('主视角缺少可用的拍摄位')
            q0=np.asarray(q0,float)
            q,_=self._q()
            if role=='main' and _distance(q,q0.tolist())<=START_TOLERANCE:
                return dict(ok=True,done=True,message='已回到主拍照位，各视角已就绪')
            if role=='main':
                target=[0.,0.,0.]
            else:
                # Always use full-resolution main data, never the display sample
                # or a centre shifted by an already fused side view.
                rgb,depth,mask=self._load_view_arrays(main)
                if mask is None:raise ValueError('主视角目标掩膜缺失')
                vc=multiview.view_cloud(rgb,depth,mask,main['capture']['meta']['intrinsics'],main['base_from_camera'])
                target=multiview.target_center(vc['points'][vc['target']]).tolist()
            epoch=self.epoch
            self.state.update(busy=True,error='',stage='view_plan',message='正在规划到'+label+'的自动侧拍运动…')
            self.view_preview=None; self.state['view_plan']=None; self.preview=None; self.state['plan']=None
        try:
            fields=dict(start_q=q,speed_scale=factor,tool_m=getattr(self.session,'tool_m',None),role=role,
                        main_q=q0.tolist())
            if role=='main':fields.update(goal_q=q0.tolist())
            else:fields.update(target_xyz_m=target,main_camera=main['base_from_camera'],mode=mode,
                adaptive=any((v.get('observation') or {}).get('adaptive') for k,v in views.items()
                             if k not in ('main',role) and v.get('status')!='failed'),
                other_cameras={k:v['base_from_camera'] for k,v in views.items() if k not in ('main',role)
                               and v.get('base_from_camera') and v.get('status')!='failed'})
            fields.update(self._planning_args())
            res=self.planner.call('view_plan',timeout=300,**fields)
            if res.get('ok') is not True:raise ValueError(res.get('error') or '侧视观察位规划失败')
            self._verify_model(res,fields)
            check_view_motion(q,q0.tolist(),nodes=res['nodes'])
            observation=None
            if res.get('adaptive') and role!='main':
                side={'left':'左','right':'右'}[res['physical_side']]
                slot=1 if role=='left' else 2
                label=f"补拍{slot}（{side}侧 {res['angle_deg']:g}°）"
                observation=dict(label=label,adaptive=True,slot=slot,side=res['physical_side'],
                                 angle_deg=res['angle_deg'],diagonal_deg=res['diagonal_deg'],
                                 separation_deg=round(res['separation_deg'],1))
            elif role!='main' and res.get('angle_deg') is not None:
                label+=f"（{res['angle_deg']:g}°）"
            plan=dict(id=secrets.token_hex(16),role=role,label=label,start=list(q),main_q=q0.tolist(),observation=observation,
                      nodes=res['nodes'],speed_scale=factor,duration=res['duration'],created=time.monotonic())
            with self.lock:
                self._current(epoch)
                self.view_preview=plan
                self.state.update(busy=False,stage='view_planned',error='',
                    message='已规划到'+label+'的观察运动，%0.1f s'%res['duration'],
                    view_plan=dict(id=plan['id'],role=role,label=label,duration=res['duration'],speed_scale=factor,
                                   observation=observation))
            return dict(ok=True,view_plan=self.state['view_plan'])
        except Exception as exc:
            with self.lock:
                self.state.update(busy=False,error=str(exc)[:500],message=str(exc)[:500],stage='error',failed_stage='view_plan')
            raise
        finally:
            with self.lock:self.state['busy']=False

    def execute_view(self,obj):
        if not isinstance(obj,dict) or type(obj.get('plan_id')) is not str or type(obj.get('generation')) is not str:
            raise ValueError('侧拍执行参数无效')
        with self.lock:
            if self.state['busy']:raise ValueError('视觉处理尚未完成')
            p=copy.deepcopy(self.view_preview);epoch=self.epoch
            if not p or p['id']!=obj['plan_id']:raise ValueError('侧拍运动计划已失效，请重新规划')
            self.state['busy']=True
        try:
            q,_=self._q()
            if _distance(q,p['start'])>START_TOLERANCE:raise ValueError('实机起点已改变，请重新规划侧拍')
            check_view_motion(q,p['main_q'],nodes=p['nodes'])
            self._current(epoch)
            result=self.session.plan_program_nodes(obj['generation'],p['start'],p['nodes'])
            with self.lock:
                self._current(epoch)
                self.view_preview['uploaded']=True
                self.state.update(stage='view_uploaded',message='侧拍运动已上传')
            return dict(result,target=p['nodes'][-1]['q'])
        finally:
            with self.lock:self.state['busy']=False

    def close_gripper(self,obj):
        with self.lock:
            if self.state['busy']:raise ValueError('视觉任务进行中')
            p=self.executed
            if not p or p['phase']!='approach':raise ValueError('请先完成本次接近运动')
            if self.closed_ack:raise ValueError('本次闭爪命令已发送')
            self.state['busy']=True
            epoch=self.epoch
        try:
            q,_=self._q()
            if _distance(q,p['nodes'][-1]['q'])>START_TOLERANCE:raise ValueError('尚未到达本次抓取位置')
            self._current(epoch)
            result=self.session.gripper_command(obj['generation'],'close')
            with self.lock:
                if epoch!=self.epoch:
                    self.state['message']='闭合命令回执已到达，但本次任务已取消；不会继续抬升'
                    raise ValueError(self.state['message'])
                self.closed_ack=True
                self.state.update(run={'stage':'close_sent'},message='已发闭合命令，请确认物体已夹持再抬升')
            return result
        finally:
            with self.lock:self.state['busy']=False

    def close(self):
        self.camera.close(graceful=True);self.grasp.close();self.hggd.close();self.planner.close()
