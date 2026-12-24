"""SAM target selection with GraspNet or HGGD and a shared motion planner."""
import copy
import json
import math
import os
from pathlib import Path, PurePosixPath
import queue
import secrets
import subprocess
import threading
import time

from point_move import START_TOLERANCE, _distance
from hggd_trajectory import convert_segments, scale_nodes, speed_factor
from grasp_orientations import verify_pose

ROOT = Path(__file__).resolve().parents[1]
VISION = ROOT / 'vision'
SAM_PYTHON = Path(os.environ.get('AXIS_SAM_PYTHON', ROOT.parent / '.venv-sam2-gpu/Scripts/python.exe'))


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


class VisionService:
    def __init__(self, session):
        self.session=session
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
            selected_candidate=None,plan=None,run={'stage':'idle'},
            engine='GraspNet',images={'grasps':False},
            calibration={'confirmed':True,'mode':'eye_in_hand',
                         'camera_serial':'134722070637',
                         'source':'竞赛原手眼标定；用户确认相机支架与夹爪未变'})
        self.frame=None
        self.input_path=None
        self.cloud_data={}
        self.preview=None
        self.executed=None
        self.closed_ack=False
        self.cycle=None
        self._job=None

    @staticmethod
    def _wsl_user():
        # WSL deployment uses the locally configured Linux home, not the IPC user.
        try:
            r=subprocess.run(['wsl.exe','-d','Ubuntu-24.04','--exec','id','-un'],capture_output=True,
                timeout=5,creationflags=getattr(subprocess,'CREATE_NO_WINDOW',0))
            name=r.stdout.decode().strip()
            if name and name.replace('_','').replace('-','').isalnum():return name
        except (OSError,subprocess.TimeoutExpired):pass
        return os.environ.get('AXIS_WSL_USER', 'axis')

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

    def _invalidate(self):
        self.preview=None
        self.input_path=None
        self.executed=None
        self.closed_ack=False
        self.cycle=None
        self.state.update(candidates=[],selected_candidate=None,plan=None,run={'stage':'idle'})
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

    def cloud(self):
        with self.lock:return copy.deepcopy(self.cloud_data)

    def _load_cloud(self,epoch=None):
        cid=self._check_frame();target_id=self.state['selected']
        q=self.frame.get('robot_q') if self.frame else None
        result=self.camera.call('cloud',capture_id=cid,target_id=target_id)
        value=result.get('path') or result.get('json') or result.get('cloud_json')
        d=json.loads(self._file(value).read_text(encoding='utf8')) if value else result
        cloud_data=dict(points=d.get('points',d.get('xyz',[])),colors=d.get('colors',d.get('rgb',[])),
            target=d.get('target',[]),frame='camera',units='m',capture_id=cid,target_id=target_id)
        if q is not None:
            try:
                pose=self.grasp.call('camera_frame',q_rad=q,calibration={'confirmed':True})
                cloud_data.update(base_from_camera=pose['base_from_camera'],
                    base_frame='base_link',capture_q=q,base_frame_error='')
            except (ValueError,KeyError) as exc:
                cloud_data['base_frame_error']='未取得拍摄时基座变换：'+str(exc)
        else:
            cloud_data['base_frame_error']='拍摄时没有配对的实测关节位置'
        with self.lock:
            if epoch is not None:self._current(epoch)
            self.cloud_data=cloud_data

    def submit(self,action,obj):
        if action=='stop':
            with self.lock:
                self.epoch+=1
                self.preview=None
                self.executed=None;self.closed_ack=False;self.cycle=None
                self.state.update(plan=None,error='',run={'stage':'stopped'},
                                  message='已取消视觉任务；运动停止由当前页面发送',stage='stopped')
            return {'ok':True}
        if action=='execute':return self.execute(obj)
        if action=='close':return self.close_gripper(obj)
        if action not in ('engine','connect','disconnect','capture','segment','select','predict','plan'):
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
            self.epoch+=1
            epoch=self.epoch
            self._job=secrets.token_hex(8)
            self.state.update(busy=True,error='',stage=action,job_id=self._job)
            if action in ('capture','segment','select','disconnect') or action=='predict' and 'candidate' not in obj:
                self._invalidate()
            if action in ('capture','segment','select','predict','plan','disconnect'):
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
                self._invalidate();self.frame=None;self.cloud_data={}
                self.state.update(camera={'connected':False},frame=None,masks=[],selected=None,stage='disconnected')
            return
        if action=='capture':
            # Vision remains usable without a robot; only real planning requires the paired pose.
            try:q,_=self._q()
            except ValueError:q=None
            result=self.camera.call('capture')
            if q is not None:
                try:
                    after,_=self._q()
                    if _distance(q,after)>.001:q=None
                except ValueError:q=None
            result['robot_q']=q;result['monotonic']=time.monotonic()
            with self.lock:
                self._current(epoch);self._invalidate();self.frame=result
                self.frame.setdefault('capture_id',result.get('id'))
                self.frame.setdefault('image',result.get('rgb_jpg',result.get('rgb_image')))
                self.state.update(frame=dict(result,id=self.frame['capture_id'],width=result['meta']['resolution'][0],
                                  height=result['meta']['resolution'][1],timestamp=result['meta']['time_unix_s']),masks=[],selected=None,
                                  stage='captured',message='已冻结 RGB-D，请分割并选择目标')
            self._load_cloud(epoch)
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
            with self.lock:
                self._current(epoch);self._invalidate()
                if 'targets' in result:
                    self.state['masks']=[dict(t,area=t.get('area_px'),bbox=t.get('bbox_xyxy'),
                                              depth_m=t.get('depth_median_m')) for t in result['targets']]
                self.state['selected']=result.get('selected',result.get('target_id'))
                if result.get('overlay'):self.frame['overlay']=result['overlay']
                message='已合并并选中目标 '+str(self.state['selected']) if 'merge_ids' in obj else '已更新目标掩膜'
                self.state.update(stage='selected' if self.state['selected'] else 'segmented',message=message)
            self._load_cloud(epoch)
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
            target=next((m for m in self.state['masks'] if m['id']==self.state['selected']),None)
            if target is None:raise ValueError('请先选择目标掩膜，再生成抓姿')
            mask_path=self._file(target.get('mask'))
            if mask_path.parent.name!=cid:raise ValueError('目标掩膜不属于当前冻结画面')
            engine=self.state.get('engine','GraspNet')
            worker=self.hggd if engine=='HGGD' else self.grasp
            self._progress(epoch,'predict','正在为所选目标计算 '+engine+' 三维抓姿')
            inp=self._file(cid+'/rgb.npy').parent
            inferred=worker.call('infer',capture_dir=wsl_path(inp),mask_path=wsl_path(mask_path),tool_m=getattr(self.session,'tool_m',None),
                                     q_rad=self.frame.get('robot_q'))
            with self.lock:
                self._current(epoch)
                self.input_path=inp
                self.preview=None
                candidates=inferred.get('candidates',[])
                for i,c in enumerate(candidates):
                    c['id']=str(c.get('id',i))
                    cg=c.get('camera_grasp',{})
                    c['camera_rotation']=cg.get('rotation')
                    c['camera_translation']=cg.get('translation_m')
                self.state.update(candidates=candidates,selected_candidate=None,plan=None,stage='predicted',
                    engine=engine,images=inferred.get('images',{}),source_commit=inferred.get('source_commit'),
                    diagnostics=inferred.get('stats',{}),rejected=inferred.get('rejected',{}),
                    message=inferred.get('message','已生成 '+engine+' 抓姿') if candidates else self._rejection_message(inferred))
            return
        if action=='plan':
            phase=obj.get('phase','approach')
            if phase not in ('approach','lift'):raise ValueError('抓取阶段无效')
            if phase=='lift' and (obj.get('confirm_grip') is not True or not self.closed_ack):
                raise ValueError('先闭合夹爪并确认物体已夹持')
            candidate=next((x for x in self.state['candidates'] if str(x['id'])==str(obj.get('candidate_id'))),None)
            if candidate is None:raise ValueError('请先选择抓姿')
            q,_=self._q()
            if phase=='approach':self._check_capture_pose(q);self._fresh_scene()
            elif not self.executed or _distance(q,self.executed['nodes'][-1]['q'])>.001:
                raise ValueError('实机已离开本次抓取位置')
            if phase=='approach':
                self._progress(epoch,'planning_path','cuRobo 正在比较原始抓姿、180° 等效朝向和不同倾角的关节行程')
                cycle=self.planner.call('plan',timeout=180,q_rad=q,return_q=self.frame['robot_q'],
                                        candidates=[candidate],fixed_pose=False,tool_m=getattr(self.session,'tool_m',None))
                self._current(epoch)
                if cycle.get('ok') is not True:
                    raise ValueError(cycle.get('message','抓取轨迹规划未成功'))
                segments=cycle.get('segments',[])
                if len(segments)!=4:raise ValueError('原版规划没有返回完整的四阶段轨迹')
                if cycle.get('selected_candidate_rank')!=1:
                    raise ValueError('规划返回的抓姿与选择不一致')
                raw=candidate.get('tcp_grasp',{}).get('matrix')
                if raw:
                    actual=cycle.get('selected_candidate',{}).get('tcp_grasp',{}).get('matrix')
                    verify_pose(raw, actual, cycle.get('flip_deg',0))
                cycle['candidate_id']=candidate['id']
                selected_segments=segments[:2]
            else:
                cycle=self.cycle
                if not cycle or cycle.get('candidate_id')!=candidate['id']:
                    raise ValueError('没有对应的原路抬升计划，请重新规划接近')
                selected_segments=cycle['segments'][2:]
            factor=speed_factor(obj.get('speed_scale',1.))
            nodes=scale_nodes(convert_segments(selected_segments),factor)
            self._current(epoch)
            self._progress(epoch,'checking_scene','MoveIt 正在核对发送轨迹')
            check=self.planner.call('validate_nodes',timeout=180,nodes=nodes,
                                    depth_profile=candidate.get('depth_profile'),tool_m=getattr(self.session,'tool_m',None))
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
                                  symmetry=symmetry)
                self.state.update(plan=dict(id=self.preview['id'],phase=phase,speed_scale=factor,duration=nodes[-1]['t_us']/1e6,
                    frames=[dict(t=n['t_us']/1e6,q=n['q'],block=n['block']) for n in nodes],check=check,
                    symmetry=symmetry,fixed_pose=False,motion_cost=cycle.get('motion_cost'),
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
