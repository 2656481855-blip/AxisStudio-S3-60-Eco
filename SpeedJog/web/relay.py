"""Loopback workbench: automatic measured display, explicit motion and power."""
from pathlib import Path
import http.client
import http.server
import html
from functools import partial
import tempfile
import json
import math
import os
import re
import secrets
import socket
import subprocess
import sys
import threading
import time
import webbrowser
from urllib.parse import urlsplit, parse_qs

HERE = Path(__file__).resolve().parent
AXIS = HERE.parent.parent / 'AxisJog'
STUDIO = HERE.parent.parent / 'AxisStudio'
sys.dont_write_bytecode = True
sys.path.insert(0, str(AXIS))
sys.path.insert(0, str(HERE))  # Resolve SpeedJog/ipc_link before the older AxisJog helper.
import standby
from presses import Presses
from point_move import PointMoveMixin
from power_control import PowerControl
from ipc_link import startup_status, runtime_reset_status
from program_run import ProgramRunMixin, make_plan
from preflight import validate_segment
from vision_service import VisionService, ROBOT_FRAME
from tcp_profile import DEFAULT_OPENING_MM, checked_opening

ADDRESS = ('127.0.0.1', 8786)
ORIGIN = 'http://127.0.0.1:8786'
KEY = secrets.token_hex(32)
APP = {'app': 'SpeedJog', 'bench': False, 'automatic_motion_connect': False, 'automatic_observe': '--no-observe' not in sys.argv, 'workbench': 3}
SSH = ['ssh.exe' if os.name == 'nt' else 'ssh', '-T', '-F', 'none',
       '-b', '192.168.10.20', '-o', 'StrictHostKeyChecking=yes',
       '-o', 'UpdateHostKeys=no', '-o', 'ForwardAgent=no', '-o', 'ForwardX11=no',
       '-o', 'ConnectTimeout=5', '-o', 'NumberOfPasswordPrompts=1',
       'seuauto@192.168.10.10',
       'cd /home/seuauto/1009/AxisSpeedJog_20261222 && exec python3 -B -I ipc_link.py --session']
OBSERVE_SSH = SSH[:-1] + [SSH[-1].replace('--session', '--observe')]
POWER_SSH = SSH[:-1] + [SSH[-1].replace('--session', '--power')]
RESET_SSH = SSH[:-1] + [SSH[-1].replace('--session', '--reset')]
GRIPPER_SSH = {command: SSH[:-1] + [SSH[-1].replace('--session', option)]
               for command,option in (('open','--gripper-open'),('close','--gripper-close'))}
# Reinstalled C50: both the manual and vision clients use physical jaw intent.
# Keep the remote IPC command and its acknowledgement in controller convention.
GRIPPER_WIRE_COMMAND = {'open': 'close', 'close': 'open'}
ASSETS = {
    '/camera_library.js': (HERE / 'camera_library.js', 'text/javascript'),
    '/camera_library.css': (HERE / 'camera_library.css', 'text/css'),
    '/vision.js': (HERE / 'vision.js', 'text/javascript'),
    '/vision.css': (HERE / 'vision.css', 'text/css'),
    '/chrome.css': (HERE / 'chrome.css', 'text/css'),
    '/robot_speed.js': (HERE / 'robot_speed.js', 'text/javascript'),
    '/chrome.js': (HERE / 'chrome.js', 'text/javascript'),
    '/blocks.js': (HERE / 'blocks.js', 'text/javascript'),
    '/teach_book.js': (HERE / 'teach_book.js', 'text/javascript'),
    '/program.js': (HERE / 'program.js', 'text/javascript'),
    '/program_motion.js': (HERE / 'program_motion.js', 'text/javascript'),
    '/program.css': (HERE / 'program.css', 'text/css'),
    '/tcp_calibration_math.js': (HERE / 'tcp_calibration_math.js', 'text/javascript'),
    '/tcp_calibration.js': (HERE / 'tcp_calibration.js', 'text/javascript'),
    '/tcp_calibration.css': (HERE / 'tcp_calibration.css', 'text/css'),
    '/model.js': (STUDIO / 'model.js', 'text/javascript'),
    '/axis.css': (STUDIO / 'axis.css', 'text/css'),
    '/panel.css': (STUDIO / 'panel.css', 'text/css'),
    '/jog.css': (AXIS / 'jog.css', 'text/css'),
    '/speedjog.css': (HERE / 'speedjog.css', 'text/css'),
    '/speedjog.js': (HERE / 'speedjog.js', 'text/javascript'),
}


def observe(after=0):
    """GET only to the existing local measurement service, never to the robot."""
    h = http.client.HTTPConnection('127.0.0.1', 8781, timeout=.35)
    try:
        h.request('GET', '/jog')
        r = h.getresponse()
        m = re.search(rb'name="axis-key" content="([0-9A-Za-z_-]+)"', r.read(65536))
        if not m or r.status != 200:
            raise ValueError('本机实测服务未就绪')
        h.request('GET', '/api/state', headers={'X-Axis-Key': m[1].decode(),
                  'X-Axis-Client': secrets.token_hex(16), 'X-Axis-After': str(after)})
        r = h.getresponse()
        d = json.loads(r.read(32768))
        if r.status != 200 or not isinstance(d, dict):
            raise ValueError('本机实测服务未就绪')
        return d
    finally:
        h.close()


def numeric(values, count):
    return (isinstance(values, list) and len(values) == count and
            all(type(v) in (float, int) and math.isfinite(v) for v in values))


REASONS=('无','已松开','按住信号超时','通信中断','接近运动范围边界','接近奇异位形','反馈失效',
         '示教许可或驱动就绪中断','跟随偏差','指令顺序异常','控制周期超时',
         '持续操作超时','目标位置同步检查未通过','未确认停稳','当前位置未通过模型几何检查')
STARTUP_PHASES=('等待总线','检查停稳','等待故障复位后禁用','等待驱动准备就绪','等待驱动接通及 CSP',
                '等待六轴使能确认','使能完成','上电失败')
STARTUP_ISSUES=('无','阶段超时','通信或反馈异常','驱动状态异常','位置不同步','控制模式异常','总线发送失败')

def runtime_reset_available(controller):
    return (controller.get('runtime_reset_supported') is True and
            controller.get('startup_recoverable') is True and
            controller.get('startup_phase')==7 and controller.get('startup_issue')==2 and
            controller.get('startup_failed_from')==6)


def startup_message(controller):
    d=startup_status(controller)
    if not d or controller.get('initialized') is not False:return ''
    if d['startup_phase']==7:
        prefix=('运行就绪已中断：' if d['startup_failed_from']==6 else
                '上电未完成：'+STARTUP_PHASES[d['startup_failed_from']]+'；')
        if runtime_reset_available(controller):
            return prefix+STARTUP_ISSUES[d['startup_issue']]+'。点击“复位恢复”重新确认运行就绪；不会重新上电或继续旧运动。'
        return (prefix+STARTUP_ISSUES[d['startup_issue']]+
                '。请先点击“下电并结束进程”，确认后点击“重新上电”。')
    if d['startup_phase']<6:return '上电中：'+STARTUP_PHASES[d['startup_phase']]+'。'
    return ''


def fault_message(controller):
    reason=controller.get('reason',0)
    text=REASONS[reason] if type(reason) is int and 0<=reason<len(REASONS) else '未知原因'
    title='故障已锁定' if controller.get('locked') is True else '本次操作已停止' if reason in (2,3,11) else '点动被拒绝'
    return title+'：'+text+'（原因码 '+str(reason)+'）。'


class Observation:
    """One display-only SSH lifecycle. Never opens the motion owner socket."""
    def __init__(self, spawn=subprocess.Popen):
        self.lock = threading.Lock()
        self.spawn = spawn
        self.proc = self.latest = None
        self.received = 0.
        self.message = '点击顶部“连接实测”读取实机位置。'
        config = (AXIS / 'model_config.hpp').read_text(encoding='utf8')
        def values(name):
            found = re.search(r'constexpr double ' + name + r'\[6\]=\{([^}]+)\}', config)
            return [float(v) for v in found[1].split(',')]
        self.zero, self.signs = values('zero_deg'), values('signs')

    def start(self):
        self.message = '正在连接实测反馈通道。'
        try:
            kwargs = {'creationflags': subprocess.CREATE_NO_WINDOW} if os.name == 'nt' else {}
            self.proc = p = self.spawn(OBSERVE_SSH, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                       stderr=subprocess.DEVNULL, **kwargs)
            threading.Thread(target=self.read, args=(p,), daemon=True).start()
        except OSError:
            self.message = '只读 SSH 启动失败；检查 OpenSSH 和 SSH_ASKPASS。'

    def read(self, p):
        try:
            while True:
                line = p.stdout.readline(8193)
                if not line:break
                d = json.loads(line)
                if len(line)>8192 or not isinstance(d,dict) or d.get('protocol')!='SpeedJogObserve/1':
                    raise ValueError('只读状态格式错误')
                if d.get('phase')=='busy':
                    with self.lock:self.message = '旧版实测端口忙，已让出连接。'
                    return
                if d.get('phase')=='legacy':
                    if (set(d)!={'protocol','phase','q','sampled_us'} or not numeric(d['q'],6)
                        or any(abs(q)>=10 for q in d['q']) or type(d['sampled_us']) is not int
                        or not 0<d['sampled_us']<2**53):
                        raise ValueError('实测包无效')
                    with self.lock:
                        if self.latest and d['sampled_us']<=self.latest.get('sampled_us',0):
                            raise ValueError('实测采样时间无效')
                        self.latest, self.received = d, time.monotonic()
                    continue
                if d.get('phase')!='unavailable':
                    startup_status(d)
                    runtime_reset_status(d)
                    if (type(d.get('fresh')) is not bool or type(d.get('sampled_us')) is not int or
                        not 0<=d['sampled_us']<2**53 or not numeric(d.get('actual'),6) or
                        any(type(v) is not int or not -2**31<=v<2**31 for v in d['actual']) or
                        type(d.get('state')) is not int or type(d.get('reason')) is not int or
                        not numeric([d.get('age_ms')],1) or
                        any(type(d.get(k)) is not bool for k in ('ready','initialized','locked','session','communication_ready'))):
                        raise ValueError('只读状态验证失败')
                with self.lock:
                    self.latest, self.received = d, time.monotonic()
        except (OSError,ValueError,TypeError):
            pass
        finally:
            with self.lock:
                self.latest = None
                if '已让出' not in self.message:
                    self.message = '实测连接中断，请检查网线后点击“连接实测”。'
            self.close()

    def power(self):
        with self.lock:
            if self.proc is None or not self.latest or time.monotonic()-self.received >= .250:
                return None
            return self.latest.get('power')

    def view(self):
        with self.lock:
            d = self.latest
            if not d or time.monotonic()-self.received>.4:
                return {}, self.message if not d else '独立实测反馈已过期，方向键禁用。'
            if d.get('phase')=='legacy':
                age=(time.monotonic()-self.received)*1000.
                if not 0<=age<300:return {},'旧版位置反馈过期。'
                return dict(source='legacy-11002',q=d['q'],t=d['sampled_us'],age_ms=age,
                            controller=dict(legacy=True,communication_ready=True,state=0,reason=0,
                                            initialized=False,ready=False,locked=False,session=False,
                                            point_move=False)), 'test.out · 11002 仅提供关节位置，实机操作不可用。'
            if (d.get('phase')=='unavailable' or not d['fresh'] or
                    not 0<=d['age_ms']+(time.monotonic()-self.received)*1000<300):
                if d.get('phase')!='unavailable' and startup_status(d) and time.monotonic()-self.received<.3:
                    controller={k:d[k] for k in ('ready','initialized','locked','session','communication_ready','state','reason')}
                    controller.update(startup_status(d))
                    controller.update(runtime_reset_status(d))
                    if type(d.get('pid')) is int:controller['pid']=d['pid']
                    return dict(controller=controller),startup_message(controller)
                if self.proc is not None and not d.get('power'):
                    idle=standby.snapshot(self.zero,self.signs)
                    if idle:return idle
                return {}, '尚无新鲜的控制器数据。'
            if startup_message(d):message=startup_message(d)
            elif d['locked'] or d['state']==5:message=fault_message(d)
            elif not d['initialized'] or not d['ready']:message='控制器正在初始化；等待真实驱动状态就绪。'
            elif d['session']:message='控制器已有点动会话。'
            else:message='控制器已就绪，按住方向键即可点动。'
            out = {'controller': {k:d[k] for k in ('ready','initialized','locked','session','communication_ready','state','reason')}}
            out['controller'].update(startup_status(d))
            out['controller'].update(runtime_reset_status(d))
            out['controller']['point_move'] = d.get('point_move') is True
            out['controller']['program_move'] = d.get('program_move') is True
            if type(d.get('pid')) is int:
                out['controller']['pid'] = d['pid']
            age = d['age_ms']+(time.monotonic()-self.received)*1000
            if d['fresh'] and 0<=age<300:
                q=[math.radians((v*360/(1<<19)-z)/sign) for v,z,sign in zip(d['actual'],self.zero,self.signs)]
                out.update(q=q,t=d['sampled_us'],age_ms=age)
            return out, message

    def close(self):
        p = self.proc
        self.proc = None
        if p:
            try:p.stdin.close()
            except (OSError,ValueError):pass
            Session.reap(p)


TOOL_FILE=HERE.parent/'run'/'active_tcp.json'

def checked_tool(data):
    if data is None:return None
    if isinstance(data,dict) and set(data)=={'id','max_opening_mm'} and data['id']=='model-gripper':
        return dict(id='model-gripper',max_opening_mm=checked_opening(data['max_opening_mm']))
    if (not isinstance(data,dict) or set(data)-{'calibration_id','max_opening_mm'}!={'id','name','tcp_mm'} or
        not isinstance(data['id'],str) or not re.fullmatch(r'tcp-[a-zA-Z0-9_-]{1,64}',data['id']) or
        not isinstance(data['name'],str) or not 1<=len(data['name'].strip())<=32 or
        not data['name'].isprintable() or not isinstance(data['tcp_mm'],list) or len(data['tcp_mm'])!=3 or
        any(type(x) not in (int,float) or not -sys.float_info.max<=x<=sys.float_info.max for x in data['tcp_mm'])):
        raise ValueError('请检查工具名称和法兰坐标 XYZ（mm）')
    tool=dict(id=data['id'],name=data['name'].strip(),tcp_mm=list(map(float,data['tcp_mm'])))
    if 'max_opening_mm' in data:
        tool['max_opening_mm']=checked_opening(data['max_opening_mm'])
    if 'calibration_id' in data:
        key=data['calibration_id']
        if not isinstance(key,str) or not re.fullmatch(r'[0-9a-f]{20}',key):
            raise ValueError('工具关联的联合标定编号无效')
        tool['calibration_id']=key
    return tool

class Session(PowerControl, PointMoveMixin, ProgramRunMixin, Presses):
    jog_max_speed = 40
    validate_segment = staticmethod(validate_segment)
    def __init__(self, spawn=subprocess.Popen, observer=observe, observation=None,
                 reset_run=subprocess.run, gripper_run=subprocess.run, power_run=subprocess.run):
        self.init_power(power_run, POWER_SSH)
        self.lock = threading.Condition()
        self.spawn, self.observer = spawn, observer
        self.observation = observation
        self.reset_run = reset_run
        self.reset_pending = False
        self.gripper_run = gripper_run
        self.gripper_pending = False
        self.proc = self.latest = self.owner = None
        self.generation = secrets.token_hex(12)
        self.token = self.sequence = 0
        self.received = 0.
        self.expired = {}
        self.phase = 'disconnected'
        self.message = '等待连接实机反馈。'
        self._owner_pid=None
        self._owner_sample=0
        self._fault_message=''
        self.clear_program()
        self.tool=None
        self.max_opening_mm=DEFAULT_OPENING_MM
        self.tool_m=None
        self.tool_revision=''

    def set_tool(self,tool):
        self.max_opening_mm=(tool or {}).get('max_opening_mm',DEFAULT_OPENING_MM)
        # The built-in tool keeps the controller's own TCP.
        if tool and tool['id']=='model-gripper':tool=None
        self.tool=tool
        self.tool_m=None if tool is None else tuple(v/1000. for v in tool['tcp_mm'])
        self.program_planner=partial(make_plan,tool_m=self.tool_m)
        self.validate_segment=partial(validate_segment,tool_m=self.tool_m)
        self.tool_revision=secrets.token_hex(12)

    def apply_tool(self,body,vision,path=TOOL_FILE):
        if set(body)!={'revision','tool'}:raise ValueError('工具参数无效')
        tool=checked_tool(body['tool'])
        with vision.lock,self.lock:
            if body['revision']!=self.tool_revision:raise ValueError('当前工具已变化，请刷新页面')
            # calibration_id records provenance. The flange-frame TCP is independent of camera selection.
            if (vision.state['busy'] or self.power_pending or self.reset_pending or self.gripper_pending
                or self.owner or self._validating_point or self._held_point or self._held_program):
                raise ValueError('运动或规划正在进行，请停稳后再切换工具')
            if self.proc is not None:self._point_idle(self.generation)
            path.parent.mkdir(exist_ok=True)
            with tempfile.NamedTemporaryFile(dir=path.parent,mode='w',encoding='utf8',delete=False) as fp:
                tmp=Path(fp.name)
                json.dump(tool,fp,allow_nan=False)
                fp.flush();os.fsync(fp.fileno())
            try:os.replace(tmp,path)
            finally:tmp.unlink(missing_ok=True)
            self.disconnect('工具已切换，旧轨迹已清除。')
            self.set_tool(tool)
            vision.epoch+=1
            vision._invalidate()
            vision.state.update(stage=('captured' if vision.frame else 'camera' if vision.state['camera'].get('connected') else 'disconnected'),
                                error='',message='工具已切换，请重新生成抓姿')
            return dict(ok=True,tool=tool,revision=self.tool_revision)

    def _fault_observation(self):
        observed,_=self.observation.view() if self.observation is not None else ({},'')
        c=observed.get('controller',{})
        if (not numeric(observed.get('q'),6) or type(observed.get('t')) is not int or observed['t']<=0 or
                type(observed.get('age_ms')) not in (int,float) or not 0<=observed['age_ms']<300 or
                type(c.get('pid')) is not int or c['pid']<=1 or c.get('communication_ready') is not True or
                not (c.get('locked') is True or c.get('state')==5) or type(c.get('session')) is not bool):
            return None
        return observed

    def _owner_fault(self):
        observed=self._fault_observation()
        if (not observed or self.proc is None or observed['controller']['pid']!=self._owner_pid or
                observed['t']<max(self._owner_sample,(self.latest or {}).get('t',0))):return None
        return observed

    def _point_feedback(self, generation):
        sample=super()._point_feedback(generation)
        fault=self._owner_fault()
        if fault:raise ValueError(fault_message(fault['controller'])+'请先显式复位。')
        return sample

    def reconnect_observer(self, generation):
        with self.lock:
            previous = self.observation
            if (previous is None or generation != self.generation or self.power_pending or self.proc is not None or
                    self.owner is not None or self.reset_pending or self.gripper_pending or
                    self.phase not in ('disconnected', 'error')):
                raise ValueError('请等待点动会话结束')
            if previous.view()[0].get('q'):
                raise ValueError('实测已在线')
            if time.monotonic() < getattr(self, '_retry_at', 0):
                raise ValueError('正在重连实测，请稍候')
            self._retry_at = time.monotonic() + 5.
            self.observation = Observation(spawn=previous.spawn)
            self.observation.start()
        previous.close()

    def close_observer(self, generation):
        with self.lock:
            previous = self.observation
            if (previous is None or generation != self.generation or self.power_pending or self.proc is not None or
                    self.owner is not None or self.reset_pending or self.gripper_pending or
                    self.phase not in ('disconnected','error')):
                raise ValueError('请先结束点动会话')
            self.observation = Observation(spawn=previous.spawn)
            self._retry_at = 0
            self.generation = secrets.token_hex(12)
        previous.close()

    def enter(self, generation):
        with self.lock:
            if generation != self.generation:
                raise ValueError('页面会话已变化，请重新读取状态')
            if self.power_pending or self.proc is not None or self.reset_pending or self.gripper_pending:
                raise ValueError('已有点动连接，请先断开')
            if self.observation is not None:
                measured=self.observation.view()[0]
                if measured.get('source') in ('preop-diagnostic','legacy-11002'):
                    raise ValueError('当前仅提供位置诊断')
                if measured.get('controller',{}).get('locked') or measured.get('controller',{}).get('state')==5:
                    raise ValueError(fault_message(measured['controller'])+'请先显式复位。')
            else:measured={}
            self._owner_pid=measured.get('controller',{}).get('pid')
            self._owner_sample=measured.get('t',0)
            self._fault_message=''
            self.generation = secrets.token_hex(12)
            self.latest = self.owner = None
            self.clear_program()
            self.token = self.sequence = 0
            self.expired = {}
            self.phase = 'connecting'
            self.message = '正在连接点动通道；仅建立软件运行许可，不上伺服电。'
            try:
                # Passwords are obtained by OpenSSH/SSH_ASKPASS, never by this server.
                kwargs = {}
                if os.name == 'nt' and os.environ.get('SSH_ASKPASS'):
                    kwargs['creationflags'] = subprocess.CREATE_NO_WINDOW
                command=SSH if self.tool_m is None else SSH[:-1]+[SSH[-1]+' '+' '.join(map(repr,self.tool_m))]
                self.proc = p = self.spawn(command, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                           stderr=subprocess.DEVNULL, **kwargs)
            except OSError:
                self.phase = 'error'
                self.message = '无法启动 SSH。请确认 Windows OpenSSH 和本机认证方式。'
                raise ValueError(self.message)
            threading.Thread(target=self.reader, args=(p,), daemon=True).start()
            threading.Thread(target=self.watch, args=(p,), daemon=True).start()

    def reset_fault(self, generation):
        with self.lock:
            if generation != self.generation:
                raise ValueError('页面会话已变化，请重新读取状态')
            if self.power_pending or self.reset_pending or self.gripper_pending or self._validating_point:
                raise ValueError('电源、规划或其他操作进行中，请稍候')
            controller=(self.observation.view()[0] if self.observation is not None else {}).get('controller',{})
            if (controller.get('initialized') is False and controller.get('startup_phase')==7
                    and not runtime_reset_available(controller)):
                raise ValueError(startup_message(controller))
            observed=self._owner_fault() if self.proc is not None else self._fault_observation()
            if not observed:raise ValueError('需要同一控制器的新鲜故障或拒绝反馈')
            if self.proc is None and observed['controller']['session'] is not False:
                raise ValueError('其他点动会话尚未释放')
            if self.proc is not None and (self.owner is not None or not self.latest or
                    self.latest['state'] not in (1,5) or not 0<=time.monotonic()-self.received<.080):
                raise ValueError('仍有运动或未确认的会话，不能复位')
            pid=observed['controller']['pid'];original_proc=self.proc
            self.reset_pending = True
        try:
            if original_proc is not None:
                anchor=observed;last_t=observed['t'];until=time.monotonic()+2.
                while True:
                    with self.lock:
                        if self.generation!=generation or self.proc is not original_proc or self.power_pending or self.owner is not None:
                            raise ValueError('会话已变化，本次复位已取消')
                        current=self._owner_fault()
                        if not current or current['controller']['pid']!=pid or (self.latest or {}).get('state') not in (1,5):
                            raise ValueError('故障反馈已变化，本次复位已取消')
                        if current['t']<last_t:raise ValueError('故障采样时间倒退')
                        last_t=current['t']
                        if max(abs(a-b) for a,b in zip(current['q'],anchor['q']))>4*2*math.pi/(1<<19):anchor=current
                        if current['t']-anchor['t']>=100000:
                            self.disconnect(fault_message(current['controller']),error=True)
                            generation=self.generation;observed=current;break
                        if time.monotonic()>=until:raise ValueError('尚未确认停稳，请稍后复位')
                        self.lock.wait(.025)
                until=time.monotonic()+2.
                while True:
                    with self.lock:
                        if self.generation!=generation or self.proc is not None or self.power_pending:
                            raise ValueError('会话已变化，本次复位已取消')
                        current=self._fault_observation()
                        if not current or current['controller']['pid']!=pid:
                            raise ValueError('控制器已变化，本次复位已取消')
                        if current['t']>observed['t'] and current['controller']['session'] is False:break
                        if time.monotonic()>=until:raise ValueError('点动通道尚未释放，请稍后复位')
                        self.lock.wait(.025)
            with self.lock:
                current=self._fault_observation()
                if (self.generation!=generation or self.proc is not None or self.power_pending or not current or
                        current['controller']['pid']!=pid or current['controller']['session'] is not False):
                    raise ValueError('会话或控制器已变化，本次复位已取消')
            kwargs = {'creationflags': subprocess.CREATE_NO_WINDOW} if os.name == 'nt' else {}
            command=RESET_SSH[:-1]+[RESET_SSH[-1]+' '+str(pid)]
            completed = self.reset_run(command, stdin=subprocess.DEVNULL, stdout=subprocess.PIPE,
                                       stderr=subprocess.DEVNULL, timeout=10, **kwargs)
            if len(completed.stdout)>4096:raise ValueError('无效复位回执')
            result = json.loads(completed.stdout)
            if type(result) is not dict or type(result.get('ok')) is not bool:
                raise ValueError('无效复位回执')
            if completed.returncode != 0 or not result['ok']:
                raise ValueError(str(result.get('error') or '控制器拒绝解除故障锁'))
            with self.lock:
                # Do not update a newer browser session if it changed in flight.
                if generation != self.generation:
                    raise ValueError('会话已变化；请读取最新状态，勿重复请求')
                self.generation = secrets.token_hex(12)
                self.phase = 'disconnected'
                self._fault_message=''
                self.message = '复位回执已收到，等待新实测反馈；未发送运动。'
                return dict(ok=True,generation=self.generation)
        except (subprocess.TimeoutExpired,OSError):
            raise ValueError('解除故障锁回执未收到；请读取实测状态，不会自动重试')
        finally:
            with self.lock:self.reset_pending = False

    def gripper_ready(self):
        """Caller holds the session lock; observation is display-only readiness."""
        if (self.power_pending or self.owner is not None or self.reset_pending or self.gripper_pending or
                self._validating_point is not None or self.phase=='connecting'):
            return False
        observed, _ = self.observation.view() if self.observation is not None else ({}, '')
        controller=observed.get('controller',{})
        if (not observed.get('q') or controller.get('ready') is not True or
            controller.get('locked') is not False or controller.get('state') not in (0,1)):
            return False
        if self.proc is None:
            return self.phase in ('disconnected','error') and controller.get('session') is False
        return (self.proc.poll() is None and self.latest is not None and
                time.monotonic()-self.received<.080 and self.latest['state']==1 and
                self.latest['stationary'] is True and self.latest['token']==self.token)

    def gripper_command(self,generation,command):
        with self.lock:
            if generation!=self.generation:raise ValueError('页面会话已变化，请重新读取状态')
            if type(command) is not str or command not in GRIPPER_WIRE_COMMAND:raise ValueError('只允许张开或闭合')
            wire = GRIPPER_WIRE_COMMAND[command]
            if not self.gripper_ready():raise ValueError('需要新鲜就绪反馈、未锁定且机械臂已停稳')
            self.gripper_pending=True
        try:
            kwargs={'creationflags':subprocess.CREATE_NO_WINDOW} if os.name=='nt' else {}
            completed=self.gripper_run(GRIPPER_SSH[wire],stdin=subprocess.DEVNULL,stdout=subprocess.PIPE,
                                       stderr=subprocess.DEVNULL,timeout=10,**kwargs)
            if len(completed.stdout)>4096:raise ValueError('无效夹爪回执')
            result=json.loads(completed.stdout)
            if type(result) is not dict or type(result.get('ok')) is not bool:raise ValueError('无效夹爪回执')
            if completed.returncode!=0 or not result['ok']:
                raise ValueError(str(result.get('error') or '夹爪指令未确认；不会自动重试'))
            if (set(result)!={'ok','command','output'} or result['command']!=wire or
                type(result['output']) is not int or not 0<=result['output']<=255):
                raise ValueError('夹爪回执与请求不匹配；不会自动重试')
            return dict(result, command=command)
        except (subprocess.TimeoutExpired,OSError):
            raise ValueError('夹爪回执未收到；不会自动重试，请核实现场状态')
        finally:
            with self.lock:self.gripper_pending=False

    def watch(self, p):
        began = time.monotonic()
        while True:
            time.sleep(.04)
            with self.lock:
                if self.proc is not p:
                    return
                now = time.monotonic()
                if self.latest and now - self.received > .100:
                    fault=self._owner_fault()
                    if fault:self._fault_message=fault_message(fault['controller'])
                    self.disconnect(self._fault_message or '专用点动反馈超时，连接已关闭。需显式重新进入。', error=True)
                    return
                if not self.latest and now - began > 25:
                    self.disconnect('SSH 认证或控制器反馈超时。请检查认证及现场运行层。', error=True)
                    return

    def reader(self, p):
        previous = 0
        expected_tool=self.tool_m
        message = 'SSH 连接失败或中断。请检查主机密钥、登录认证和现场运行层；不会自动重连。'
        try:
            while True:
                line = p.stdout.readline(4097)
                if not line:
                    if expected_tool is not None:message='工控机未确认工具 TCP，请检查控制器版本和连接。'
                    break
                if len(line) > 4096 or not line.endswith(b'\n'):
                    raise ValueError('点动反馈格式无效')
                d = json.loads(line)
                if expected_tool is not None:
                    if (not isinstance(d,dict) or d.get('protocol')!='AxisTool/1' or
                            not numeric(d.get('xyz_m'),3) or d['xyz_m']!=list(expected_tool)):
                        raise ValueError('工控机未确认当前工具 TCP，未开放运动')
                    expected_tool=None
                    continue
                if isinstance(d,dict) and d.get('protocol')=='AxisProgram/1':
                    if (set(d)!={'protocol','program_id','nodes','ok'} or d['ok'] is not True or
                            type(d['program_id']) is not int or not 0<d['program_id']<2**53 or
                            type(d['nodes']) is not int or not 2<=d['nodes']<=4097):
                        raise ValueError('程序校验回执格式错误')
                    with self.lock:
                        if self.proc is not p:return
                        self._program_ack=(d['program_id'],d['nodes'])
                        self.lock.notify_all()
                    continue
                if not isinstance(d, dict) or d.get('protocol') != 'AxisJog/1':
                    raise ValueError('点动协议不匹配')
                if d.get('phase'):
                    message = ('旧 test.out / estun_teach_controller 仍占用总线，拒绝进入。'
                               if d['phase'] == 'legacy' else '专用点动运行层未就绪，未建立运动通道。')
                    break
                if (set(d)-{'point_move','program_move'} != {'protocol', 't', 'token', 'state', 'reason', 'stationary', 'q', 'xyz', 'rate'}
                    or type(d.get('point_move',False)) is not bool
                    or type(d.get('program_move',False)) is not bool
                    or type(d['t']) is not int or not previous < d['t'] < 2**53
                    or type(d['token']) is not int or not 0 <= d['token'] < 2**53
                    or type(d['state']) is not int or d['state'] not in range(6)
                    or type(d['reason']) is not int or d['reason'] not in range(15)
                    or type(d['stationary']) is not bool or not numeric(d['q'], 6)
                    or not numeric(d['xyz'], 3) or not numeric([d['rate']], 1) or d['rate'] < 0):
                    raise ValueError('点动反馈验证失败')
                with self.lock:
                    if self.proc is not p:
                        return
                    if not previous and (d['token'] or d['state'] not in (0, 1, 5)):
                        raise ValueError('点动起始状态异常')
                    previous = d['t']
                    self.latest, self.received = d, time.monotonic()
                    self.phase = 'connected'
                    self.message = '等待现场许可。' if d['state'] == 0 else ''
                    if d['state'] == 5:
                        self.owner = self._held_point = self._pending_point = self._validating_point = None
                        self._held_program=self._pending_program=None
                        fault=self._owner_fault()
                        self._fault_message=fault_message(fault['controller'] if fault else d)
                        self.disconnect(self._fault_message,error=True)
                        return
                    self.lock.notify_all()
        except (OSError, ValueError, TypeError, KeyError) as e:
            message = str(e) if isinstance(e, ValueError) else '点动连接中断，需现场核实状态。'
        finally:
            with self.lock:
                if self.proc is p:
                    fault=self._owner_fault()
                    if fault:self._fault_message=fault_message(fault['controller'])
                    if self._fault_message:message=self._fault_message
                    self.disconnect(message, error=True)

    def disconnect(self, message='点动已断开 · 仅显示实测位置。', error=False):
        with self.lock:
            p = self.proc
            if p is not None:
                try:
                    if self.owner:
                        self.write(3, 0, 0, 0, 1, 0)
                    p.stdin.close()
                except (OSError, ValueError):
                    pass
            self.proc = self.owner = self.latest = None
            self._owner_pid=None;self._owner_sample=0
            self._held_point = self._pending_point = self._validating_point = None
            self.clear_program()
            self.generation = secrets.token_hex(12)
            self.phase = 'error' if error else 'disconnected'
            self.message = message
            self.lock.notify_all()
            if p is not None:
                threading.Thread(target=self.reap, args=(p,), daemon=True).start()

    @staticmethod
    def reap(p):
        try:
            p.wait(timeout=.4)
        except subprocess.TimeoutExpired:
            p.terminate()
            try:
                p.wait(timeout=1)
            except subprocess.TimeoutExpired:
                p.kill()

    def apply(self, obj):
        with self.lock:
            if self.proc is None or self.proc.poll() is not None:
                raise ValueError('运动连接尚未就绪或已中断')
            if obj.get('op') not in ('start', 'keep', 'stop'):
                raise ValueError('无效点动操作')
            if obj['op']!='stop' and self.gripper_pending:
                raise ValueError('正在等待夹爪回执，暂不能点动')
            if obj['op']!='stop' and self._validating_point is not None:
                raise ValueError('正在规划或上传程序，请稍候')
            if obj['op']!='stop' and (self.reset_pending or self._owner_fault()):
                raise ValueError('点动已被拒绝或正在复位')
            if obj['op'] == 'stop' and set(obj) != {'op', 'id', 'generation'}:
                raise ValueError('停止参数错误')
            if obj['op'] != 'stop' and (not self.latest or
                (obj['op'] == 'start' and not self.latest['stationary']) or
                (obj['op'] == 'keep' and self.latest['state'] not in (1, 2))):
                raise ValueError('专用点动控制器尚未就绪')
            try:
                super().apply(obj)
                if obj['op'] == 'stop' and self.owner is None:
                    self._held_point = None
                    self._held_program = None
                    # Stop can arrive before its HTTP start. Presses.apply
                    # has tombstoned that id; no new token will appear.
                    return self.token
            except OSError:
                self.disconnect('点动写入中断，未重试。请现场确认停止。', error=True)
                raise ValueError(self.message)

    def view(self, after):
        with self.lock:
            if self.latest:
                self.lock.wait_for(lambda: not self.latest or self.latest['t'] != after, .040)
                if self.latest and time.monotonic() - self.received < .080:
                    d = self.latest
                    fault=self._owner_fault()
                    if fault:
                        self._fault_message=fault_message(fault['controller'])
                        return dict(fault,bench=False,live=True,source='speedjog-owner',generation=self.generation,
                            session=self.phase,state=5,reason=fault['controller'].get('reason',0),token=d['token'],
                            busy=bool(self.owner),stationary=False,rate=d['rate'],gripper_pending=self.gripper_pending,
                            gripper_ready=False,message=self._fault_message,program_slots_left=max(0,8-self._program_count))
                    return dict(d, bench=False, live=True, source='speedjog-owner',
                                generation=self.generation, session=self.phase,
                                program_slots_left=max(0,8-self._program_count),
                                busy=bool(self.owner) or d['token'] != self.token,
                                gripper_pending=self.gripper_pending,gripper_ready=self.gripper_ready(),
                                message=self.message, age_ms=(time.monotonic()-self.received)*1000)
            generation, phase, message = self.generation, self.phase, self.message
            gripper_pending,gripper_ready=self.gripper_pending,self.gripper_ready()
        # Dedicated motion feedback never falls back to 8781 while attached.
        s = {}
        if phase in ('disconnected', 'error') and self.observation is None:
            try:
                s = self.observer(after if after < 10**12 else 0)
            except (OSError, ValueError, TypeError, http.client.HTTPException):
                pass
        out = dict(bench=False, live=False, source='local-readonly', state=-1,
                   stationary=False, token=0, busy=False, reason=0, rate=0, t=0,
                   gripper_pending=gripper_pending,gripper_ready=gripper_ready,
                   generation=generation, session=phase, message=message)
        if self.observation is not None:
            observed, diagnostic = self.observation.view()
            out['controller'] = observed.get('controller', {})
            if phase in ('disconnected', 'error'):
                out['message'] = (message+' ' if phase=='error' else '')+diagnostic
                controller = out['controller']
                out.update(state=controller.get('state', -1), reason=controller.get('reason', 0))
                if observed.get('q'):
                    out.update(observed,source=observed.get('source','speedjog-observe'))
                    return out
        if (s.get('fresh') is True and type(s.get('count')) is int and
            type(s.get('age')) in (int, float) and 0 <= s['age'] < .35 and
            numeric(s.get('q'), 6) and numeric(s.get('tcp'), 6)):
            out.update(state=0, t=s['count'], q=s['q'], xyz=s['tcp'][:3], age_ms=s['age']*1000)
        return out


def page(route='program',profile=None):
    if route=='teach':route='jog'
    original = (STUDIO / 'index.html').read_text(encoding='utf8')
    brand = original[original.index('<div class="brand">'):original.index('<div class="deviceName">')]
    stage = original[original.index('<main id="stage">'):original.index('</main>')+7]
    if route not in ('jog','teach','program','points','calibration','camera','vision'):
        raise ValueError('unknown view')
    template = 'camera_library.html' if route == 'camera' else 'vision.html' if route == 'vision' else 'speedjog.html' if route == 'jog' else 'program.html'
    chrome = (HERE / 'chrome.html').read_text(encoding='utf8').replace('@brand@', brand)
    meta='<meta name="axis-tool" content="'+html.escape(json.dumps(profile))+'">' if profile else ''
    return (HERE / template).read_text(encoding='utf8').replace('@chrome@', chrome).replace(
        '@page@', route).replace('@stage@', stage).replace('@key@', KEY).replace('</head>',meta+'</head>').encode()


class Web(http.server.BaseHTTPRequestHandler):
    protocol_version = 'HTTP/1.1'
    disable_nagle_algorithm = True

    def log_message(self, *args):
        pass

    def local(self):
        return self.client_address[0] == ADDRESS[0] and self.headers.get_all('Host') == [ORIGIN[7:]]

    def authenticated(self, post=False):
        origins = self.headers.get_all('Origin', [])
        return (self.local() and self.headers.get_all('X-Axis-Key') == [KEY] and
                (origins == [ORIGIN] if post else origins in ([], [ORIGIN])))

    def reply(self, data, status=200, mime='application/json'):
        if not isinstance(data, bytes):
            data = json.dumps(data, ensure_ascii=False, allow_nan=False).encode()
        self.send_response(status)
        self.send_header('Content-Type', mime + '; charset=utf-8')
        self.send_header('Content-Length', str(len(data)))
        self.send_header('Cache-Control', 'no-store')
        self.send_header('X-Content-Type-Options', 'nosniff')
        self.send_header('Content-Security-Policy', "default-src 'none'; script-src 'self'; style-src 'self' 'unsafe-inline'; img-src 'self' data: blob:; connect-src 'self'; frame-ancestors 'none'; base-uri 'none'")
        if self.close_connection:
            self.send_header('Connection', 'close')
        self.end_headers()
        try:
            self.wfile.write(data)
        except OSError:
            pass

    def do_GET(self):
        if not self.local():
            return self.reply({}, 403)
        if self.path == '/health':
            return self.reply(dict(APP,observing=getattr(self.server.session.observation,'proc',None) is not None))
        if self.path == '/teach':
            self.send_response(302)
            self.send_header('Location','/jog')
            self.send_header('Content-Length','0')
            self.send_header('Cache-Control','no-store')
            self.end_headers()
            return
        if self.path in ('/', '/teach', '/points', '/jog', '/program', '/calibration', '/camera', '/vision'):
            s=self.server.session
            with s.lock:profile=dict(tool=s.tool,revision=s.tool_revision,max_opening_mm=s.max_opening_mm)
            if ROBOT_FRAME:
                profile['robot_offsets_deg']=ROBOT_FRAME['offsets_deg']
            if self.path=='/calibration':
                cal=self.server.vision.state['calibration']
                if ROBOT_FRAME:
                    profile['joint_calibration']=dict(id='robot-frame',name=ROBOT_FRAME['source'],
                        vision_offsets_deg=ROBOT_FRAME['offsets_deg'])
                elif 'vision_offsets_deg' in cal:
                    profile['joint_calibration']={k:cal[k] for k in ('id','name','vision_offsets_deg')}
            return self.reply(page(self.path[1:] or 'program',profile), mime='text/html')
        if self.path in ASSETS:
            p, mime = ASSETS[self.path]
            return self.reply(p.read_bytes(), mime=mime)
        if self.path.startswith('/api/vision/'):
            if not self.authenticated():return self.reply({},403)
            try:
                u=urlsplit(self.path)
                if u.path=='/api/vision/calibration':
                    return self.reply(self.server.vision.library.view())
                if u.path=='/api/vision/sample':
                    return self.reply(self.server.vision.library.image(parse_qs(u.query).get('id',[''])[0]),mime='image/png')
                if u.path=='/api/vision/state':return self.reply(self.server.vision.view())
                if u.path=='/api/vision/cloud':return self.reply(self.server.vision.cloud(parse_qs(u.query).get('view',['all'])[0]))
                if u.path=='/api/vision/image':
                    kind=parse_qs(u.query).get('kind',['live'])[0]
                    return self.reply(self.server.vision.image(kind),mime='image/jpeg')
                return self.reply({},404)
            except (ValueError,OSError,TypeError,KeyError) as exc:
                return self.reply({'error':str(exc)},409)
        if self.path == '/api/state':
            if not self.authenticated():
                return self.reply({}, 403)
            after = self.headers.get('X-Axis-After', '0')
            if not re.fullmatch('[0-9]{1,16}', after):
                return self.reply({}, 400)
            session = self.server.session
            snapshot = session.view(int(after))
            snapshot['observing'] = getattr(session.observation, 'proc', None) is not None
            snapshot['reset_pending'] = session.reset_pending
            snapshot['power'] = session.power_view()
            snapshot['tool_revision']=session.tool_revision
            return self.reply(snapshot)
        self.reply({}, 404)

    def do_POST(self):
        self.close_connection = True
        if (not self.authenticated(post=True) or self.headers.get('Transfer-Encoding') or
            len(self.headers.get_all('Content-Length', [])) != 1 or
            self.headers.get_all('Content-Type') != ['application/json']):
            return self.reply({}, 403)
        try:
            n = int(self.headers['Content-Length'])
            if not 1 < n < (131072 if self.path=='/api/program/plan' else 8192 if self.path.startswith('/api/vision/') else 512):
                raise ValueError('无效请求长度')
            raw = self.rfile.read(n)
            if self.path not in ('/api/tool/apply','/api/power/on','/api/power/off','/api/session/enter','/api/session/leave',
                                 '/api/session/reset','/api/session/observe','/api/session/unobserve',
                                 '/api/hold','/api/gripper','/api/point/plan','/api/point/hold',
                                 '/api/program/plan','/api/program/hold') and not self.path.startswith('/api/vision/'):
                return self.reply({}, 404)
            d = json.loads(raw)
            if type(d) is not dict:
                raise ValueError('无效请求')
            session = self.server.session
            if self.path=='/api/tool/apply':
                return self.reply(session.apply_tool(d,self.server.vision))
            if (session.tool_revision and self.headers.get('X-Axis-Tool')!=session.tool_revision and
                self.path not in ('/api/power/off','/api/session/leave','/api/vision/stop') and
                not (self.path=='/api/hold' and d.get('op')=='stop')):
                raise ValueError('工具已切换，刷新页面后再操作')
            if self.path.startswith('/api/vision/'):
                action=self.path[len('/api/vision/'):]
                result=self.server.vision.submit(action,d)
                return self.reply(result,202 if 'job_id' in result else 200)
            if self.path in ('/api/power/on', '/api/power/off'):
                return self.reply(session.power_action(self.path.rsplit('/',1)[1], d))
            if self.path == '/api/hold':
                token=session.apply(d)
                if d.get('op')=='stop':
                    return self.reply(dict(ok=True,stop_token=token))
            elif self.path == '/api/point/plan':
                return self.reply(session.plan_point(d))
            elif self.path == '/api/point/hold':
                return self.reply(session.apply_point(d))
            elif self.path == '/api/program/plan':
                return self.reply(session.plan_program(d))
            elif self.path == '/api/program/hold':
                return self.reply(session.apply_program(d))
            elif self.path == '/api/gripper':
                if set(d)!={'generation','command'}:raise ValueError('夹爪参数错误')
                return self.reply(session.gripper_command(d['generation'],d['command']))
            else:
                if set(d) != {'generation'}:
                    raise ValueError('无效会话参数')
                if self.path.endswith('/observe'):
                    session.reconnect_observer(d['generation'])
                elif self.path.endswith('/unobserve'):
                    session.close_observer(d['generation'])
                elif self.path.endswith('/reset'):
                    return self.reply(session.reset_fault(d['generation']))
                else:
                    with session.lock:
                        if session.power_pending:
                            raise ValueError('电源操作进行中')
                        if d['generation'] != session.generation:
                            raise ValueError('会话已变化，请刷新状态')
                        if self.path.endswith('/enter'):
                            session.enter(d['generation'])
                        else:
                            session.disconnect()
            return self.reply({'ok': True})
        except (ValueError, TypeError, OSError, KeyError) as e:
            self.reply({'error': str(e)}, 409)


class WorkbenchServer(http.server.ThreadingHTTPServer):
    # Windows otherwise allows two independent relays to bind the same port.
    def server_bind(self):
        if os.name == 'nt':
            self.allow_reuse_address = False
            self.socket.setsockopt(socket.SOL_SOCKET, socket.SO_EXCLUSIVEADDRUSE, 1)
        super().server_bind()


def warm_vision(vision):
    # Process readiness only. No camera capture, robot session, IK or execution.
    for name in ('planner', 'hggd', 'grasp', 'camera'):
        try:
            status = getattr(vision, name).call('status', timeout=45)
            print(name, json.dumps(status, ensure_ascii=True), flush=True)
        except (ValueError, OSError, KeyError) as exc:
            print(name, ascii(str(exc)), file=sys.stderr, flush=True)


def main():
    with WorkbenchServer(ADDRESS, Web) as server:
        observation = Observation()
        server.session = Session(observation=observation)
        server.session.set_tool(checked_tool(json.loads(TOOL_FILE.read_text(encoding='utf8'))) if TOOL_FILE.exists() else None)
        server.vision = VisionService(server.session)
        if '--warm-vision' in sys.argv:
            threading.Thread(target=warm_vision,args=(server.vision,),daemon=True).start()
        if APP['automatic_observe']:
            observation.start()
        if '--open' in sys.argv:
            webbrowser.open(ORIGIN)
        try:
            server.serve_forever()
        finally:
            server.vision.close()
            server.session.disconnect()
            server.session.observation.close()


if __name__ == '__main__':
    main()
