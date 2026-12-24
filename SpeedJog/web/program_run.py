"""One immutable controller-acknowledged program per explicit held gesture."""
from dataclasses import dataclass
import re
import secrets
import struct
import time
from point_move import _distance, START_TOLERANCE
from program_plan import plan as make_plan
from presses import COMMAND

PROGRAM_TYPE=0x4a470103
BEGIN_TYPE=0x4a470110
NODE_TYPE=0x4a470111
COMMIT_TYPE=0x4a470112
NODE=struct.Struct('<4i3Q12d')

@dataclass(frozen=True)
class ProgramPlan:
    key: str
    generation: str
    token: int
    start: tuple
    program_id: int
    expires: float
    duration: float

class ProgramRunMixin:
    _pending_program=None
    _held_program=None
    _program_ack=None
    _program_count=0
    program_planner=staticmethod(make_plan)

    def clear_program(self):
        self._pending_program=self._held_program=self._program_ack=None
        self._program_count=0

    def plan_program(self,obj):
        return self._plan_program(obj)

    def plan_program_nodes(self, generation, start, nodes):
        """Upload the exact locally reviewed vision path; never accept nodes over HTTP."""
        return self._plan_program({'generation':generation,'blocks':[],'points':[]},
                                  (tuple(start), nodes))

    def _plan_program(self,obj,prepared=None):
        if set(obj)-{'generation','blocks','points'} or not {'generation','blocks','points'} <= set(obj):
            raise ValueError('程序参数无效')
        generation=obj['generation']
        with self.lock:
            if self._validating_point is not None:
                raise ValueError('已有规划或上传进行中，请稍候')
            start=self._point_idle(generation)
            if prepared is not None and _distance(start,prepared[0])>START_TOLERANCE:
                raise ValueError('实机起点已改变，请重新规划')
            if self.latest.get('program_move') is not True:
                raise ValueError('工控机需运行支持程序执行的新版')
            if self._program_count>=8:
                raise ValueError('本次连接规划次数已满，请重新连接')
            self._pending_point=self._pending_program=None
            token=self.token
            self._validating_point=attempt=object()
        upload_started=upload_complete=False
        proc=None
        try:
            nodes=(prepared[1] if prepared is not None else
                   self.program_planner(start,obj['blocks'],obj['points']))
            with self.lock:
                actual=self._point_idle(generation)
                if (self._validating_point is not attempt or self.token!=token or
                        _distance(actual,start)>START_TOLERANCE):
                    raise ValueError('规划时起点或操作已改变，请重新规划')
                pid=secrets.randbelow(2**52-1)+1
                proc=self.proc
                self._program_ack=None
                self._program_count+=1
            packets=[COMMAND.pack(60,BEGIN_TYPE,2,0,pid,len(nodes),0,*([0]*6))]
            packets += [NODE.pack(132,NODE_TYPE,2,0,pid,i,n['t_us'],*n['q'],*n['v']) for i,n in enumerate(nodes)]
            packets.append(COMMAND.pack(60,COMMIT_TYPE,2,0,pid,len(nodes),0,*([0]*6)))
            # Small batches release the lock so feedback and cancel can run.
            for i in range(0,len(packets),8):
                with self.lock:
                    if self.proc is not proc:
                        raise ValueError('轨迹上传连接中断；控制器未确认接收，请检查轨迹校验或通信原因')
                    if self.generation!=generation:
                        raise ValueError('控制会话已更替，本次上传已取消')
                    if self._validating_point is not attempt:
                        raise ValueError('上传被停止或另一操作取消')
                    data=b''.join(packets[i:i+8])
                    upload_started=True
                    if proc.stdin.write(data)!=len(data):
                        raise OSError('incomplete program upload')
                    proc.stdin.flush()
                time.sleep(.001)
            with self.lock:
                self.lock.wait_for(lambda:self.proc is not proc or self._program_ack is not None,10.)
                if self.proc is not proc:
                    raise ValueError('上传连接已更替，请重新规划')
                if self._program_ack!=(pid,len(nodes)):
                    self.disconnect('程序上传未确认，已关闭运动通道',error=True)
                    raise ValueError('未收到控制器程序校验回执')
                upload_complete=True
                actual=self._point_idle(generation)
                if self._validating_point is not attempt or self.token!=token or _distance(actual,start)>START_TOLERANCE:
                    raise ValueError('上传期间起点已变化，请重新规划')
                key=secrets.token_hex(16);duration=nodes[-1]['t_us']/1e6
                self._pending_program=ProgramPlan(key,generation,token,start,pid,time.monotonic()+120.,duration)
                return dict(ok=True,plan=key,start=list(start),duration=duration,expires_ms=120000,
                    frames=[dict(t=n['t_us']/1e6,q=n['q'],block=n['block']) for n in nodes])
        except Exception as exc:
            # An incomplete upload leaves a controller-side draft. Retire only
            # that connection; never let a later gesture reuse the partial plan
            # or disconnect a replacement connection created in the meantime.
            with self.lock:
                if upload_started and not upload_complete and self.proc is proc:
                    self.disconnect('程序上传中断，已释放未完成计划',error=True)
            if isinstance(exc,OSError):
                raise ValueError('程序上传连接中断') from exc
            raise
        finally:
            with self.lock:
                if self._validating_point is attempt:self._validating_point=None

    def apply_program(self,obj):
        if (set(obj)!={'generation','plan','id','seq','t','op'} or obj['op'] not in ('start','keep') or
                any(type(obj[k]) is not str or not re.fullmatch('[0-9a-f]{32}',obj[k]) for k in ('id','plan')) or
                any(type(obj[k]) is not int or not 0<obj[k]<2**53 for k in ('seq','t'))):
            raise ValueError('程序按住指令格式错误')
        with self.lock:
            d=self._point_feedback(obj['generation']);now=time.monotonic()
            if self.expired.get(obj['id'],0)>now or not 0<=d['t']-obj['t']<90000:
                raise ValueError('运行操作已过期')
            if obj['op']=='start':
                p=self._pending_program
                if (not p or p.key!=obj['plan'] or p.generation!=self.generation or
                        p.token!=self.token or obj['seq']!=1 or now>=p.expires or self._validating_point):
                    raise ValueError('程序计划已失效，请重新规划')
                actual=self._point_idle(obj['generation'])
                if _distance(actual,p.start)>START_TOLERANCE:
                    raise ValueError('实机起点已改变，请重新规划')
                self._pending_program=None;self._held_program=p
                self.owner=obj['id'];self.direction=('program',p.key);self.token+=1
            else:
                p=self._held_program
                if (not p or self.owner!=obj['id'] or self.direction!=('program',p.key) or
                        p.key!=obj['plan'] or p.generation!=self.generation or self.token!=p.token+1 or
                        d['state']!=2 or obj['seq']!=self.sequence+1 or obj['t']<=self.stamp):
                    raise ValueError('程序已结束或运行操作已改变')
            self.stamp=obj['t'];self.sequence=obj['seq']
            low=p.program_id&0xffffffff;low=low if low<2**31 else low-2**32
            packet=COMMAND.pack(60,PROGRAM_TYPE,2,0,self.token,self.sequence,self.stamp,low,p.program_id>>32,0,0,0,0)
            try:
                if self.proc.stdin.write(packet)!=len(packet):raise OSError('incomplete program command')
                self.proc.stdin.flush()
            except OSError as exc:
                self.disconnect('程序连接中断，已停止续发',error=True)
                raise ValueError(self.message) from exc
            return dict(ok=True,token=self.token)
