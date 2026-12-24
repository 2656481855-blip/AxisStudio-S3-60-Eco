"""Single outstanding direction per connection, shared wire encoding."""
import re,struct,time
COMMAND=struct.Struct('<4i3Q6i')
assert COMMAND.size==64

class Presses:
    jog_max_speed = 10
    def apply(self,obj):
        with self.lock:
            if obj.get('generation')!=self.generation:raise ValueError('当前会话已结束')
            op=obj.get('op')
            user=obj.get('id','')
            if not isinstance(user,str) or not re.fullmatch('[0-9a-f]{32}',user):raise ValueError('无效按键')
            now=time.monotonic()
            self.expired={k:t for k,t in self.expired.items() if t>now}
            if op=='stop':
                self.expired[user]=now+3.
                if self.owner!=user:return
                self.owner=None
                self.write(3,0,0,0,1,0)
                return
            if set(obj)!={'op','generation','id','seq','t','frame','axis','sign','speed'}:
                raise ValueError('指令参数错误')
            t,seq,fr,axis,sign,speed=[obj[k] for k in ('t','seq','frame','axis','sign','speed')]
            if (not all(type(v) is int for v in (t,seq,fr,axis,sign,speed))
               or fr not in (0,1,2) or not 0<=axis<6 or sign not in (-1,1) or not 1<=speed<=self.jog_max_speed
               or user in self.expired or not self.latest or now-self.received>.080
               or not 0<=self.latest['t']-t<90000):
                raise ValueError('按住指令已过期或不符合范围')
            if op=='start':
                if self.owner or self.latest['state']!=1 or self.latest['token']!=self.token or seq!=1:
                    raise ValueError('请等控制器停稳')
                self.token+=1
                self.owner=user
                self.direction=(fr,axis,sign)
                self.sequence=0
                self.stamp=0
            if (op not in ('start','keep') or user!=self.owner or self.direction!=(fr,axis,sign)
                or seq!=self.sequence+1 or t<=self.stamp):
                raise ValueError('按住会话已改变')
            self.stamp=t
            self.sequence=seq
            self.write(1 if op=='start' else 2,fr,axis,sign,speed,t)
    def write(self,action,fr,axis,sign,speed,t):
        frame=COMMAND.pack(60,0x4a470101,2,0,self.token,self.sequence,t,action,fr,axis,sign,speed,0)
        self.proc.stdin.write(frame)
        self.proc.stdin.flush()
    def close(self):
        with self.lock:
            if self.proc.poll() is None:self.proc.stdin.close()

