"""SpeedJog SSH stdio <-> local owner socket. 64-byte jog/point requests.
Deploy beside the dedicated axis_speed_jog runtime, never launch a bus owner here.
"""
import json, math, os, select, socket, stat, struct, sys, time
from pathlib import Path

ENDPOINT=Path('/run/axis-jog/owner.sock')
STATE=Path('/run/axis-jog/state.json')
RESET_ENDPOINT=Path('/run/axis-jog/reset.sock')
GRIPPER_ENDPOINT=Path('/run/axis-jog/gripper.sock')
SAMPLE=struct.Struct('<QQ4i9d')
CMD=struct.Struct('<4i3Q6i')
MAGIC=0x4a470101
POINT_MAGIC=0x4a470102
PROGRAM_MAGIC=0x4a470103
PROGRAM_BEGIN=0x4a470110
PROGRAM_NODE=0x4a470111
PROGRAM_COMMIT=0x4a470112
PROGRAM_ACK=struct.Struct('<4i2Q')
PROGRAM_KNOT=struct.Struct('<4i3Q12d')
TOOL=struct.Struct('<4i3d')
TOOL_TYPE=0x4a470120

def bind_tool(sock,xyz_m):
    if len(xyz_m)!=3 or not all(map(math.isfinite,xyz_m)):raise ValueError('无效 TCP')
    request=TOOL.pack(36,TOOL_TYPE,2,0,*xyz_m)
    if sock.send(request)!=len(request):raise ValueError('TCP 请求未发送')
    deadline=time.monotonic()+.5
    while time.monotonic()<deadline:
        raw=sock.recv(SAMPLE.size+1)
        if len(raw)==SAMPLE.size:continue  # Discard samples queued before binding.
        if raw!=TOOL.pack(36,TOOL_TYPE,3,0,*xyz_m):break
        return TOOL.unpack(raw)[4:]
    raise ValueError('控制器未确认 TCP')
STARTUP_FIELDS={'startup_phase':7,'startup_issue':6,'startup_failed_from':6}
RUNTIME_RESET_FLAGS=('runtime_reset_supported','startup_recoverable')
RUNTIME_FEEDBACK_FIELDS=('runtime_feedback_us','runtime_feedback_age_us',
                         'runtime_feedback_period_us','runtime_feedback_complete_flags')


def runtime_reset_status(data):
    present=set(RUNTIME_RESET_FLAGS)&set(data)
    details=set(RUNTIME_FEEDBACK_FIELDS)&set(data)
    if not present and not details:return {}
    if present!=set(RUNTIME_RESET_FLAGS) or any(type(data[k]) is not bool for k in present):
        raise ValueError('invalid runtime reset status')
    if details and (details!=set(RUNTIME_FEEDBACK_FIELDS) or any(
            type(data[k]) is not int or not 0<=data[k]<2**53 for k in details)):
        raise ValueError('invalid runtime feedback diagnostics')
    if 'runtime_feedback_complete_flags' in details and data['runtime_feedback_complete_flags']>31:
        raise ValueError('invalid runtime feedback flags')
    return {k:data[k] for k in (*RUNTIME_RESET_FLAGS,*RUNTIME_FEEDBACK_FIELDS) if k in data}

def startup_status(data):
    present=set(STARTUP_FIELDS)&set(data)
    if not present:return {}
    if present!=set(STARTUP_FIELDS) or any(type(data[k]) is not int or not 0<=data[k]<=limit for k,limit in STARTUP_FIELDS.items()):
        raise ValueError('invalid startup status')
    return {k:data[k] for k in STARTUP_FIELDS}

def reset_lock(endpoint=RESET_ENDPOINT,expected_pid=None):
    """One explicit software-lock reset. No owner socket or motion command."""
    st=endpoint.lstat()
    if not stat.S_ISSOCK(st.st_mode) or st.st_uid!=0:
        raise ValueError('复位端点不可信')
    deadline=time.monotonic()+2.
    with socket.socket(socket.AF_UNIX,socket.SOCK_SEQPACKET) as sock:
        def remaining():
            left=deadline-time.monotonic()
            if left<=0:raise TimeoutError('复位回执超时')
            sock.settimeout(left)
        remaining();sock.connect(str(endpoint))
        pid,uid,_=struct.unpack('3i',sock.getsockopt(socket.SOL_SOCKET,socket.SO_PEERCRED,12))
        if uid!=0:raise ValueError('复位服务身份不可信')
        if expected_pid is not None and (type(expected_pid) is not int or expected_pid<=1 or pid!=expected_pid):
            raise ValueError('控制器进程已变化，本次复位已取消')
        remaining()
        if sock.send(b'RESET\n')!=6:raise ValueError('复位请求未完整发送')
        remaining();raw=sock.recv(4097)
        if not 0<len(raw)<=4096:raise ValueError('无效复位回执')
        result=json.loads(raw)
        if (type(result) is not dict or set(result) not in ({'ok'},{'ok','error'}) or
            type(result.get('ok')) is not bool or ('error' in result and type(result['error']) is not str)):
            raise ValueError('无效复位回执')
        return result

def gripper(command,endpoint=GRIPPER_ENDPOINT):
    """One fixed gripper command; receipt means queued/sent, never jaw position."""
    if command not in ('open','close'):raise ValueError('无效夹爪指令')
    st=endpoint.lstat()
    if not stat.S_ISSOCK(st.st_mode) or st.st_uid!=0:raise ValueError('夹爪端点不可信')
    deadline=time.monotonic()+2.
    with socket.socket(socket.AF_UNIX,socket.SOCK_SEQPACKET) as sock:
        def remaining():
            left=deadline-time.monotonic()
            if left<=0:raise TimeoutError('夹爪回执未收到')
            sock.settimeout(left)
        remaining();sock.connect(str(endpoint))
        _,uid,_=struct.unpack('3i',sock.getsockopt(socket.SOL_SOCKET,socket.SO_PEERCRED,12))
        if uid!=0:raise ValueError('夹爪服务身份不可信')
        payload={'open':b'OPEN\n','close':b'CLOSE\n'}[command]
        remaining()
        if sock.send(payload)!=len(payload):raise ValueError('夹爪请求未完整发送')
        remaining();raw=sock.recv(4097)
        if not 0<len(raw)<=4096:raise ValueError('无效夹爪回执')
        result=json.loads(raw)
        if type(result) is not dict or type(result.get('ok')) is not bool:raise ValueError('无效夹爪回执')
        if result['ok']:
            if (set(result)!={'ok','command','output'} or result['command']!=command or
                type(result['output']) is not int or not 0<=result['output']<=255):
                raise ValueError('夹爪回执与请求不匹配')
        elif set(result)!={'ok','error'} or type(result['error']) is not str:
            raise ValueError('无效夹爪拒绝回执')
        return result

def read_observation(path=STATE, now_us=None):
    """Read a root-owned atomic snapshot, without opening the owner socket."""
    fd=os.open(path,os.O_RDONLY|os.O_NOFOLLOW|os.O_CLOEXEC)
    try:
        st=os.fstat(fd)
        if not stat.S_ISREG(st.st_mode) or st.st_uid!=0 or st.st_mode&0o022 or not 0<st.st_size<8192:
            raise ValueError('untrusted observation file')
        d=json.loads(os.read(fd,8192))
    finally:os.close(fd)
    now_us=time.monotonic_ns()//1000 if now_us is None else now_us
    if not isinstance(d,dict) or d.get('version')!=1:raise ValueError('observation version')
    for k in ('communication_ready','initialized','ready','locked','session'):
        if type(d.get(k)) is not bool:raise ValueError('observation flag')
    for k in ('sampled_us','updated_us','state','reason'):
        if type(d.get(k)) is not int:raise ValueError('observation integer')
    startup_status(d)
    runtime_reset_status(d)
    if not 0<d['updated_us']<=now_us or now_us-d['updated_us']>=300000:
        # Startup diagnostics use the publication time, even while the bus
        # has not supplied a usable joint sample. Never repeat stale stages.
        d={k:v for k,v in d.items() if k not in (*STARTUP_FIELDS,*RUNTIME_RESET_FLAGS,*RUNTIME_FEEDBACK_FIELDS)}
    for k,lo,hi in [('actual',-2**31,2**31-1),('drive_states',0,65535),('modes',-128,127),('displays',-128,127)]:
        v=d.get(k)
        if not isinstance(v,list) or len(v)!=6 or any(type(x) is not int or not lo<=x<=hi for x in v):
            raise ValueError('observation vector')
    fresh=(d['communication_ready'] and 0<d['sampled_us']<=d['updated_us']<=now_us
           and now_us-d['sampled_us']<=300000 and now_us-d['updated_us']<=300000)
    return dict(d,protocol='SpeedJogObserve/1',fresh=bool(fresh),
                age_ms=max(0,now_us-d['sampled_us'])/1000)

POWER_STATUS=Path('/run/axis-jog/power.json')
POWER_ENDPOINT=Path('/run/axis-jog/power.sock')

def power_id(s):
    return type(s) is str and len(s)==32 and all(c in '0123456789abcdef' for c in s)

def power_snapshot(s):
    """Lifecycle observation; offline explicitly leaves hardware power unknown."""
    if (type(s) is not dict or set(s)!={'protocol','state','revision','owner','pid','axes_enabled',
            'stationary','sampled_us','feedback_us','can_on','can_off','disabled_confirmed','error'} or s['protocol']!='AxisPower/2'
            or s['state'] not in ('running','offline','pending','unknown')
            or not power_id(s['revision']) or not (s['owner']=='' or power_id(s['owner']))
            or type(s['pid']) is not int or not 0<=s['pid']<2**31
            or type(s['sampled_us']) is not int or not 0<s['sampled_us']<2**53
            or (s['axes_enabled'] is not None and (type(s['axes_enabled']) is not list or
                len(s['axes_enabled'])!=6 or not all(type(v) is bool for v in s['axes_enabled'])))
            or (s['feedback_us'] is not None and (type(s['feedback_us']) is not int or s['feedback_us']<=0))
            or any(type(s[k]) is not bool for k in ('stationary','can_on','can_off','disabled_confirmed'))
            or type(s['error']) is not str):
        raise ValueError('受管电源反馈无效')
    if s['state']=='offline' and (s['pid'] or s['axes_enabled'] is not None or s['can_off']):
        raise ValueError('退出状态不一致')
    if s['state']=='running' and (s['pid']<=1 or s['axes_enabled'] is None or s['can_on']):
        raise ValueError('控制进程身份无效')
    if s['can_on'] and s['state']!='offline':raise ValueError('启动条件不一致')
    if s['can_off'] and (s['state']!='running' or not s['stationary']):raise ValueError('下电条件不一致')
    return s

def read_power():
    # Only a deployed supervisor can supply this file. Legacy operation and
    # telemetry are independent; a missing power socket never starts anything.
    info=POWER_ENDPOINT.lstat()
    if not stat.S_ISSOCK(info.st_mode) or info.st_uid!=0:raise ValueError('受管服务不可用')
    fd=os.open(POWER_STATUS,os.O_RDONLY|os.O_NOFOLLOW|os.O_CLOEXEC|os.O_NONBLOCK)
    try:
        meta=os.fstat(fd)
        if not stat.S_ISREG(meta.st_mode) or meta.st_uid or meta.st_mode&0o022 or not 0<meta.st_size<=2048:
            raise ValueError('电源状态文件无效')
        data=power_snapshot(json.loads(os.read(fd,2049)))
    finally:os.close(fd)
    if not 0<=time.monotonic_ns()//1000-data['sampled_us']<250000:
        raise ValueError('电源回执已过期')
    return data

def power_request(req):
    # There is no PID, command, path, speed or servo value supplied by the UI.
    if (type(req) is not dict or set(req)!={'protocol','action','owner','revision','request'}
            or req['protocol']!='AxisPower/2' or req['action'] not in ('on','off')
            or not all(power_id(req[k]) for k in ('owner','revision','request'))):
        raise ValueError('电源请求参数无效')
    s=read_power()
    if not s['can_'+req['action']] or s['revision']!=req['revision']:
        raise ValueError('电源操作未获许可')
    if req['action']=='off':
        if s['state']!='running':raise ValueError('控制进程未就绪')
        current=read_observation()
        if (not current['fresh'] or current.get('pid')!=s['pid'] or current['session']
                or current['state'] in (2,3,4)):
            raise ValueError('控制会话尚未释放')
    elif s['state']!='offline':
        raise ValueError('未确认控制端空闲')
    if legacy():raise ValueError('其他程序占用控制端')
    payload=json.dumps(req,separators=(',',':')).encode()
    with socket.socket(socket.AF_UNIX,socket.SOCK_SEQPACKET) as sock:
        sock.settimeout(105)
        sock.connect(str(POWER_ENDPOINT))
        _,uid,_=struct.unpack('3i',sock.getsockopt(socket.SOL_SOCKET,socket.SO_PEERCRED,12))
        if uid or sock.send(payload)!=len(payload):raise ValueError('受管服务无效')
        raw=sock.recv(4097)
        if not 0<len(raw)<=4096:raise ValueError('电源响应无效')
        result=json.loads(raw)
    if (type(result) is not dict or result.get('ok') is not True
            or result.get('request')!=req['request'] or not power_id(result.get('revision'))):
        raise ValueError(result.get('error','没有收到对应的电源操作回执') if isinstance(result,dict) else '电源回执无效')
    return {'ok':True,'request':req['request'],'revision':result['revision']}

JOINT_FRAME=struct.Struct('<5i10f')

def legacy_frame(raw):
    """The competition process publishes actual joint radians on TCP 11002."""
    if len(raw)!=JOINT_FRAME.size:raise ValueError('short measurement')
    values=JOINT_FRAME.unpack(raw)
    if values[:5]!=(56,10,1,0,0) or not all(math.isfinite(q) and abs(q)<10 for q in values[5:11]):
        raise ValueError('invalid measurement')
    return dict(protocol='SpeedJogObserve/1',phase='legacy',q=list(values[5:11]),
                sampled_us=time.monotonic_ns()//1000)

def publish_observation(d):
    line=(json.dumps(d,separators=(',',':'),allow_nan=False)+'\n').encode()
    if os.write(1,line)!=len(line):raise OSError('observer closed')

def legacy_peers():
    import subprocess
    result=subprocess.run(['/usr/bin/ss','-Hnt','state','established','( sport = :11002 )'],
                          timeout=.8,capture_output=True,check=True)
    return [line.split()[-1] for line in result.stdout.splitlines() if line.strip()]

def observe_competition(pid):
    """Receive only. Give up the single receiver if another client connects."""
    import subprocess
    def current():
        return Path('/proc',str(pid),'comm').read_text().strip()=='test.out'
    try:
        if not current() or legacy_peers():
            publish_observation(dict(protocol='SpeedJogObserve/1',phase='busy'))
            return 69
        with socket.create_connection(('127.0.0.1',11002),timeout=1.) as stream:
            expected=('127.0.0.1:%d'%stream.getsockname()[1]).encode()
            deadline=time.monotonic()+17.
            check_at=0.
            pending=bytearray()
            while time.monotonic()<deadline:
                if time.monotonic()>=check_at:
                    if not current() or legacy_peers()!=[expected]:
                        publish_observation(dict(protocol='SpeedJogObserve/1',phase='busy'))
                        return 69
                    check_at=time.monotonic()+.45
                ready=select.select([0,stream],[],[],.15)[0]
                if 0 in ready:return 0
                if stream not in ready:continue
                part=stream.recv(JOINT_FRAME.size-len(pending))
                if not part:return 0
                pending.extend(part)
                if len(pending)==JOINT_FRAME.size:
                    publish_observation(legacy_frame(pending))
                    pending.clear()
                    deadline=time.monotonic()+1.
    except (subprocess.SubprocessError,ValueError,OSError):
        return 74
    return 0

def observe():
    os.set_blocking(1,False)
    existing=legacy()
    if existing:
        if len(existing)==1:return observe_competition(existing[0])
        publish_observation(dict(protocol='SpeedJogObserve/1',phase='busy'))
        return 69
    while True:
        try:d=read_observation()
        except (OSError,ValueError,TypeError):
            d=dict(protocol='SpeedJogObserve/1',fresh=False,phase='unavailable')
        d.pop('power',None)
        try:d['power']=read_power()
        except (OSError,TypeError,ValueError):pass
        publish_observation(d)
        # EOF closes this observation process. No input command is accepted.
        if select.select([0],[],[],.05)[0]:return 0

def legacy(root=Path('/proc')):
    result=[]
    # Linux truncates task names to 15 bytes. A negative result cannot
    # establish ownership: the commissioned controller still arbitrates it.
    # axis_speed_jog is the new owner, deliberately NOT a legacy task.
    names={name[:15] for name in ('test.out','test_1.6.1_io_fixed.out','estun_teach_controller')}
    for path in root.glob('[0-9]*/comm'):
        try:
            if path.read_text(errors='replace').strip()[:15] in names:
                result.append(int(path.parent.name))
        except (ValueError,OSError):
            pass
    return sorted(result)

def status():
    pids=legacy()
    try:
        st=ENDPOINT.lstat()
        owner=stat.S_ISSOCK(st.st_mode) and st.st_uid==0
    except OSError:
        owner=False
    return dict(protocol='AxisJog/1',legacy=pids,owner_socket=owner,
                phase='legacy' if pids else 'available' if owner else 'no_owner')

def point_capable(peer_pid):
    # Bound to this root-owned socket peer, not an older state file from
    # before a controller restart or a deployment which only updated this script.
    try:
        snapshot=read_observation()
    except (OSError,ValueError,TypeError):
        return False
    return (snapshot['fresh'] and snapshot.get('point_move') is True and
            type(snapshot.get('pid')) is int and snapshot['pid']==peer_pid>0)

def relay(sock,src=0,dst=1,conflicting=None,point_move=False,program_move=False):
    buf=bytearray()
    previous=None
    released=None
    echoes={}
    os.set_blocking(dst,False)
    sock.setblocking(False)
    next_check=0.
    while True:
        if conflicting and time.monotonic()>=next_check:
            if conflicting():return
            next_check=time.monotonic()+.25
        ready,_,_=select.select([src,sock],[],[],.160)
        if not ready:return
        if sock in ready:
            raw=sock.recv(SAMPLE.size+1)
            if len(raw)==PROGRAM_ACK.size and program_move:
                ack=PROGRAM_ACK.unpack(raw)
                if ack[:4]!=(28,PROGRAM_COMMIT,3,0) or not 0<ack[4]<2**53 or not 2<=ack[5]<=4097:return
                line=(json.dumps(dict(protocol='AxisProgram/1',program_id=ack[4],nodes=ack[5],ok=True))+'\n').encode()
                if os.write(dst,line)!=len(line):return
                continue
            if len(raw)!=SAMPLE.size:return
            t,press,state,reason,quiet,valid,*values=SAMPLE.unpack(raw)
            if (not t or valid!=1 or state not in range(6) or reason not in range(15) or quiet not in (0,1)
                or not all(map(math.isfinite,values)) or (previous and t<=previous[0])):return
            q=values[:6]
            rate=0.
            if previous:
                rate=max(abs(x-y) for x,y in zip(previous[1],q))*1e6/(t-previous[0])
            previous=(t,q)
            released=press if state in (1,3,4) and reason in (1,4,5) else None
            if state==2 or (state==1 and quiet):
                now=time.monotonic()
                echoes={key:v for key,v in echoes.items() if now-v<.12}
                echoes[t]=now
            else:
                echoes.clear()
            msg=dict(protocol='AxisJog/1',t=t,token=press,state=state,reason=reason,
                     stationary=bool(quiet),q=q,xyz=values[6:],rate=rate)
            if point_move:msg['point_move']=True
            if program_move:msg['program_move']=True
            line=(json.dumps(msg,separators=(',',':'),allow_nan=False)+'\n').encode()
            if os.write(dst,line)!=len(line):return
        if src in ready:
            size=4 if len(buf)<4 else struct.unpack_from('<i',buf)[0]+4
            if size not in (4,64,136):return
            part=os.read(src,size-len(buf))
            if not part:return
            buf.extend(part)
            if len(buf)<4:continue
            size=struct.unpack_from('<i',buf)[0]+4
            if size not in (64,136):return
            if len(buf)==size:
                magic=struct.unpack_from('<i',buf,4)[0]
                if magic in (PROGRAM_BEGIN,PROGRAM_NODE,PROGRAM_COMMIT):
                    if not program_move:return
                    if magic==PROGRAM_NODE:
                        if len(buf)!=136:return
                        c=PROGRAM_KNOT.unpack(buf)
                        if (c[:4]!=(132,PROGRAM_NODE,2,0) or not 0<c[4]<2**53 or
                                not 0<=c[5]<4097 or not 0<=c[6]<=85000000 or
                                not all(map(math.isfinite,c[7:]))):return
                    else:
                        if len(buf)!=64:return
                        c=CMD.unpack(buf)
                        if c[:4]!=(60,magic,2,0) or not 0<c[4]<2**53 or not 2<=c[5]<=4097 or any(c[6:]):return
                    if sock.send(buf)!=len(buf):return
                    buf.clear()
                    continue
                if len(buf)!=64:return
                c=CMD.unpack(buf)
                point=c[1]==POINT_MAGIC
                program=c[1]==PROGRAM_MAGIC
                if program:
                    if (not program_move or c[:4]!=(60,PROGRAM_MAGIC,2,0) or
                            not 0<c[4]<2**53 or not c[5] or not 0<=c[8]<2**21 or
                            ((c[7]&0xffffffff)+(c[8]<<32))==0 or any(c[9:])):return
                    if c[5]>1 and c[4]==released:
                        buf.clear();continue
                elif point:
                    if (not point_move or c[:3]!=(60,POINT_MAGIC,2) or not 1<=c[3]<=20 or
                        not c[4] or not c[5] or
                        any(abs(v)>=limit for v,limit in zip(c[7:],(2497000,2497000,1997000,2497000,2497000,2497000)))):
                        return
                    # A final heartbeat can race the controller's own arrival
                    # at the point. It cannot turn into another start or cause
                    # a spurious loss of the otherwise healthy session.
                    if c[5]>1 and c[4]==released:
                        buf.clear()
                        continue
                elif c[:4]!=(60,MAGIC,2,0) or c[-1]!=0 or c[7] not in (1,2,3,4):return
                if not point and not program and c[7]==2 and c[4]==released:
                    buf.clear();continue
                if point or program or c[7] in (1,2):
                    if c[6] not in echoes or time.monotonic()-echoes[c[6]]>=.120:return
                if sock.send(buf)!=CMD.size:return
                buf.clear()

def main():
    if sys.argv[1:]==['--observe']:return observe()
    if sys.argv[1:]==['--power']:
        try:result=power_request(json.loads(sys.stdin.buffer.read(513)))
        except (OSError,ValueError,TypeError):result={'ok':False,'error':'受管电源操作未确认'}
        print(json.dumps(result),flush=True)
        return 0 if result['ok'] else 69
    if sys.argv[1:] in (['--gripper-open'],['--gripper-close']):
        command='open' if sys.argv[1]=='--gripper-open' else 'close'
        try:result=gripper(command)
        except (OSError,ValueError):result={'ok':False,'error':'夹爪回执未收到或端点验证失败；不会自动重试。'}
        print(json.dumps(result),flush=True)
        return 0 if result['ok'] else 69
    if len(sys.argv) in (2,3) and sys.argv[1]=='--reset':
        try:result=reset_lock(expected_pid=int(sys.argv[2]) if len(sys.argv)==3 else None)
        except (OSError,ValueError) as exc:result={'ok':False,'error':str(exc) or '复位端点、权限或回执异常。'}
        print(json.dumps(result,ensure_ascii=False),flush=True)
        return 0 if result['ok'] else 69
    tool_mode=len(sys.argv)==5 and sys.argv[1]=='--session'
    if not tool_mode and sys.argv[1:] not in (['--status'],['--session']):return 64
    info=status()
    if sys.argv[1:] == ['--status'] or info['phase']!='available':
        print(json.dumps(info),flush=True)
        return 0 if sys.argv[1:] == ['--status'] else 69
    with socket.socket(socket.AF_UNIX,socket.SOCK_SEQPACKET) as sock:
        sock.settimeout(.3)
        sock.connect(str(ENDPOINT))
        pid,uid,_=struct.unpack('3i',sock.getsockopt(socket.SOL_SOCKET,socket.SO_PEERCRED,12))
        if uid or legacy():return 69
        try:
            observed=read_observation()
            capable=observed.get('fresh') and observed.get('pid')==pid and observed.get('program_move') is True
        except (OSError,ValueError,TypeError):capable=False
        if tool_mode:
            xyz=bind_tool(sock,list(map(float,sys.argv[2:])))
            print(json.dumps(dict(protocol='AxisTool/1',xyz_m=xyz)),flush=True)
        relay(sock,conflicting=legacy,point_move=point_capable(pid),program_move=bool(capable))
    return 0

if __name__=='__main__':
    try:sys.exit(main())
    except (OSError,ValueError):sys.exit(74)
