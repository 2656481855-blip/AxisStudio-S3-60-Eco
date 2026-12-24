"""Fixed Linux lifecycle service. No EtherCAT access, signals or forced exit.

ON launches the installed controller. OFF uses its RT disable/confirmation
endpoint and observes that exact instance exit. Offline is not physical power.
"""
from dataclasses import dataclass
import argparse
try:
    import fcntl
except ImportError:  # Pure state-machine tests also run on Windows.
    fcntl=None
import json
import os
from pathlib import Path
import secrets
import socket
import stat
import struct
import subprocess
import threading
import time

INSTALL = Path('/home/seuauto/1009/AxisSpeedJog_20261222')
RUNTIME = Path('/run/axis-jog')
KNOWN_NAMES = {'axis_speed_jog', 'test.out', 'estun_teach_con', 'test_1.6.1_io_f', 'publish_sequenc'}

def identity(value):
    return type(value) is str and len(value)==32 and all(c in '0123456789abcdef' for c in value)

def read_json(path, limit=8192):
    fd=os.open(path,os.O_RDONLY|os.O_NOFOLLOW|os.O_CLOEXEC|os.O_NONBLOCK)
    try:
        info=os.fstat(fd)
        if not stat.S_ISREG(info.st_mode) or info.st_uid or info.st_mode&0o022 or not 0<info.st_size<=limit:
            raise ValueError('untrusted runtime state')
        return json.loads(os.read(fd,limit+1))
    finally:os.close(fd)

@dataclass(frozen=True)
class Feedback:
    pid:int=0
    instance:str=''
    sampled_us:int=0
    axes_enabled:object=None
    stationary:bool=False
    session:bool=False
    idle:bool=False
    ready:bool=False
    power_phase:int=0
    available:bool=True
    error:str=''
    startup_phase:object=None
    startup_issue:object=None
    startup_failed_from:object=None

class InstalledDriver:
    def __init__(self,operator_uid,install=INSTALL,runtime=RUNTIME):
        self.uid,self.install,self.runtime=operator_uid,Path(install),Path(runtime)
        self.binary=self.install/'axis_speed_jog'
        self.child=None
        self.anchor=None
        self.quiet_since=0.

    def _processes(self):
        found=[]
        for entry in Path('/proc').iterdir():
            if not entry.name.isdecimal():continue
            try:
                name=(entry/'comm').read_text().strip()
                if name not in KNOWN_NAMES:continue
                text=(entry/'stat').read_text()
                # /proc and comm survive until the parent reaps a zombie.
                # Such a process cannot own the controller or its endpoints.
                if text[text.rfind(')')+2:][:1] in ('Z','X'):continue
            except (FileNotFoundError,ProcessLookupError):continue
            found.append(int(entry.name))
        return found

    def _instance(self,pid):
        proc=Path('/proc')/str(pid)
        if (proc/'exe').resolve(strict=True)!=self.binary.resolve(strict=True):
            raise ValueError('controller executable differs from fixed installed version')
        text=(proc/'stat').read_text()
        fields=text[text.rfind(')')+2:].split()
        if fields[0]=='Z':raise ProcessLookupError('controller has exited')
        return str(pid)+':'+fields[19]

    def feedback(self):
        if self.child is not None:self.child.poll()
        pids=self._processes()
        if not pids:
            self.anchor=None
            return Feedback(sampled_us=time.monotonic_ns()//1000)
        if len(pids)!=1:
            self.anchor=None
            return Feedback(sampled_us=time.monotonic_ns()//1000,available=False,error='multiple controller processes')
        pid=pids[0]
        instance=''
        startup={}
        try:
            instance=self._instance(pid)
            data=read_json(self.runtime/'state.json')
            endpoint=(self.runtime/'servo-power.sock').lstat()
            if not stat.S_ISSOCK(endpoint.st_mode) or endpoint.st_uid:
                raise ValueError('controller lacks the disable/exit endpoint')
            # The controller may publish while /proc and state.json are read.
            # Compare against a clock sampled after those reads, not before.
            now=time.monotonic_ns()//1000
            fields={'startup_phase':7,'startup_issue':6,'startup_failed_from':6}
            if set(fields)&set(data):
                if any(type(data.get(k)) is not int or not 0<=data[k]<=limit for k,limit in fields.items()):
                    raise ValueError('invalid startup status')
                if data.get('pid')==pid and type(data.get('updated_us')) is int and 0<=now-data['updated_us']<250000:
                    startup={k:data[k] for k in fields}
            if (data.get('pid')!=pid or data.get('communication_ready') is not True or
                    type(data.get('sampled_us')) is not int or not 0<=now-data['sampled_us']<250000):
                raise ValueError('controller feedback is not current')
            q,states=data.get('actual'),data.get('drive_states')
            if (not isinstance(q,list) or len(q)!=6 or any(type(x) is not int for x in q) or
                    not isinstance(states,list) or len(states)!=6 or any(type(x) is not int for x in states)):
                raise ValueError('invalid controller feedback')
            if self.anchor is None or self.anchor[0]!=instance or any(abs(a-b)>4 for a,b in zip(q,self.anchor[1])):
                self.anchor,self.quiet_since=(instance,q),time.monotonic()
            return Feedback(pid,instance,data['sampled_us'],[(s&0x6f)==0x27 for s in states],
                time.monotonic()-self.quiet_since>=.3,data.get('session') is True,
                data.get('state') in (0,1,5),data.get('ready') is True,data.get('power_phase',0),
                **startup)
        except (OSError,ValueError,KeyError,TypeError) as exc:
            self.anchor=None
            return Feedback(pid=pid,instance=instance,sampled_us=time.monotonic_ns()//1000,
                available=False,error=str(exc),**startup)

    def start(self):
        if self._processes():raise ValueError('controller appeared before launch')
        if not self.binary.is_file() or self.binary.is_symlink():raise ValueError('installed controller missing or symlinked')
        log=os.open(self.runtime/'controller.log',os.O_CREAT|os.O_APPEND|os.O_WRONLY|os.O_NOFOLLOW,0o640)
        try:
            os.fchown(log,0,self.runtime.stat().st_gid)
            os.fchmod(log,0o640)
            self.child=subprocess.Popen([str(self.binary),'--operator-enable-servo','--operator-uid',str(self.uid)],
                cwd=self.install,stdin=subprocess.DEVNULL,stdout=log,stderr=log,close_fds=True,
                start_new_session=True,env={'PATH':'/usr/bin:/bin','LANG':'C.UTF-8'})
        finally:os.close(log)
        return self.child.pid

    def start_alive(self,pid):
        return self.child is not None and self.child.pid==pid and self.child.poll() is None

    def disable_and_exit(self,before):
        if self._instance(before.pid)!=before.instance:raise ValueError('controller instance changed')
        endpoint=self.runtime/'servo-power.sock'
        info=endpoint.lstat()
        if not stat.S_ISSOCK(info.st_mode) or info.st_uid:raise ValueError('invalid controller power endpoint')
        with socket.socket(socket.AF_UNIX,socket.SOCK_SEQPACKET) as channel:
            channel.settimeout(14.)
            channel.connect(str(endpoint))
            pid,uid,_=struct.unpack('3i',channel.getsockopt(socket.SOL_SOCKET,socket.SO_PEERCRED,12))
            if uid or pid!=before.pid or self._instance(pid)!=before.instance:
                raise ValueError('power endpoint belongs to another controller')
            if channel.send(b'DISABLE_EXIT\n')!=13:raise OSError('short disable request')
            reply=json.loads(channel.recv(2049))
            if reply!={'ok':True,'pid':pid,'disabled_confirmed':True}:
                raise ValueError(reply.get('error','disable not confirmed') if isinstance(reply,dict) else 'invalid disable receipt')
        deadline=time.monotonic()+3.
        while time.monotonic()<deadline:
            if self.child is not None and self.child.pid==pid:self.child.poll()
            try:
                if self._instance(pid)!=before.instance:return
            except (OSError,ProcessLookupError):return
            time.sleep(.02)
        raise TimeoutError('disabled acknowledged but controller exit unconfirmed')

class Supervisor:
    def __init__(self,driver,timeout=95.):
        self.driver,self.timeout=driver,timeout
        self.lock=threading.Lock()
        self.revision=secrets.token_hex(16)
        self.owner=''
        self.instance=None
        self.pending=False
        self.error=''
        self.disabled_confirmed=False

    def _status(self,f):
        if not f.available:self.disabled_confirmed=False
        # Availability and process identity are independent. An expired or
        # unreadable sample is unknown, not evidence of a different process.
        instance=f.instance or ('offline' if f.available and not f.pid else None)
        if self.instance is None:self.instance=instance
        elif instance is not None and instance!=self.instance and not self.pending:
            self.revision=secrets.token_hex(16)
            self.instance=instance
            self.owner=''
            self.disabled_confirmed=False
        state='unknown' if not f.available else 'running' if f.pid else 'offline'
        if self.pending:state='pending'
        return dict(protocol='AxisPower/2',revision=self.revision,owner=self.owner,state=state,
            pid=f.pid,axes_enabled=f.axes_enabled,sampled_us=time.monotonic_ns()//1000,
            feedback_us=f.sampled_us if f.pid and f.available else None,stationary=f.stationary,
            can_on=not self.pending and f.available and not f.pid,
            can_off=not self.pending and f.available and f.pid>1 and f.stationary and f.idle and f.power_phase==0,
            disabled_confirmed=self.disabled_confirmed and not f.pid,error=self.error or f.error)

    def snapshot(self):
        with self.lock:return self._status(self.driver.feedback())

    def handle(self,request):
        if (type(request) is not dict or set(request)!={'protocol','action','owner','revision','request'} or
                request['protocol']!='AxisPower/2' or request['action'] not in ('on','off') or
                not all(identity(request[k]) for k in ('owner','revision','request'))):
            raise ValueError('invalid power request')
        if not self.lock.acquire(blocking=False):raise ValueError('power operation in progress')
        try:
            old=self.driver.feedback()
            status=self._status(old)
            action=request['action']
            if request['revision']!=self.revision or not status['can_'+action] or (action=='off' and old.session):
                raise ValueError('power conditions changed; release the motion session first')
            self.revision=secrets.token_hex(16)
            self.pending,self.owner,self.error=True,request['owner'],''
            self.disabled_confirmed=False
            if action=='on':
                pid=self.driver.start()
                deadline=time.monotonic()+self.timeout
                while time.monotonic()<deadline:
                    current=self.driver.feedback()
                    if current.pid==pid and current.startup_phase==7:
                        raise ValueError('上电未完成：启动阶段 '+str(current.startup_failed_from)+
                                         '，原因码 '+str(current.startup_issue)+'；请先下电再重新上电')
                    if (current.pid==pid and current.available and current.ready and
                            current.axes_enabled is not None and len(current.axes_enabled)==6 and all(current.axes_enabled)):
                        self.instance=current.instance
                        break
                    if not current.pid and not self.driver.start_alive(pid):
                        raise ValueError('controller exited during startup; read controller.log')
                    time.sleep(.04)
                else:raise TimeoutError('servo startup not confirmed; controller was not killed')
            else:
                self.driver.disable_and_exit(old)
                # The executable link can disappear before the final /proc
                # scan stops reporting this exact exiting instance. Observe
                # that transition; never resend DISABLE_EXIT or signal it.
                deadline=time.monotonic()+3.
                while True:
                    current=self.driver.feedback()
                    if current.available and not current.pid:break
                    if current.pid!=old.pid or current.instance and current.instance!=old.instance:
                        raise ValueError(current.error or 'another controller exists after exit')
                    if time.monotonic()>=deadline:
                        raise TimeoutError('disabled acknowledged but controller exit unconfirmed')
                    time.sleep(.02)
                self.disabled_confirmed=True
                self.instance='offline'
            return dict(ok=True,request=request['request'],revision=self.revision)
        except (OSError,ValueError,TimeoutError) as exc:
            self.error=str(exc)
            raise
        finally:
            self.pending=False
            self.lock.release()

def publish(manager,directory):
    payload=json.dumps(manager.snapshot(),separators=(',',':')).encode()
    name=directory/('power.'+secrets.token_hex(8)+'.new')
    fd=os.open(name,os.O_CREAT|os.O_EXCL|os.O_WRONLY|os.O_CLOEXEC,0o644)
    try:
        os.fchmod(fd,0o644)  # Independent of the root service's restrictive umask.
        if os.write(fd,payload)!=len(payload):raise OSError('short status write')
    finally:os.close(fd)
    os.replace(name,directory/'power.json')

def serve(manager,operator_uid,stop,directory=RUNTIME):
    directory=Path(directory)
    meta=directory.lstat()
    if fcntl is None or not stat.S_ISDIR(meta.st_mode) or meta.st_uid or meta.st_mode&0o022 or os.geteuid() or operator_uid<=0:
        raise PermissionError('invalid runtime directory or service identity')
    lockfd=os.open(directory/'power.lock',os.O_CREAT|os.O_RDWR|os.O_NOFOLLOW|os.O_CLOEXEC,0o600)
    fcntl.flock(lockfd,fcntl.LOCK_EX|fcntl.LOCK_NB)
    endpoint=directory/'power.sock'
    if endpoint.exists():
        old=endpoint.lstat()
        if not stat.S_ISSOCK(old.st_mode) or old.st_uid:raise ValueError('unexpected power endpoint')
        with socket.socket(socket.AF_UNIX,socket.SOCK_SEQPACKET) as probe:
            try:probe.connect(str(endpoint))
            except ConnectionRefusedError:
                if endpoint.lstat().st_ino!=old.st_ino:raise ValueError('power endpoint changed')
                endpoint.rename(directory/('power.sock.stale-'+secrets.token_hex(8)))
            else:raise ValueError('power service already owns endpoint')
    with socket.socket(socket.AF_UNIX,socket.SOCK_SEQPACKET) as server:
        server.bind(str(endpoint));inode=endpoint.lstat().st_ino
        os.chown(endpoint,0,meta.st_gid);os.chmod(endpoint,0o660)
        server.listen(4);server.settimeout(.05)
        try:
            while not stop.is_set():
                publish(manager,directory)
                try:peer,_=server.accept()
                except socket.timeout:continue
                with peer:
                    peer.settimeout(.5)
                    try:
                        _,uid,_=struct.unpack('3i',peer.getsockopt(socket.SOL_SOCKET,socket.SO_PEERCRED,12))
                        if uid not in (0,operator_uid):continue
                        raw=peer.recv(1025)
                        if not 0<len(raw)<=1024:raise ValueError('invalid request size')
                        reply=manager.handle(json.loads(raw))
                    except (ValueError,OSError,TypeError,TimeoutError) as exc:
                        reply={'ok':False,'error':str(exc)}
                    publish(manager,directory)
                    try:peer.sendall(json.dumps(reply).encode())
                    except OSError:pass
        finally:
            if endpoint.exists() and endpoint.lstat().st_ino==inode:endpoint.unlink()
            os.close(lockfd)

def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--operator-uid',type=int,required=True)
    args=parser.parse_args()
    if os.geteuid() or args.operator_uid<=0:raise PermissionError('root service and explicit operator uid required')
    import pwd
    account=pwd.getpwuid(args.operator_uid)
    RUNTIME.mkdir(mode=0o750,exist_ok=True)
    info=RUNTIME.lstat()
    if not stat.S_ISDIR(info.st_mode) or info.st_uid or info.st_mode&0o022:raise PermissionError('invalid runtime directory')
    os.chown(RUNTIME,0,account.pw_gid)
    serve(Supervisor(InstalledDriver(args.operator_uid)),args.operator_uid,threading.Event())

if __name__=='__main__':main()
