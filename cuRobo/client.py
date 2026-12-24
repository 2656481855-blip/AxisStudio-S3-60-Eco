"""Keep planning in a separate CUDA venv. Never import GPU libraries into ROS."""
import json,os,queue,threading,subprocess
from pathlib import Path
HERE=Path(__file__).resolve().parent

class Planner:
    def __init__(self, *, grasp=False):
        self.grasp=grasp
        self.process=None
        self.lock=threading.Lock()
        self.warmed=threading.Event()
    @property
    def status(self):
        if not self.process or self.process.poll() is not None:return 'offline'
        return 'ready' if self.warmed.is_set() else 'warming'
    @staticmethod
    def pump(proc,events,warmed):
        try:
            for line in proc.stdout:
                if line.startswith(b'AXGPU '):
                    event=json.loads(line[6:])
                    if event.get('ready'):warmed.set()
                    else:events.put(event)
        finally:events.put(None)
    def start(self):
        proc=self.process
        if proc and proc.poll() is None:return
        self.close()
        self.events=queue.Queue()
        self.warmed=threading.Event()
        env=dict(os.environ)
        for k in ('PYTHONPATH','PYTHONHOME','VIRTUAL_ENV'):env.pop(k,None)
        env.update(PYTHONNOUSERSITE='1',OMP_NUM_THREADS='2',OPENBLAS_NUM_THREADS='1')
        logdir=HERE.parent/'run'
        logdir.mkdir(exist_ok=True)
        command=[Path.home()/'venvs/curobo/bin/python','-u','-B',HERE/'service.py']
        if self.grasp:command.append('--grasp')
        with (logdir/'curobo.log').open('ab') as log:
            self.process=subprocess.Popen(command,
                cwd=HERE,env=env,stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=log,bufsize=65536)
        threading.Thread(target=self.pump,args=(self.process,self.events,self.warmed),daemon=True).start()
    def call(self,op,data):
        if not self.lock.acquire(False):
            raise ValueError('cuRobo 正在规划，请稍后再试')
        try:
            self.start()
            self.process.stdin.write((json.dumps(dict(op=op,data=data),allow_nan=False)+'\n').encode())
            self.process.stdin.flush()
            result=self.events.get(timeout=110.)
            if result is None or result.get('failed'):raise RuntimeError()
            if 'error' in result:raise ValueError(result['error'])
            return result['plan']
        except (RuntimeError,queue.Empty,EOFError,OSError,KeyError) as exc:
            self.close()
            raise ValueError('cuRobo 服务未完成，请检查 run/curobo.log') from exc
        finally:self.lock.release()
    def close(self):
        p=self.process
        if p is None:return
        self.process=None
        try:p.stdin.close()
        except OSError:pass
        try:p.wait(timeout=3)
        except subprocess.TimeoutExpired:
            p.terminate()
            try:p.wait(timeout=2)
            except subprocess.TimeoutExpired:p.kill(); p.wait(timeout=2)
        p.stdout.close()
