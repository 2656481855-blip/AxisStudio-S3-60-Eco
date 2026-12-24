"""Explicit Windows PREOP maintenance reader. The web app only reads the buffer.
No bus acquisition, write, reset or enable. Exit when another bus owner starts.
"""
import http.client, json, math, mmap, os, struct, subprocess, sys, time
from pathlib import Path

NAME=r'Local\AxisStudio.SpeedJog.Preop.1'
FRAME=struct.Struct('<QQ6i6H6H6BQ')
EXPIRE_MS=2900
REMOTE=r"""set -eu
export LC_ALL=C
ec=/usr/local/bin/ethercat
test "$(stat -Lc '%U:%G:%a' "$ec")" = root:root:755
sudo -S -p '' -- "$ec" master | grep -q 'Active: no'
idle() {
    ! pgrep -x 'axis_speed_jog|test[.]out|estun_teach_con' >/dev/null &&
    sudo -n -- "$ec" master | grep -q 'Active: no' &&
    sl=$(sudo -n -- "$ec" slaves) &&
    test "$(echo "$sl" | grep -Ec '^[1-6] +0:[1-6] +PREOP +[+] +Cobot ServoDrive')" = 6
}
idle || exit 21
for j in 1 2 3 4 5 6; do
    info=$(sudo -n -- "$ec" slaves -p "$j" -v)
    echo "$info" | grep -q "Master 0, Slave $j ==="
    echo "$info" | grep -q 'Vendor Id: *0x0000060a'
    echo "$info" | grep -q 'Product code: *0xed310001'
done
echo READY
while IFS= read -r directive; do
    test "$directive" = sample || continue
    idle || exit 22
    q=''; states=''; errors=''; regs=''
    for j in 1 2 3 4 5 6; do
        sudo -n -- "$ec" master | grep -q 'Active: no' || exit 23
        v=$(sudo -n -- "$ec" upload -p "$j" -t int32 0x6064 0)
        q="$q ${v##* }"
        v=$(sudo -n -- "$ec" upload -p "$j" -t uint16 0x6041 0)
        states="$states ${v##* }"
        v=$(sudo -n -- "$ec" upload -p "$j" -t uint16 0x603f 0)
        errors="$errors ${v##* }"
        v=$(sudo -n -- "$ec" upload -p "$j" -t uint8 0x1001 0)
        regs="$regs ${v##* }"
    done
    idle || exit 24
    echo "S$q$states$errors$regs"
done"""


def pack(line,start,end):
    fields=line.split()
    if len(fields)!=25 or fields[0]!=b'S' or end<start:raise ValueError('Invalid standby sample')
    return FRAME.pack(start,end,*map(int,fields[1:]),start)


def unpack(raw,now_us,zero,signs):
    start,end,*values,check=FRAME.unpack(raw)
    if not (start==check and 0<start<=end<=now_us and now_us-start<EXPIRE_MS*1000):return None
    q=[math.radians((v*360/(1<<19)-z)/s) for v,z,s in zip(values[:6],zero,signs)]
    if len(q)!=6 or not all(abs(v)<2*math.pi for v in q):return None
    sw,errors,regs=values[6:12],values[12:18],values[18:24]
    fault=[i+1 for i,s in enumerate(sw) if s&8]
    enabled=[i+1 for i,s in enumerate(sw) if s&0x6f==0x27]
    labels=[]
    if enabled:
        label='六轴' if len(enabled)==6 else ' '.join('J%d'%i for i in enabled)
        labels.append(label+'仍报告使能，控制进程已退出，请现场核实停机')
    if fault:
        labels.append(('六轴' if len(fault)==6 else ' '.join('J%d'%i for i in fault))+'驱动故障')
        if any(errors):labels.append(' / '.join('0x%04X'%x for x in sorted(set(errors)) if x))
        if any(reg&4 for reg in regs):labels.append('电压异常标志')
    elif not enabled:labels.append('总线空闲，未确认下电')
    labels.append(' / '.join('0x%04X'%x for x in sorted(set(sw))))
    message=' · '.join(labels+['编码器顺序采样，仅供查看'])
    return dict(source='preop-diagnostic',q=q,t=start,age_ms=(now_us-start)/1000,
        controller=dict(standby=True,drive_fault=bool(fault),enabled_axes=enabled,drive_states=sw,errors=errors,
            error_registers=regs,ready=False,session=False,locked=False,point_move=False,
            communication_ready=False,initialized=False,state=-1,reason=0)),message


def snapshot(zero,signs):
    if os.name!='nt':return None
    try:
        with mmap.mmap(-1,FRAME.size,tagname=NAME,access=mmap.ACCESS_READ) as buf:
            return unpack(buf[:],time.monotonic_ns()//1000,zero,signs)
    except (OSError,ValueError,struct.error):return None


def connected():
    h=http.client.HTTPConnection('127.0.0.1',8786,timeout=1)
    try:
        h.request('GET','/health')
        response=h.getresponse()
        data=json.loads(response.read(2048))
        return response.status==200 and data.get('app')=='SpeedJog' and data.get('observing') is True
    finally:h.close()


def main():
    if os.name!='nt' or sys.argv[1:]!=['--observe-idle']:return 64
    if not connected():return 72
    ssh=Path(os.environ['SystemRoot'])/'System32/OpenSSH/ssh.exe'
    base=Path(os.environ['LOCALAPPDATA'])/'AxisSpeedJog'
    ask=base/'AskPass.exe'
    env=dict(os.environ,SSH_ASKPASS=str(ask),SSH_ASKPASS_REQUIRE='force',
             DISPLAY='axis-speedjog',SPEEDJOG_CREDENTIAL_FILE=str(base/'credential.bin'))
    args=[str(ssh),'-T','-F','none','-b','192.168.10.20','-o','StrictHostKeyChecking=yes',
          '-o','UpdateHostKeys=no','-o','ClearAllForwardings=yes','-o','ForwardAgent=no',
          '-o','ForwardX11=no','-o','ConnectTimeout=5','-o','NumberOfPasswordPrompts=1',
          '-o','ServerAliveInterval=3','-o','ServerAliveCountMax=2','seuauto@192.168.10.10',REMOTE]
    with mmap.mmap(-1,FRAME.size,tagname=NAME) as buf:
        if buf[:8]!=bytes(8):return 73
        with subprocess.Popen(args,stdin=subprocess.PIPE,stdout=subprocess.PIPE,env=env,
                              creationflags=subprocess.CREATE_NO_WINDOW) as peer:
            try:
                # Pass through pipes only, never via arguments or the web process.
                subprocess.run([str(ask)],env=env,stdout=peer.stdin,check=True,timeout=4,
                               creationflags=subprocess.CREATE_NO_WINDOW)
                if peer.stdout.readline(64).strip()!=b'READY':return 71
                first=True
                while peer.poll() is None and connected():
                    start=time.monotonic_ns()//1000
                    peer.stdin.write(b'sample\n')
                    peer.stdin.flush()
                    line=peer.stdout.readline(512)
                    if not line:
                        print('Standby channel closed',peer.wait(timeout=2),flush=True)
                        break
                    end=time.monotonic_ns()//1000
                    buf[:]=pack(line,start,end)
                    if first:
                        print('PREOP read-only, first sweep %.0f ms'%((end-start)/1000),flush=True)
                        first=False
                    time.sleep(.38)
            finally:
                buf[:]=bytes(FRAME.size)
                peer.stdin.close()
    return 0


if __name__=='__main__':
    try:sys.exit(main())
    except (OSError,subprocess.SubprocessError,ValueError,struct.error) as error:
        import traceback
        print('PREOP read stopped',type(error).__name__,getattr(error,'errno',None),
              [f.lineno for f in traceback.extract_tb(error.__traceback__) if f.filename==__file__],file=sys.stderr)
        sys.exit(74)
