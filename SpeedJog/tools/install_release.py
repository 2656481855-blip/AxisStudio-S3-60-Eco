#!/usr/bin/env python3
"""Install a reviewed AxisRelease/1 bundle. Never start/stop any controller.

Production destinations are constants; only the input bundle is an argument.
Tests inject temporary destinations and fake process/command functions.
"""
import argparse
from contextlib import ExitStack
from dataclasses import dataclass
import datetime
import hashlib
import json
import os
from pathlib import Path
import re
import secrets
import stat
import subprocess
import tempfile

INSTALL = Path('/home/seuauto/1009/AxisSpeedJog_20261222')
SYSTEMD = Path('/etc/systemd/system')
RUNTIME = Path('/run/axis-jog')
UNIT = 'axis-power@.service'
ARCHIVE = 'SpeedJog_deployed_source.tar.gz'
FILES = {'axis_speed_jog':0o755, 'ipc_link.py':0o644, 'power_supervisor.py':0o644,
         'read_startup':0o755, ARCHIVE:0o644, 'BUILD_MANIFEST.json':0o644, UNIT:0o644}
CONTROLLERS = {'axis_speed_jog','test.out','estun_teach_con','test_1.6.1_io_f','publish_sequenc'}
CHUNK = 1024*1024


class InstallError(RuntimeError):
    pass


@dataclass(frozen=True)
class Layout:
    install:Path=INSTALL
    systemd:Path=SYSTEMD
    runtime:Path=RUNTIME


@dataclass(frozen=True)
class Operator:
    uid:int
    gid:int


def unique_object(pairs):
    result={}
    for key,value in pairs:
        if key in result:raise InstallError('duplicate manifest key: '+key)
        result[key]=value
    return result


def directory_chain(path):
    """Reject symlink components, including existing parent directories."""
    path=Path(os.path.abspath(path))
    for item in reversed((path,*path.parents)):
        info=item.lstat()
        if not stat.S_ISDIR(info.st_mode):raise InstallError('not a real directory: '+str(item))
    return path


def stamp(info):
    return (info.st_dev,info.st_ino,info.st_size,info.st_mtime_ns,stat.S_IMODE(info.st_mode),info.st_uid,info.st_gid)


def digest_file(path):
    fd=os.open(path,os.O_RDONLY|os.O_NOFOLLOW|os.O_CLOEXEC|os.O_NONBLOCK)
    try:
        before=os.fstat(fd)
        if not stat.S_ISREG(before.st_mode):raise InstallError('not a regular file: '+str(path))
        h=hashlib.sha256()
        while True:
            chunk=os.read(fd,CHUNK)
            if not chunk:break
            h.update(chunk)
        if stamp(before)!=stamp(os.fstat(fd)):raise InstallError('file changed while reading: '+str(path))
        return h.hexdigest(),before
    finally:os.close(fd)


def copy_exact(source,dest,sha,size,mode,uid,gid):
    source_fd=os.open(source,os.O_RDONLY|os.O_NOFOLLOW|os.O_CLOEXEC|os.O_NONBLOCK)
    target_fd=None
    try:
        before=os.fstat(source_fd)
        if not stat.S_ISREG(before.st_mode) or before.st_size!=size:raise InstallError('payload size/type changed: '+str(source))
        target_fd=os.open(dest,os.O_WRONLY|os.O_CREAT|os.O_EXCL|os.O_CLOEXEC|os.O_NOFOLLOW,0o600)
        h=hashlib.sha256();count=0
        while True:
            chunk=os.read(source_fd,CHUNK)
            if not chunk:break
            count+=len(chunk);h.update(chunk)
            view=memoryview(chunk)
            while view:
                written=os.write(target_fd,view)
                if written<=0:raise OSError('short copy')
                view=view[written:]
        if count!=size or h.hexdigest()!=sha or stamp(before)!=stamp(os.fstat(source_fd)):
            raise InstallError('SHA256/size mismatch: '+source.name)
        os.fchown(target_fd,uid,gid);os.fchmod(target_fd,mode);os.fsync(target_fd)
    finally:
        os.close(source_fd)
        if target_fd is not None:os.close(target_fd)


def fsync_dir(path):
    fd=os.open(path,os.O_RDONLY|os.O_DIRECTORY|os.O_NOFOLLOW|os.O_CLOEXEC)
    try:os.fsync(fd)
    finally:os.close(fd)


def save_json(path,data):
    raw=(json.dumps(data,ensure_ascii=False,indent=2)+'\n').encode()
    temporary=path.with_name('.'+path.name+'.'+secrets.token_hex(6))
    fd=os.open(temporary,os.O_CREAT|os.O_EXCL|os.O_WRONLY|os.O_CLOEXEC|os.O_NOFOLLOW,0o600)
    try:
        with os.fdopen(fd,'wb',closefd=False) as handle:
            handle.write(raw);handle.flush();os.fsync(fd)
    finally:os.close(fd)
    os.replace(temporary,path);fsync_dir(path.parent)


def scan_controllers():
    found=[]
    for entry in Path('/proc').iterdir():
        if not entry.name.isdecimal():continue
        try:name=(entry/'comm').read_text().strip()
        except FileNotFoundError:continue
        if name in CONTROLLERS:found.append({'pid':int(entry.name),'name':name})
    return found


def daemon_reload():
    subprocess.run(['/usr/bin/systemctl','daemon-reload'],check=True,timeout=20,
                   stdin=subprocess.DEVNULL,capture_output=True,text=True)


def verify_bundle(bundle,manifest_sha,stage):
    bundle=directory_chain(bundle)
    if not re.fullmatch(r'[0-9a-fA-F]{64}',manifest_sha):raise InstallError('explicit RELEASE.json SHA256 is required')
    manifest=bundle/'RELEASE.json'
    actual,info=digest_file(manifest)
    if actual!=manifest_sha.lower() or info.st_size>65536:raise InstallError('RELEASE.json SHA256/size mismatch')
    fd=os.open(manifest,os.O_RDONLY|os.O_NOFOLLOW|os.O_CLOEXEC)
    try:raw=os.read(fd,65537)
    finally:os.close(fd)
    if hashlib.sha256(raw).hexdigest()!=actual:raise InstallError('manifest changed')
    data=json.loads(raw.decode('utf-8'),object_pairs_hook=unique_object)
    if (type(data) is not dict or set(data)!={'schema','release_id','files'} or data['schema']!='AxisRelease/1' or
        type(data['release_id']) is not str or not re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9._-]{0,63}',data['release_id']) or
        type(data['files']) is not dict or set(data['files'])!=set(FILES)):
        raise InstallError('invalid release schema, release id or fixed payload set')
    for name,item in data['files'].items():
        if (type(item) is not dict or set(item)!={'sha256','size'} or type(item['sha256']) is not str or
            not re.fullmatch(r'[0-9a-fA-F]{64}',item['sha256']) or type(item['size']) is not int or item['size']<=0):
            raise InstallError('invalid manifest metadata: '+name)
        copy_exact(bundle/name,stage/name,item['sha256'].lower(),item['size'],0o600,0,0)
        item['sha256']=item['sha256'].lower()
    # Detect wrong-platform binaries without executing anything from the bundle.
    for name in ('axis_speed_jog','read_startup'):
        with (stage/name).open('rb') as f:header=f.read(20)
        if len(header)!=20 or header[:6]!=b'\x7fELF\x02\x01' or header[18:20]!=b'\x3e\x00':
            raise InstallError('expected Linux x86-64 ELF: '+name)
    import configparser
    unit=configparser.ConfigParser(interpolation=None,strict=True)
    unit.read_string((stage/UNIT).read_text(encoding='utf-8'))
    expected={'user':'root','workingdirectory':str(INSTALL),'killmode':'process',
              'execstart':'/usr/bin/python3 -B -I '+str(INSTALL)+'/power_supervisor.py --operator-uid %i'}
    if not unit.has_section('Service') or any(unit['Service'].get(k)!=v for k,v in expected.items()) or any(
        k.startswith('exec') and k!='execstart' for k in unit['Service']):
        raise InstallError('service unit does not match the reviewed fixed lifecycle command')
    return data,raw


class Installer:
    def __init__(self,layout,operator,processes=scan_controllers,reload=daemon_reload):
        self.layout,self.operator,self.processes,self.reload=layout,operator,processes,reload
        self.committed=[]
        self.parents={}

    def no_controllers(self):
        found=self.processes()
        if found:raise InstallError('controller is running; nothing will be stopped: '+json.dumps(found))

    def target(self,name):
        return (self.layout.systemd if name==UNIT else self.layout.install)/name

    def secure_parent(self,path):
        directory_chain(path)
        info=path.lstat()
        if (info.st_dev,info.st_ino)!=self.parents[path]:raise InstallError('destination directory changed: '+str(path))

    def atomic(self,source,target,item,mode,uid,gid,commit_name=None):
        self.secure_parent(target.parent)
        temp=target.with_name('.release-'+target.name+'-'+secrets.token_hex(8))
        try:
            copy_exact(source,temp,item['sha256'],item['size'],mode,uid,gid)
            self.secure_parent(target.parent)
            installed_stamp=stamp(temp.lstat())
            os.replace(temp,target)
            if commit_name is not None:self.committed.append((commit_name,installed_stamp))
            fsync_dir(target.parent)
        finally:
            if temp.exists():temp.unlink()

    def _locks(self,stack):
        import fcntl
        runtime=self.layout.runtime
        directory_chain(runtime.parent)
        if not runtime.exists():runtime.mkdir(mode=0o750);os.chown(runtime,0,self.operator.gid);os.chmod(runtime,0o750)
        directory_chain(runtime)
        info=runtime.lstat()
        if info.st_uid or info.st_mode&0o022:raise InstallError('untrusted runtime directory')
        for name in ('power.lock','speed.lock'):
            fd=os.open(runtime/name,os.O_CREAT|os.O_RDWR|os.O_NOFOLLOW|os.O_CLOEXEC|os.O_NONBLOCK,0o600)
            stack.callback(os.close,fd)
            meta=os.fstat(fd)
            if not stat.S_ISREG(meta.st_mode) or meta.st_uid or meta.st_mode&0o022:raise InstallError('invalid lifecycle lock')
            try:fcntl.flock(fd,fcntl.LOCK_EX|fcntl.LOCK_NB)
            except BlockingIOError:raise InstallError(name+' is held; stop the lifecycle service/controller manually first')

    def install(self,bundle,manifest_sha):
        if os.name!='posix' or os.geteuid()!=0:raise InstallError('Linux root is required')
        self.committed=[]
        with tempfile.TemporaryDirectory(prefix='axis-release-verified-') as staging,ExitStack() as stack:
            stage=Path(staging)
            release,manifest_raw=verify_bundle(bundle,manifest_sha,stage)
            self.no_controllers();self._locks(stack);self.no_controllers()
            target=self.layout.install
            directory_chain(target.parent);directory_chain(self.layout.systemd)
            unit_dir=self.layout.systemd.lstat()
            if unit_dir.st_uid or unit_dir.st_mode&0o022:raise InstallError('untrusted systemd directory')
            existed=target.exists()
            if not existed:target.mkdir(mode=0o755)
            directory_chain(target)
            previous=target.lstat()
            if previous.st_uid not in (0,self.operator.uid):raise InstallError('unexpected installation directory owner')
            self.parents={p:(p.stat().st_dev,p.stat().st_ino) for p in (target,self.layout.systemd)}
            marker=target/'.release-installing.json'
            if marker.exists() or marker.is_symlink():raise InstallError('unfinished installation marker exists: '+str(marker))
            backups=target/'.release-backups'
            if not backups.exists():backups.mkdir(mode=0o700)
            directory_chain(backups)
            meta=backups.lstat()
            if meta.st_uid or stat.S_IMODE(meta.st_mode)!=0o700:raise InstallError('untrusted backup directory')
            tag=datetime.datetime.now(datetime.timezone.utc).strftime('%Y%m%dT%H%M%SZ')+'-'+release['release_id']+'-'+secrets.token_hex(4)
            backup=backups/tag;backup.mkdir(mode=0o700)
            record={'schema':'AxisInstallBackup/1','release_id':release['release_id'],'manifest_sha256':manifest_sha.lower(),
                    'status':'prepared','directory':{'existed':existed,'uid':previous.st_uid,'gid':previous.st_gid,'mode':stat.S_IMODE(previous.st_mode)},'files':{}}
            for name in FILES:
                path=self.target(name)
                try:info=path.lstat()
                except FileNotFoundError:record['files'][name]={'existed':False};continue
                if not stat.S_ISREG(info.st_mode):raise InstallError('unexpected destination type: '+str(path))
                sha,checked=digest_file(path)
                if stamp(info)!=stamp(checked):raise InstallError('destination changed: '+name)
                old={'existed':True,'sha256':sha,'size':info.st_size,'uid':info.st_uid,'gid':info.st_gid,
                     'mode':stat.S_IMODE(info.st_mode),'stamp':list(stamp(info))}
                copy_exact(path,backup/name,sha,info.st_size,old['mode'],old['uid'],old['gid'])
                record['files'][name]=old
            (backup/'RELEASE.json').write_bytes(manifest_raw);os.chmod(backup/'RELEASE.json',0o600)
            save_json(backup/'BACKUP.json',record)
            save_json(marker,{'backup':str(backup),'release_id':release['release_id']})
            try:
                os.chown(target,0,self.operator.gid);os.chmod(target,0o755)
                for name,mode in FILES.items():
                    self.no_controllers()
                    path=self.target(name);old=record['files'][name]
                    try:current=path.lstat()
                    except FileNotFoundError:current=None
                    if old['existed'] and (current is None or list(stamp(current))!=old['stamp']):
                        raise InstallError('destination changed before replacement: '+name)
                    if not old['existed'] and current is not None:raise InstallError('destination appeared: '+name)
                    self.atomic(stage/name,path,release['files'][name],mode,0,0 if name==UNIT else self.operator.gid,name)
                self.no_controllers()
                self.reload()  # Fixed daemon-reload only; never enable/start/stop.
                self.no_controllers()
                for name in FILES:
                    sha,info=digest_file(self.target(name))
                    if sha!=release['files'][name]['sha256'] or info.st_uid or stat.S_IMODE(info.st_mode)!=FILES[name]:
                        raise InstallError('installed verification failed: '+name)
                record['status']='installed';save_json(backup/'BACKUP.json',record)
                marker.unlink();fsync_dir(target)
                return {'ok':True,'release_id':release['release_id'],'backup':str(backup),
                        'installed':list(FILES),'daemon_reloaded':True,'started':False}
            except BaseException as failure:
                errors=[]
                for name,committed_stamp in reversed(self.committed):
                    try:
                        path=self.target(name);old=record['files'][name]
                        if stamp(path.lstat())!=committed_stamp:raise InstallError('installed file changed externally')
                        if old['existed']:self.atomic(backup/name,path,old,old['mode'],old['uid'],old['gid'])
                        else:path.unlink();fsync_dir(path.parent)
                    except BaseException as exc:errors.append(name+': '+str(exc))
                try:os.chown(target,previous.st_uid,previous.st_gid);os.chmod(target,stat.S_IMODE(previous.st_mode))
                except OSError as exc:errors.append('directory: '+str(exc))
                try:self.reload()
                except BaseException as exc:errors.append('daemon-reload after rollback: '+str(exc))
                record['status']='rollback_failed' if errors else 'rolled_back'
                record['failure']=str(failure);record['rollback_errors']=errors
                save_json(backup/'BACKUP.json',record)
                if not errors:marker.unlink();fsync_dir(target)
                raise InstallError('installation failed; '+record['status']+'; backup='+str(backup)+'; '+str(failure)+
                                   ('; '+ '; '.join(errors) if errors else '')) from failure


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--release-dir',type=Path,required=True)
    parser.add_argument('--manifest-sha256',required=True)
    args=parser.parse_args()
    if os.name!='posix' or os.geteuid()!=0:raise InstallError('run with Linux root; no install was attempted')
    import pwd
    account=pwd.getpwnam('seuauto')
    result=Installer(Layout(),Operator(account.pw_uid,account.pw_gid)).install(args.release_dir,args.manifest_sha256)
    print(json.dumps(result,ensure_ascii=False))


if __name__=='__main__':
    try:main()
    except (InstallError,OSError,ValueError,KeyError) as error:
        raise SystemExit('INSTALL REFUSED/FAILED: '+str(error))
