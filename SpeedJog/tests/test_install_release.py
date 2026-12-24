"""Linux-root temporary-directory tests. No real install, /proc scan or systemctl."""
import hashlib
import json
import os
from pathlib import Path
import stat
import sys
import tempfile
import unittest
from unittest.mock import patch

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'tools'))
import install_release as deploy


def describe(path):
    info=path.lstat()
    return path.read_bytes(),info.st_uid,info.st_gid,stat.S_IMODE(info.st_mode)


@unittest.skipUnless(os.name=='posix' and os.geteuid()==0,'isolated Linux root fixture required')
class Installation(unittest.TestCase):
    def setUp(self):
        self.temp=tempfile.TemporaryDirectory(prefix='axis-install-test-')
        self.addCleanup(self.temp.cleanup)
        self.root=Path(self.temp.name)
        self.bundle=self.root/'bundle';self.bundle.mkdir()
        self.install=self.root/'install';self.install.mkdir();os.chown(self.install,1000,1000);os.chmod(self.install,0o750)
        self.systemd=self.root/'units';self.systemd.mkdir()
        self.runtime=self.root/'runtime';self.runtime.mkdir();os.chown(self.runtime,0,1000);os.chmod(self.runtime,0o750)
        self.layout=deploy.Layout(self.install,self.systemd,self.runtime)
        self.operator=deploy.Operator(1000,1000)
        self.commands=[]
        self.payload={name:('payload:'+name+'\n').encode() for name in deploy.FILES}
        for name in ('axis_speed_jog','read_startup'):
            data=bytearray(64);data[:6]=b'\x7fELF\x02\x01';data[18:20]=b'\x3e\x00';self.payload[name]=bytes(data)
        self.payload[deploy.UNIT]=(ROOT/'web'/deploy.UNIT).read_bytes()
        self.payload['BUILD_MANIFEST.json']=b'{"build_evidence":"unchanged opaque payload"}\n'
        for name,raw in self.payload.items():(self.bundle/name).write_bytes(raw)
        self.manifest={'schema':'AxisRelease/1','release_id':'live-workbench-20261223r2',
            'files':{name:{'size':len(raw),'sha256':hashlib.sha256(raw).hexdigest()} for name,raw in self.payload.items()}}
        self.sha=self.write_manifest()
        self.previous={}
        for name in ('axis_speed_jog','ipc_link.py','power_supervisor.py',deploy.UNIT):
            path=self.target(name);path.write_bytes(('old:'+name).encode())
            os.chown(path,0 if name==deploy.UNIT else 1000,1000)
            os.chmod(path,0o640 if name!=deploy.UNIT else 0o644)
            self.previous[name]=describe(path)
        self.history=self.install/'historical-points.json';self.history.write_bytes(b'keep all historical points')
        self.history_before=describe(self.history)

    def target(self,name):return (self.systemd if name==deploy.UNIT else self.install)/name
    def write_manifest(self):
        raw=json.dumps(self.manifest,separators=(',',':')).encode()
        (self.bundle/'RELEASE.json').write_bytes(raw)
        return hashlib.sha256(raw).hexdigest()
    def installer(self,processes=lambda:[],reload=None):
        return deploy.Installer(self.layout,self.operator,processes,
            reload if reload is not None else lambda:self.commands.append(['daemon-reload']))
    def unchanged(self):
        for name,before in self.previous.items():self.assertEqual(describe(self.target(name)),before,name)
        for name in set(deploy.FILES)-set(self.previous):self.assertFalse(self.target(name).exists(),name)
        self.assertEqual(describe(self.history),self.history_before)
    def test_success_fixed_payload_permissions_and_backup(self):
        result=self.installer().install(self.bundle,self.sha)
        self.assertFalse(result['started']);self.assertEqual(self.commands,[['daemon-reload']])
        backup=Path(result['backup']);record=json.loads((backup/'BACKUP.json').read_text())
        self.assertEqual(record['status'],'installed')
        for name,raw in self.payload.items():
            path=self.target(name)
            self.assertEqual(path.read_bytes(),raw)
            info=path.stat();self.assertEqual(info.st_uid,0);self.assertEqual(stat.S_IMODE(info.st_mode),deploy.FILES[name])
            self.assertEqual(info.st_gid,0 if name==deploy.UNIT else 1000)
        for name,before in self.previous.items():
            self.assertEqual(describe(backup/name),before)
            self.assertEqual(record['files'][name]['sha256'],hashlib.sha256(before[0]).hexdigest())
        self.assertEqual(describe(self.history),self.history_before)
        self.assertFalse((self.install/'.release-installing.json').exists())
    def test_explicit_manifest_hash_and_payload_hash(self):
        with self.assertRaises(deploy.InstallError):self.installer().install(self.bundle,'0'*64)
        (self.bundle/'ipc_link.py').write_bytes(b'changed')
        with self.assertRaises(deploy.InstallError):self.installer().install(self.bundle,self.sha)
        self.unchanged();self.assertEqual(self.commands,[])
    def test_fixed_paths_reject_traversal_and_symlinks(self):
        self.manifest['files']['../outside']=self.manifest['files'].pop('ipc_link.py')
        with self.assertRaises(deploy.InstallError):self.installer().install(self.bundle,self.write_manifest())
        self.unchanged()
        self.manifest['files']['ipc_link.py']=self.manifest['files'].pop('../outside');self.sha=self.write_manifest()
        (self.bundle/'ipc_link.py').unlink();(self.bundle/'ipc_link.py').symlink_to(self.history)
        with self.assertRaises((OSError,deploy.InstallError)):self.installer().install(self.bundle,self.sha)
        self.unchanged()
    def test_active_controller_refused_without_commands(self):
        with self.assertRaisesRegex(deploy.InstallError,'controller is running'):
            self.installer(processes=lambda:[{'pid':42,'name':'test.out'}]).install(self.bundle,self.sha)
        self.unchanged();self.assertEqual(self.commands,[])
    def test_lifecycle_lock_refused(self):
        import fcntl
        with (self.runtime/'power.lock').open('w') as fd:
            os.chmod(self.runtime/'power.lock',0o600);fcntl.flock(fd,fcntl.LOCK_EX|fcntl.LOCK_NB)
            with self.assertRaisesRegex(deploy.InstallError,'power.lock is held'):
                self.installer().install(self.bundle,self.sha)
        self.unchanged();self.assertEqual(self.commands,[])
    def test_mid_install_failure_rolls_back_exact_owner_and_mode(self):
        installer=self.installer();original=installer.atomic
        def fail(source,target,item,mode,uid,gid,commit_name=None):
            if commit_name==deploy.ARCHIVE:raise OSError('injected copy failure')
            return original(source,target,item,mode,uid,gid,commit_name)
        installer.atomic=fail
        with self.assertRaisesRegex(deploy.InstallError,'rolled_back'):
            installer.install(self.bundle,self.sha)
        self.unchanged()
        self.assertEqual(self.install.stat().st_uid,1000);self.assertEqual(stat.S_IMODE(self.install.stat().st_mode),0o750)
        self.assertFalse((self.install/'.release-installing.json').exists())
    def test_post_replace_fsync_failure_is_registered_for_rollback(self):
        installer=self.installer();original=deploy.fsync_dir;fired=False
        def fsync(path):
            nonlocal fired
            if path==self.install and not fired and self.target('axis_speed_jog').read_bytes()==self.payload['axis_speed_jog']:
                fired=True;raise OSError('injected fsync after replace')
            return original(path)
        with patch.object(deploy,'fsync_dir',fsync):
            with self.assertRaisesRegex(deploy.InstallError,'rolled_back'):
                installer.install(self.bundle,self.sha)
        self.assertTrue(fired);self.unchanged()
    def test_reload_failure_rolls_back_unit_and_payload(self):
        calls=0
        def reload():
            nonlocal calls
            calls+=1
            if calls==1:raise OSError('injected daemon reload failure')
        with self.assertRaisesRegex(deploy.InstallError,'rolled_back'):
            self.installer(reload=reload).install(self.bundle,self.sha)
        self.assertEqual(calls,2);self.unchanged()
    def test_unit_cannot_change_to_process_group_kill(self):
        raw=self.payload[deploy.UNIT].replace(b'KillMode=process',b'KillMode=control-group')
        (self.bundle/deploy.UNIT).write_bytes(raw)
        self.manifest['files'][deploy.UNIT]={'size':len(raw),'sha256':hashlib.sha256(raw).hexdigest()}
        with self.assertRaisesRegex(deploy.InstallError,'service unit'):
            self.installer().install(self.bundle,self.write_manifest())
        self.unchanged()


if __name__=='__main__':unittest.main()
