"""Make an offline AxisRelease/1 bundle from the checked-out Git revision."""
from pathlib import Path
import hashlib, json, shutil, subprocess, tarfile

speed = Path(__file__).resolve().parents[1]
root = speed.parent
def git(*args):
    return subprocess.check_output(['git', *args], cwd=root).decode().strip()
def digest(p):
    with p.open('rb') as f:
        return hashlib.file_digest(f,'sha256').hexdigest()
if git('status','--porcelain','--untracked-files=no'):
    raise SystemExit('Commit changes and rebuild before packaging')
revision = git('rev-parse','HEAD')
release = 'axis-' + revision[:12]
out = speed/'package'/release
out.mkdir(parents=True,exist_ok=False)
archive = out/'SpeedJog_deployed_source.tar.gz'
git('archive','--format=tar.gz','--output='+str(archive),revision)
with tarfile.open(archive) as tf:
    sources = {m.name:hashlib.file_digest(tf.extractfile(m),'sha256').hexdigest()
               for m in tf if m.isfile()}
manifest = out/'BUILD_MANIFEST.json'
manifest.write_text(json.dumps(sources,indent=2)+'\n')
for name in ('axis_speed_jog','read_startup'):
    shutil.copyfile(speed/'bin'/(name+'.vendor'),out/name)
for name in ('ipc_link.py','power_supervisor.py','axis-power@.service'):
    shutil.copyfile(speed/'web'/name,out/name)
items = {p.name:dict(sha256=digest(p),size=p.stat().st_size) for p in out.iterdir()}
shutil.copyfile(speed/'tools/install_release.py',out/'install_release.py')
release_file = out/'RELEASE.json'
release_file.write_text(json.dumps(dict(schema='AxisRelease/1',release_id=release,files=items),indent=2)+'\n')
print(out)
print('RELEASE.json SHA256',digest(release_file))
