"""Render the frozen model for this WSL home without recomputing geometry."""
from pathlib import Path
from xml.sax.saxutils import escape
import hashlib, json, yaml

base = Path(__file__).resolve().parent
dst = base / 'config'
src = base / 'templates'
ws = Path.home() / 'ESTUN_ros_ws'
hashes = json.loads((src / 'sources.json').read_text())
files = {str(ws / k.removeprefix('@WORKSPACE@/')): h for k,h in hashes.items()}
for path,h in files.items():
    if hashlib.sha256(Path(path).read_bytes()).hexdigest() != h:
        raise SystemExit('Model file mismatch: ' + path)
cfg = yaml.safe_load((src / 's360eco.yml').read_text())
kin = cfg['robot_cfg']['kinematics']
kin['urdf_path'] = str(dst / 's360eco.urdf')
kin['asset_root_path'] = kin['asset_root_path'].replace('@WORKSPACE@', str(ws))
urdf = (src/'s360eco.urdf').read_text().replace('@WORKSPACE@',escape(str(ws)))
dst.mkdir(exist_ok=True)
(dst/'s360eco.urdf').write_text(urdf)
(dst/'s360eco.yml').write_text(yaml.safe_dump(cfg, sort_keys=False,allow_unicode=True))
(dst/'sources.json').write_text(json.dumps(files,indent=2))
print('Verified',len(files),'model inputs. Planner configuration ready.')
