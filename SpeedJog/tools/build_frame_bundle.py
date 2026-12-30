"""Build the installed robot frame in a private tree. No deployment or EtherCAT."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import shutil
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]
PROGRAMS = ('check_program_upload', 'program_planner', 'check_segment', 'axis_speed_jog', 'read_startup')


def snapshot(library):
    profile = next(p for p in library['profiles'] if p['id'] == library['active'])
    angles = profile['vision_offsets_deg']
    if (len(angles) != 6 or any(type(a) not in (int, float) or not math.isfinite(a) for a in angles)
            or angles[0] != 0 or angles[5] != 0):
        raise ValueError('invalid joint fit')
    return dict(schema=1, offsets_deg=angles, source=profile['name'],
                rms_mm=profile.get('rms_mm'), samples=profile.get('count'))


def build(target, frame):
    target = target.resolve()
    if target == (ROOT/'bin').resolve() or target.exists():
        raise ValueError('choose a new staging directory')
    with tempfile.TemporaryDirectory() as tmp:
        base = Path(tmp)
        src = base/'SpeedJog'
        for folder in ('AxisJog','SpeedJog/controller','SpeedJog/tests','SpeedJog/tools'):
            dest = base/folder
            dest.mkdir(parents=True)
            for path in (ROOT.parent/folder).iterdir():
                if path.suffix in ('.h','.hpp','.cpp','.a') or path.name == 'build_vendor_mesh_assets.py':
                    shutil.copy2(path, dest)
        for folder in ('AxisJog/compat','AxisJog/reference','SpeedJog/controller/eigen'):
            shutil.copytree(ROOT.parent/folder,base/folder)
        shutil.copy2(ROOT/'Makefile.vendor',src)
        assets = src/'build/vendor'
        assets.mkdir(parents=True)
        for name in ('vendor_mesh.bin','vendor_mesh_data.hpp'):
            shutil.copyfile(ROOT/'build/vendor'/name, assets/name)
        radians = [math.radians(a) for a in frame['offsets_deg']]
        (assets/'robot_frame.hpp').write_text(
            '#pragma once\nnamespace robot_frame { inline constexpr double rad[6] = {'
            + ','.join(map(repr, radians)) + '}; }\n')
        (src/'bin').mkdir()
        subprocess.run(['make','-j3','-f','Makefile.vendor','CXX=g++ -DAXIS_CALIBRATED_FRAME',
                        *['bin/'+n+'.vendor' for n in PROGRAMS], 'build/vendor/check_program'],
                       cwd=src,check=True)
        output = base/'bin'
        output.mkdir()
        for n in PROGRAMS:
            shutil.copy2(src/'bin'/(n+'.vendor'),output/n)
        probe = subprocess.run([output/'check_program_upload','--probe'],input='0 0 0 0 0 0 0 0 0\n',
                               capture_output=True, text=True,check=True)
        if json.loads(probe.stdout)['offsets_rad'] != radians:
            raise ValueError('wrong frame built')
        frame['sha256'] = {n:hashlib.sha256((output/n).read_bytes()).hexdigest() for n in PROGRAMS}
        (output/'robot_frame.json').write_text(json.dumps(frame,indent=2,ensure_ascii=False)+'\n')
        shutil.copytree(output,target)
        shutil.copy2(assets/'check_program',target.parent/'check_program')


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('target',type=Path)
    parser.add_argument('--library',type=Path,default=ROOT/'run/camera_calibration/library.json')
    args = parser.parse_args()
    build(args.target,snapshot(json.loads(args.library.read_text(encoding='utf-8'))))
