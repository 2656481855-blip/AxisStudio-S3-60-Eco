"""Provision local source trees only. Never start hardware, ROS or a web server."""
from pathlib import Path
import hashlib, shutil, subprocess, sys, json

root = Path(__file__).resolve().parents[1]
home = Path.home()
ws = home / 'ESTUN_ros_ws'
reference = root / 'Heatmap-grasp-reference'
vendor = root / 'third_party'
weights = root / '.model-tools/checkpoints'
copies = {
    reference/'src/s360eco_description': ws/'src/s360eco_description',
    reference/'src/s360eco_moveit': ws/'src/s360eco_moveit',
    reference/'grasp_pipeline': ws/'grasp_pipeline',
    reference/'tcp_calibration': ws/'tcp_calibration',
    vendor/'Graspnet': ws/'Graspnet',
    vendor/'HGGD': home/'third_party/HGGD',
}
if sys.platform != "linux":
    raise SystemExit("Use Ubuntu-24.04 in WSL")
for src,dest in copies.items():
    if dest.exists() or dest.is_symlink():
        raise SystemExit("Existing installation, no changes made: " + str(dest))
    if not src.is_dir():
        raise SystemExit("Missing: " + str(src))
for name,digest in json.loads((root/'weights.json').read_text()).items():
    path = weights/name
    with path.open('rb') as stream:
        if hashlib.file_digest(stream,'sha256').hexdigest() != digest:
            raise SystemExit("Wrong checkpoint: " + name)
for src,dest in copies.items():
    shutil.copytree(src,dest,ignore=shutil.ignore_patterns('__pycache__','*.pyc','build'))
(ws/'src/s360eco_description/rviz').mkdir(exist_ok=True)
# Preserve the distinct GPU model input tracked by the original sources.json.
shutil.copyfile(vendor/'ros-overlay/grasp_pipeline/config/grasp_pipeline.yaml',
                ws/'grasp_pipeline/config/grasp_pipeline.yaml')
(ws/'Graspnet/models').mkdir(exist_ok=True)
shutil.copyfile(weights/'checkpoint-rs.tar',ws/'Graspnet/models/checkpoint-rs.tar')
shutil.copyfile(weights/'realsense_checkpoint',home/'third_party/HGGD/realsense_checkpoint')
subprocess.run([sys.executable,str(root/'cuRobo/prepare.py')],check=True)
print("Sources ready. Build the two ROS description packages next.")
