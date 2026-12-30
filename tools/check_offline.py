"""Hardware-free regression checks run from the repository root."""
from pathlib import Path
import subprocess, sys

speed = Path(__file__).resolve().parents[1] / "SpeedJog"
python = [sys.executable, "-B", "-X", "utf8"]
subprocess.run(python + ["-m","unittest","test_camera_sam_worker","test_grasp_depth",
    "test_hggd_plan_worker","test_hggd_worker","test_graspnet_bridge","test_vendor_collision_model",
    "test_multiview","test_view_registration","test_sparse_grasp"],
    cwd=speed/"vision", check=True)
subprocess.run(python + ["-m","unittest","check_camera_calibration","check_vision_service","check_hggd_trajectory","check_active_tool"],
    cwd=speed/"web",check=True)
subprocess.run(python + ["-c", """
import sys
sys.argv.append('--no-observe')
import relay
assert all(relay.page(x) for x in ('program','points','jog','vision','calibration','camera'))
assert all(p.is_file() for p, _ in relay.ASSETS.values())
"""],cwd=speed/"web",check=True)
subprocess.run(["node","check_vision_ui.js"],cwd=speed/"web",check=True)
subprocess.run(["node","check_tcp_calibration_ui.js"],cwd=speed/"web",check=True)
