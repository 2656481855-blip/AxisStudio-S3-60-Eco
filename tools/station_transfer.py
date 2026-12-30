"""Private same-robot workstation transfer. No browser, network or hardware access."""
import argparse
import hashlib
import json
from pathlib import Path
import re
import tempfile
import zipfile

ROOT = Path(__file__).resolve().parents[1] / "SpeedJog"
PROGRAMS = ("check_program_upload", "check_segment", "program_planner")
CAMERA = "run/camera_calibration/"
FRAME = "bin/robot_frame.json"
FILES = ("run/active_tcp.json", CAMERA+"library.json", FRAME, *("bin/"+p for p in PROGRAMS))


def digest(data):
    return hashlib.sha256(data).hexdigest()


def verify(z):
    names = z.namelist()
    if len(names) != len(set(names)) or not set(FILES).issubset(names):
        raise ValueError("Missing required file or duplicate path")
    hashes = json.loads(z.read("sha256.json"))
    if set(hashes) != set(names)-{"sha256.json"}:
        raise ValueError("File list mismatch")
    frame = json.loads(z.read(FRAME))
    if frame["schema"] != 1 or len(frame["offsets_deg"]) != 6:
        raise ValueError("Unexpected robot frame")
    for name, expected in hashes.items():
        if name not in FILES and not re.fullmatch(CAMERA+r"samples/[A-Za-z0-9_-]+\.(json|png)", name):
            raise ValueError("Unexpected file: "+name)
        if digest(z.read(name)) != expected:
            raise ValueError("Bad digest for "+name)
    for program in PROGRAMS:
        if frame["sha256"][program] != hashes["bin/"+program]:
            raise ValueError("Planner/frame mismatch: "+program)
    library = json.loads(z.read(CAMERA+"library.json"))
    for sample in library["samples"]:
        if CAMERA+"samples/"+sample["id"]+".png" not in hashes:
            raise ValueError("Missing sample image")
    profile = next((p for p in library["profiles"] if p["id"] == library["active"]), None)
    if not profile or profile.get("vision_offsets_deg") != frame["offsets_deg"]:
        raise ValueError("Camera profile and installed joint offsets differ. Review before transfer.")
    tool = json.loads(z.read("run/active_tcp.json")) or {}
    print("Camera:", profile["name"], "Tool:", tool.get("name","built-in"),
          "Gap (mm):", tool.get("max_opening_mm","46 (legacy default)"))
    print("Verified", len(hashes), "files. Controller on IPC was not checked.")
    return hashes


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("action", choices=["export", "check", "restore"])
    ap.add_argument("file", type=Path)
    ap.add_argument("--speed", type=Path, default=ROOT, help="SpeedJog directory")
    args = ap.parse_args()
    root = args.speed.resolve()
    if args.action == "export":
        samples = sorted(p.relative_to(root).as_posix() for p in (root/CAMERA/"samples").iterdir()
                         if p.suffix in (".json", ".png") and p.is_file() and not p.is_symlink())
        with zipfile.ZipFile(args.file, "x", zipfile.ZIP_DEFLATED) as z:
            hashes = {}
            for name in (*FILES, *samples):
                data = (root/name).read_bytes()
                z.writestr(name, data)
                hashes[name] = digest(data)
            z.writestr("sha256.json", json.dumps(hashes, indent=2))
    with zipfile.ZipFile(args.file) as z:
        names = verify(z)
        if args.action != "restore":
            return
        # Only a clean checkout. Do not replace even a single local executable.
        for folder in ("bin", "run"):
            if (root/folder).exists() or (root/folder).is_symlink():
                raise FileExistsError("Use a new checkout without SpeedJog/bin or run")
        with tempfile.TemporaryDirectory(dir=root) as tmp:
            staging = Path(tmp)
            for name in names:
                dest = staging/name
                dest.parent.mkdir(parents=True, exist_ok=True)
                dest.write_bytes(z.read(name))
                if name.startswith("bin/") and name != FRAME:
                    dest.chmod(0o755)
            for folder in ("bin", "run"):
                (staging/folder).rename(root/folder)
        print("Restored into", root, "No services started.")


if __name__ == "__main__":
    main()
