"""WSL-only restart checks: static binary, empty chroot, private network namespace.

Run from SpeedJog with WSL root Python. No real /proc or /dev is mounted into
the child. UNIX socket fixtures are closed before invocation; the fake
/proc/net/unix table models active endpoint ownership without contacting it.
"""
import ctypes
import hashlib
import json
import os
from pathlib import Path
import shutil
import socket
import stat
import struct
import subprocess
import tempfile


ROOT = Path(__file__).resolve().parents[1]
BINARY = ROOT / "bin/axis_speed_jog"
START = "--operator-enable-servo"
SOCKETS = ("owner.sock", "reset.sock", "gripper.sock", "servo-power.sock")
HEADER = "Num       RefCount Protocol Flags    Type St Inode Path\n"
CLONE_NEWNET = 0x40000000


def static_elf(path):
    data = path.read_bytes()
    assert data[:6] == b"\x7fELF\x02\x01", "expected Linux ELF64 little-endian"
    h = struct.unpack_from("<16sHHIQQQIHHHHHH", data)
    assert h[1] == 2 and h[2] == 62, "expected x86-64 static executable"
    phoff, phsize, phnum = h[5], h[9], h[10]
    assert phsize == 56 and phnum > 0 and phoff + phsize * phnum <= len(data)
    types = [struct.unpack_from("<I", data, phoff + n * phsize)[0] for n in range(phnum)]
    assert 2 not in types and 3 not in types, "dynamic segment/interpreter prohibited"
    return hashlib.sha256(data).hexdigest()


def description(path):
    info = path.lstat()
    kind = stat.S_IFMT(info.st_mode)
    payload = path.read_bytes() if stat.S_ISREG(info.st_mode) else None
    if stat.S_ISLNK(info.st_mode):
        payload = os.readlink(path)
    return info.st_dev, info.st_ino, kind, info.st_uid, stat.S_IMODE(info.st_mode), payload


class Fixture:
    def __enter__(self):
        self.temp = tempfile.TemporaryDirectory(prefix="jog-restart-isolated-")
        self.root = Path(self.temp.name)
        for name in ("run", "proc", "etc", "dev", "proc/net"):
            (self.root / name).mkdir(mode=0o755)
        (self.root / "etc/passwd").write_text(
            "operator:x:1000:1000::/home/operator:/bin/sh\n", encoding="ascii")
        (self.root / "proc/net/unix").write_text(HEADER, encoding="ascii")
        shutil.copyfile(BINARY, self.root / "entry")
        (self.root / "entry").chmod(0o500)
        assert static_elf(self.root / "entry") == EXPECTED_HASH
        self.run = self.root / "run/axis-jog"
        return self

    def __exit__(self, *exc):
        self.temp.cleanup()

    def runtime(self):
        if not self.run.exists():
            self.run.mkdir(mode=0o750)
            os.chown(self.run, 0, 1000)
        assert self.run.stat().st_uid == 0
        return self.run

    def state(self, *, locked=False, session=False, reason=0):
        self.runtime()
        record = {"locked": locked, "session": session, "state": 5 if locked else 1}
        if reason is not None:
            record["reason"] = reason
        path = self.run / "state.json"
        path.write_text(json.dumps(record, separators=(",", ":")) + "\n", encoding="ascii")
        path.chmod(0o644)
        return description(path)

    def dead_socket(self, name):
        path = self.runtime() / name
        with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as endpoint:
            endpoint.bind(str(path))
        assert stat.S_ISSOCK(path.lstat().st_mode) and path.lstat().st_uid == 0
        return description(path)

    def table(self, text):
        (self.root / "proc/net/unix").write_text(text, encoding="ascii")

    def invoke(self, *args, rc=2, uid="1000"):
        assert not list((self.root / "dev").iterdir()), "test /dev must be empty"
        assert static_elf(self.root / "entry") == EXPECTED_HASH
        host_net = os.readlink("/proc/self/ns/net")

        def isolate():
            libc = ctypes.CDLL(None, use_errno=True)
            if libc.unshare(CLONE_NEWNET) != 0:
                error = ctypes.get_errno()
                raise OSError(error, os.strerror(error))
            assert os.readlink("/proc/self/ns/net") != host_net
            os.chroot(self.root)
            os.chdir("/")
            assert not list(Path("/dev").iterdir())
            assert Path("/entry").is_file()

        process = subprocess.run(
            ["/entry", *args], env={"SUDO_UID": uid}, timeout=5,
            stdin=subprocess.DEVNULL, capture_output=True, text=True,
            preexec_fn=isolate, close_fds=True)
        assert process.returncode == rc, (process.returncode, process.stdout, process.stderr)
        assert not list((self.root / "dev").iterdir())
        return process.stdout + process.stderr

    def no_device(self):
        output = self.invoke(START)
        assert "Supervised start requested" in output, output
        assert "Failed to open /dev/EtherCAT0" in output or "mlockall failed" in output, output
        assert not list(self.run.glob("*.sock")), "failed setup must remove only its fresh endpoints"
        return output

    def reject(self, saved):
        output = self.invoke(START)
        assert "Existing controller" in output and "No hardware opened" in output, output
        assert "Supervised start requested" not in output, output
        assert not list(self.run.glob("recovered-*")), "refusal must preserve original evidence"
        for name, before in saved.items():
            assert description(self.run / name) == before, name

    def recovered(self, saved):
        folders = list(self.run.glob("recovered-*"))
        assert len(folders) == 1, folders
        folder = folders[0]
        assert folder.is_dir() and folder.stat().st_uid == 0
        assert stat.S_IMODE(folder.stat().st_mode) == 0o700
        assert {p.name for p in folder.iterdir()} == set(saved)
        for name, before in saved.items():
            assert description(folder / name) == before, name
            assert not (self.run / name).exists()


def main():
    with Fixture() as f:
        status = json.loads(f.invoke("--status", rc=0))
        assert status["device_open"] is False and status["standalone_start"] is True
        assert "No hardware opened" in f.invoke()
        assert "No hardware opened" in f.invoke(START, uid="bad")
        assert not f.run.exists(), "offline CLI must not create runtime"
        f.no_device()
        assert f.run.stat().st_gid == 1000 and stat.S_IMODE(f.run.stat().st_mode) == 0o750
    print("PASS isolated cold startup / offline CLI")

    with Fixture() as f:
        original = f.state(locked=True, reason=13)
        saved = {name: f.dead_socket(name) for name in SOCKETS}
        f.table(HEADER + "0000000000000000: 00000003 00000000 00000000 0001 03 31415\n")
        note = f.run / "untouched.txt"
        note.write_text("other application evidence", encoding="ascii")
        other = description(note)
        output = f.no_device()
        assert "Restored software motion lock (reason 13)." in output, output
        f.recovered(saved)
        assert description(f.run / "state.json") == original
        assert json.loads((f.run / "state.json").read_text())["locked"] is True
        assert description(note) == other
    print("PASS dead sockets archived, reason 13 and unrelated files preserved")

    with Fixture() as f:
        original = f.state(locked=True, reason=None)
        output = f.no_device()
        assert "Restored software motion lock (reason 7)." in output, output
        assert description(f.run / "state.json") == original
    print("PASS legacy lock record remains locked")

    for name in SOCKETS:
        with Fixture() as f:
            f.state()
            saved = {name: f.dead_socket(name)}
            inode = (f.run / name).stat().st_ino
            f.table(HEADER + f"0000000000000000: 00000002 00000000 00010000 0001 01 {inode} /run/axis-jog/{name}\n")
            f.reject(saved)
    print("PASS every active endpoint in kernel table blocks recovery")

    with Fixture() as f:
        saved = {"owner.sock": f.dead_socket("owner.sock")}
        f.reject(saved)
    with Fixture() as f:
        saved = {"state.json": f.state(locked=True, session=True, reason=13),
                 "owner.sock": f.dead_socket("owner.sock")}
        f.reject(saved)
    print("PASS missing state and unfinished session preserve endpoints")

    for name in (*SOCKETS, "state.new", "fault.new"):
        with Fixture() as f:
            f.state(locked=True, reason=13)
            if name == "power.sock":
                special = f.dead_socket(name)
            else:
                path = f.runtime() / name
                path.write_text('{"session":true,"preserve":true}\n', encoding="ascii")
                special = description(path)
            saved = {name: special}
            if name != "owner.sock":
                saved["owner.sock"] = f.dead_socket("owner.sock")
            f.reject(saved)
    print("PASS non-sockets, power owner and pending .new files block recovery")

    with Fixture() as f:
        f.state()
        before=f.dead_socket('power.sock')
        output=f.invoke(START)
        assert 'Supervised start requested' in output,output
        assert description(f.run/'power.sock')==before
    print('PASS independent lifecycle endpoint coexists and is preserved')

    for had_fault in (False,True):
        with Fixture() as f:
            f.state(locked=True,reason=13)
            record=dict(locked=True,session=False,state=5,reason=7,drive_states=[0x250]*6,
                power_phase=5,power_issue=0,power_clean=True,preexisting_lock=had_fault,preexisting_reason=13 if had_fault else 0)
            (f.run/'state.json').write_text(json.dumps(record,separators=(',',':'))+'\n')
            output=f.no_device()
            if had_fault:assert 'Restored software motion lock (reason 13).' in output,output
            else:assert 'Restored software motion lock' not in output,output
    print('PASS confirmed clean shutdown restores only the preexisting fault')

    malformed = (
        "", "not a UNIX socket table\n", HEADER + "truncated row\n",
        HEADER + "0000000000000000: 00000002 00000000 00010000 0001 01 bad-inode /run/axis-jog/owner.sock\n",
    )
    for data in malformed:
        with Fixture() as f:
            f.state()
            saved = {"owner.sock": f.dead_socket("owner.sock")}
            f.table(data)
            f.reject(saved)
    with Fixture() as f:
        f.state()
        saved = {"owner.sock": f.dead_socket("owner.sock")}
        (f.root / "proc/net/unix").unlink()
        f.reject(saved)
    print("PASS absent / malformed socket tables fail closed")
    print("PASS restart runtime: static ELF, private network namespace, empty chroot /dev; no hardware")


if __name__ == "__main__":
    assert os.geteuid() == 0 and "microsoft" in os.uname().release.lower(), "WSL root only"
    assert not list(Path("/dev").glob("EtherCAT*")), "host hardware devices prohibited"
    EXPECTED_HASH = static_elf(BINARY)
    main()
