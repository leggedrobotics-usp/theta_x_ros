"""Linux device ownership, kernel time status and local recorder transport."""

import ctypes
import fcntl
import json
import os
from pathlib import Path
import socket

from .policy import Refused


class FileLock:
    """An advisory lock shared by the managed processes using the same mount."""

    def __init__(self, path, label="", shared=False):
        path = Path(path)
        path.parent.mkdir(parents=True, exist_ok=True)
        self.stream = path.open("a+")
        try:
            fcntl.flock(self.stream.fileno(), fcntl.LOCK_NB | (
                fcntl.LOCK_SH if shared else fcntl.LOCK_EX))
        except BlockingIOError as exc:
            self.stream.seek(0)
            holder = self.stream.read().strip() or "another managed operation"
            self.close()
            raise Refused(f"{path.name} held by {holder}") from exc
        if label and not shared:
            self.stream.seek(0)
            self.stream.truncate()
            self.stream.write(label)
            self.stream.flush()

    def close(self):
        self.stream.close()

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()


def device_lock(camera):
    root = Path(os.environ.get("CAMERA_LOCK_DIR", "/run/cameras"))
    return FileLock(root / f"{camera}.owner", f"{camera} camera service (pid {os.getpid()})")


class _Timex(ctypes.Structure):
    # Linux 64-bit timex ABI (modes=0 requests a read).
    _fields_ = [
        ("modes", ctypes.c_uint),
        ("offset", ctypes.c_long), ("freq", ctypes.c_long),
        ("maxerror", ctypes.c_long), ("esterror", ctypes.c_long),
        ("status", ctypes.c_int), ("rest", ctypes.c_long * 21),
    ]


_adjtimex = ctypes.CDLL(None).adjtimex
_adjtimex.argtypes = [ctypes.POINTER(_Timex)]
_adjtimex.restype = ctypes.c_int


def kernel_clock():
    values = _Timex()
    state = _adjtimex(ctypes.byref(values))
    if state < 0 or state == 5 or values.status & 0x0040:
        return False, None
    return True, max(0, values.maxerror) * 1000


class RecorderClient:
    def __init__(self, root, socket_path):
        self.root = Path(root)
        self.socket_path = str(socket_path)

    def command(self, operation, camera, bag):
        request = {"operation": operation, "camera": camera,
                   "bag": str(Path(bag).relative_to(self.root))}
        try:
            with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as client:
                client.settimeout(3)
                client.connect(self.socket_path)
                client.sendall(json.dumps(request).encode() + b"\n")
                with client.makefile("rb") as stream:
                    reply = json.loads(stream.readline(8192))
        except (OSError, ValueError) as exc:
            raise Refused(f"MCAP recorder unavailable: {exc}") from exc
        if not reply["success"]:
            raise Refused(reply["reason"])
        return reply["result"]


def owner_main():
    import sys

    camera, *command = sys.argv[1:]
    if camera != "insta360" or not command:
        raise SystemExit("usage: insta360_owner insta360 COMMAND ...")
    try:
        lock = device_lock(camera)
    except Refused as exc:
        raise SystemExit(str(exc)) from exc
    # Hold ownership across exec. Popen children use close_fds by default.
    os.set_inheritable(lock.stream.fileno(), True)
    os.execvp(command[0], command)
