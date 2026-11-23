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
    if state < 0:
        return False, None
    synchronized = state != 5 and not values.status & 0x0040
    return synchronized, max(0, values.maxerror) * 1000


RECORDER_RECEIPT = ".recorder-result.json"
RECORDER_WRITER_LOCK = ".recorder-writer.lock"


class RecorderRejected(Refused):
    """The recorder delivered an explicit error reply."""


class RecorderUnavailable(RecorderRejected):
    """The request could not have reached a listener."""


class RecorderClient:
    def __init__(self, root, socket_path):
        self.root = Path(root)
        self.socket_path = str(socket_path)

    def status(self, camera):
        return self.command("status", camera)

    def closed_bag(self, camera, bag):
        """Resolve a confirmed bag while the control socket is down."""
        lock = bag / RECORDER_WRITER_LOCK
        try:
            if lock.resolve() != lock:
                return None
            with lock.open("rb") as stream:
                # The writer has already acquired this lock before acknowledging start.
                fcntl.flock(stream.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
                name = str(bag.relative_to(self.root))
                receipt = bag / RECORDER_RECEIPT
                if receipt.resolve() == receipt and receipt.is_file():
                    result = json.loads(receipt.read_text())
                    if isinstance(result, dict) and self.valid_result(
                            "stop", {"camera": camera, "bag": name}, result):
                        return result
                return {"state": "inactive", "bag": name, "file": None,
                        "error": "MCAP recorder exited before recording was finalized"}
        except (OSError, ValueError):
            return None

    def command(self, operation, camera, bag=None):
        request = {"operation": operation, "camera": camera}
        if bag is not None:
            request["bag"] = str(Path(bag).relative_to(self.root))
        try:
            with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as client:
                client.settimeout(3)
                try:
                    client.connect(self.socket_path)
                except OSError as exc:
                    raise RecorderUnavailable(f"MCAP recorder unavailable: {exc}") from exc
                client.sendall(json.dumps(request).encode() + b"\n")
                with client.makefile("rb") as stream:
                    reply = json.loads(stream.readline(8192))
        except RecorderUnavailable:
            raise
        except (OSError, ValueError) as exc:
            raise Refused(f"MCAP recorder reply unconfirmed: {exc}") from exc
        if isinstance(reply, dict):
            result = reply.get("result")
            if (reply.get("success") is True and isinstance(result, dict)
                    and self.valid_result(operation, request, result)):
                return result
            if reply.get("success") is False and isinstance(reply.get("reason"), str):
                raise RecorderRejected(reply["reason"])
        raise Refused("MCAP recorder returned an invalid reply")

    @staticmethod
    def valid_result(operation, request, result):
        def valid_bag(state):
            if not isinstance(state, dict):
                return False
            name = state.get("bag")
            if not isinstance(name, str):
                return False
            path = Path(name)
            return (not path.is_absolute() and ".." not in path.parts
                    and path.name.startswith(request["camera"] + "_")
                    and state.get("file") == str(path / f"{path.name}_0.mcap")
                    and type(state.get("start_stamp_ns")) is int
                    and type(state.get("start_monotonic")) in {int, float}
                    and "error" in state
                    and (state["error"] is None or isinstance(state["error"], str)))

        if operation == "status":
            return (isinstance(result.get("recorder_id"), str) and "active" in result
                    and (result["active"] is None or valid_bag(result["active"])))
        if result.get("bag") != request.get("bag"):
            return False
        if operation == "start":
            return valid_bag(result)
        if result.get("state") == "inactive":
            return result.get("file") is None and isinstance(result.get("error"), str)
        return result.get("state") == "finished" and valid_bag(result)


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
