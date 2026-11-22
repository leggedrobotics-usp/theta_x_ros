"""Session files, durable capture metadata and clock-aware pose snapshots."""

from dataclasses import asdict, dataclass
from datetime import datetime, timezone
import json
import math
import os
from pathlib import Path
import re
import tempfile
from threading import RLock
import time
from uuid import uuid4


def write_json(path, data):
    """Replace a complete JSON document and persist the directory entry."""
    with tempfile.NamedTemporaryFile("w", dir=path.parent, delete=False) as stream:
        temp = Path(stream.name)
        try:
            os.fchmod(stream.fileno(), 0o640)
            json.dump(data, stream, allow_nan=False, sort_keys=True)
            stream.write("\n")
            stream.flush()
            os.fsync(stream.fileno())
        except BaseException:
            temp.unlink()
            raise
    try:
        temp.replace(path)
        fd = os.open(path.parent, os.O_RDONLY | os.O_DIRECTORY)
        try:
            os.fsync(fd)
        finally:
            os.close(fd)
    finally:
        temp.unlink(missing_ok=True)


def append_json(path, data):
    # One O_APPEND write, so independent camera processes can share a log.
    line = (json.dumps(data, allow_nan=False, separators=(",", ":")) + "\n").encode()
    fd = os.open(path, os.O_APPEND | os.O_CREAT | os.O_WRONLY, 0o644)
    try:
        if os.write(fd, line) != len(line):
            raise OSError("incomplete JSON log write")
    finally:
        os.close(fd)


class Sessions:
    def __init__(self, root, camera, wall_ns=time.time_ns):
        self.root = Path(root)
        self.camera = camera
        self.wall_ns = wall_ns

    def directory(self, session):
        if session:
            if not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9_.-]{0,127}", session):
                raise ValueError("invalid session ID")
            directory = self.root / session
        else:
            date = datetime.fromtimestamp(self.wall_ns() / 1e9, timezone.utc).date()
            directory = self.root / "unassigned" / date.isoformat()
        directory.mkdir(parents=True, exist_ok=True)
        if directory.resolve() != directory.absolute():
            raise ValueError("session directory must not traverse symlinks")
        return directory

    def log(self, request, outcome, reason=""):
        try:
            directory = self.directory(request.session)
        except ValueError:
            directory = self.directory("")
            if outcome == "request":
                row = self._entry(request, "refusal", "invalid session ID")
                append_json(directory / "requests.jsonl", row)
                raise
        append_json(directory / "requests.jsonl", self._entry(request, outcome, reason))

    def _entry(self, request, outcome, reason):
        return {
            "time_ns": self.wall_ns(), "camera": self.camera,
            "request": request.action, "origin": request.origin or None,
            "session_id": request.session or None, "adapter": request.adapter or None,
            "holder": request.holder or None, "outcome": outcome, "reason": reason,
        }

    def file(self, session, extension):
        name = f"{self.camera}_{self.wall_ns()}_{uuid4().hex}.{extension}"
        return self.directory(session) / name


@dataclass(frozen=True)
class ClockSample:
    wall_ns: int
    steady_ns: int
    synchronized: bool
    uncertainty_ns: int | None
    generation: int


class CaptureClock:
    """Track synchronization transitions and steps between wall and steady time."""

    def __init__(self, synchronized, wall_ns=time.time_ns, steady_ns=time.monotonic_ns,
                 step_threshold_ns=50_000_000):
        self.synchronized = synchronized
        self.wall_ns = wall_ns
        self.steady_ns = steady_ns
        self.step_threshold_ns = step_threshold_ns
        self.lock = RLock()
        self.previous = None
        self.events = []

    def sample(self):
        with self.lock:
            sync, uncertainty_ns = self.synchronized()
            wall, steady = self.wall_ns(), self.steady_ns()
            previous = self.previous
            if previous:
                step = (wall - previous.wall_ns) - (steady - previous.steady_ns)
                changed = sync != previous.synchronized
                if changed or abs(step) >= self.step_threshold_ns:
                    self.events.append({
                        "wall_ns": wall, "steady_ns": steady, "synchronized": sync,
                        "sync_changed": changed,
                        "step_ns": step if abs(step) >= self.step_threshold_ns else None,
                    })
            self.previous = ClockSample(wall, steady, sync, uncertainty_ns, len(self.events))
            return self.previous


class PoseBuffer:
    def __init__(self):
        self.latest = None

    def received(self, pose, frame_id, stamp_ns, arrival):
        self.latest = (pose, frame_id, stamp_ns, arrival)

    def at(self, sample):
        record = self.latest
        if record is None:
            return None, "no pose received"
        pose, frame_id, stamp_ns, arrival = record
        if arrival.generation != sample.generation:
            return None, "clock discontinuity since pose arrival"
        if not arrival.synchronized or not sample.synchronized:
            return None, "clock unsynchronized"
        if not 0 <= sample.steady_ns - arrival.steady_ns <= 2_000_000_000:
            return None, "stale pose arrival"
        age = sample.wall_ns - stamp_ns
        uncertainty = sample.uncertainty_ns or 0
        if stamp_ns <= 0 or age > 2_000_000_000 + uncertainty:
            return None, "stale or missing pose source stamp"
        if age < -uncertainty:
            return None, "future pose source stamp"
        return {"pose": pose, "frame_id": frame_id, "stamp_ns": stamp_ns,
                "arrival_steady_ns": arrival.steady_ns}, None


class CaptureMetadata:
    def __init__(self, path, request, camera, profile, mount, clock, poses, transfer=None):
        self.path = path
        self.clock = clock
        self.poses = poses
        start = clock.sample()
        pose, reason = poses.at(start)
        self.data = {
            "session_id": request.session or None, "origin": request.origin,
            "camera": camera, "profile": profile, "mounting_transform": mount,
            "start_stamp_ns": start.wall_ns, "end_stamp_ns": None,
            "pose": pose, "pose_reason": reason, "pose_log": None,
            "clock": asdict(start), "end_clock": None, "clock_discontinuities": [],
            "pose_links_across_discontinuities_valid": None,
            "transfer": transfer, "camera_file": None, "file": None,
            "complete": False, "error": None,
        }
        self.write()

    def write(self):
        write_json(self.path, self.data)

    def finish(self, error=None, **fields):
        end = self.clock.sample()
        self.checkpoint(end, end_stamp_ns=end.wall_ns, end_clock=asdict(end),
                        complete=error is None, error=error, **fields)

    def checkpoint(self, sample, **fields):
        generation = self.data["clock"]["generation"]
        discontinuities = self.clock.events[generation:sample.generation]
        self.data.update(clock_discontinuities=discontinuities, **fields)
        if discontinuities:
            self.data["pose_links_across_discontinuities_valid"] = False
        self.write()


def mounting_transform(parent, child, xyz, xyzw):
    if (len(xyz) != 3 or len(xyzw) != 4 or not all(map(math.isfinite, (*xyz, *xyzw)))
            or not math.isclose(sum(value * value for value in xyzw), 1, abs_tol=1e-6)):
        raise ValueError("mount requires finite XYZ and a unit XYZW quaternion")
    return {"parent": parent, "child": child,
            "translation": [float(value) for value in xyz],
            "rotation": [float(value) for value in xyzw]}
