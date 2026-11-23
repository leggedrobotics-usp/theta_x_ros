"""Session files, durable capture metadata and clock-aware pose snapshots."""

from collections import deque
from dataclasses import asdict, dataclass
from datetime import datetime, timezone
import json
import math
import os
from pathlib import Path
import re
from stat import S_IMODE
import tempfile
from threading import RLock
import time
from uuid import uuid4


SESSION_FILE_MODE = 0o640
MAX_CLOCK_EVENTS = 256


def write_json(path, data):
    """Replace a complete JSON document and persist the directory entry."""
    with tempfile.NamedTemporaryFile("w", dir=path.parent, delete=False) as stream:
        temp = Path(stream.name)
        try:
            os.fchmod(stream.fileno(), SESSION_FILE_MODE)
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
    fd = os.open(path, os.O_APPEND | os.O_CREAT | os.O_WRONLY, SESSION_FILE_MODE)
    try:
        if S_IMODE(os.fstat(fd).st_mode) != SESSION_FILE_MODE:
            os.fchmod(fd, SESSION_FILE_MODE)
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
            if (session == "unassigned"
                    or not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9_.-]{0,127}", session)):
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
        self.events = deque(maxlen=MAX_CLOCK_EVENTS)
        self.generation = 0

    def sample(self):
        with self.lock:
            sync, uncertainty_ns = self.synchronized()
            wall, steady = self.wall_ns(), self.steady_ns()
            previous = self.previous
            if previous:
                step = (wall - previous.wall_ns) - (steady - previous.steady_ns)
                changed = sync != previous.synchronized
                if changed or abs(step) >= self.step_threshold_ns:
                    self.generation += 1
                    self.events.append({
                        "wall_ns": wall, "steady_ns": steady, "synchronized": sync,
                        "sync_changed": changed,
                        "step_ns": step if abs(step) >= self.step_threshold_ns else None,
                    })
            self.previous = ClockSample(wall, steady, sync, uncertainty_ns, self.generation)
            return self.previous

    def events_between(self, start, end):
        with self.lock:
            first = self.generation - len(self.events)
            events = list(self.events)[max(0, start - first):max(0, end - first)]
            return events, max(0, min(first, end) - start)


class PoseBuffer:
    def __init__(self, offset_uncertainty_ns=0):
        if type(offset_uncertainty_ns) is not int or offset_uncertainty_ns < 0:
            raise ValueError("pose clock offset uncertainty must be a nonnegative integer")
        self.offset_uncertainty_ns = offset_uncertainty_ns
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
        uncertainty = self.offset_uncertainty_ns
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
        self.clock_start_generation = self.clock_generation = start.generation
        self.earlier_discontinuities = []
        self.earlier_events_omitted = 0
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

    @classmethod
    def resume(cls, path, data, clock, poses):
        metadata = cls.__new__(cls)
        metadata.path, metadata.clock, metadata.poses = path, clock, poses
        metadata.data = data
        sample = clock.sample()
        metadata.clock_start_generation = metadata.clock_generation = sample.generation
        metadata.earlier_discontinuities = [*data["clock_discontinuities"], {
            "wall_ns": sample.wall_ns, "steady_ns": sample.steady_ns,
            "synchronized": sample.synchronized, "sync_changed": None,
            "step_ns": None, "reason": "camera service restarted",
        }]
        metadata.earlier_events_omitted = (
            data.get("clock_discontinuities_omitted", 0)
            + max(0, len(metadata.earlier_discontinuities) - MAX_CLOCK_EVENTS)
        )
        metadata.earlier_discontinuities = metadata.earlier_discontinuities[-MAX_CLOCK_EVENTS:]
        metadata.checkpoint(sample)
        return metadata

    def write(self):
        write_json(self.path, self.data)

    def finish(self, error=None, *, end_sample=None, **fields):
        end = end_sample if end_sample is not None else self.clock.sample()
        self.checkpoint(end, end_stamp_ns=end.wall_ns, end_clock=asdict(end),
                        complete=error is None, error=error, **fields)

    def checkpoint(self, sample, **fields):
        events, omitted = self.clock.events_between(self.clock_start_generation, sample.generation)
        discontinuities = [*self.earlier_discontinuities, *events]
        overflow = max(0, len(discontinuities) - MAX_CLOCK_EVENTS)
        dropped = self.earlier_events_omitted + omitted + overflow
        self.data.update(clock_discontinuities=discontinuities[-MAX_CLOCK_EVENTS:],
                         clock_discontinuities_omitted=dropped, **fields)
        if discontinuities or dropped:
            self.data["pose_links_across_discontinuities_valid"] = False
        self.write()
        self.clock_generation = sample.generation


def mounting_transform(parent, child, xyz, xyzw):
    if (len(xyz) != 3 or len(xyzw) != 4 or not all(map(math.isfinite, (*xyz, *xyzw)))
            or not math.isclose(sum(value * value for value in xyzw), 1, abs_tol=1e-6)):
        raise ValueError("mount requires finite XYZ and a unit XYZW quaternion")
    return {"parent": parent, "child": child,
            "translation": [float(value) for value in xyz],
            "rotation": [float(value) for value in xyzw]}
