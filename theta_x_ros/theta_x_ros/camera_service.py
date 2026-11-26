"""ROS adapters for the shared camera policy and session lifecycle."""

from array import array
from dataclasses import asdict, dataclass
import json
import math
import os
from pathlib import Path
from threading import Lock, RLock, Thread
import time

from builtin_interfaces.msg import Time
from geometry_msgs.msg import PoseStamped, TransformStamped
from rcl_interfaces.msg import ParameterDescriptor
import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage, Image
from std_msgs.msg import Float64
from tf2_ros import StaticTransformBroadcaster

from .linux_support import (
    FileLock, RecorderClient, RecorderRejected, RecorderUnavailable, kernel_clock,
)
from .policy import Arbitration, PREVIEW_SECONDS, Refused, Request
from .session import (
    SESSION_FILE_MODE, CaptureClock, CaptureMetadata, PoseBuffer, Sessions, append_json,
    mounting_transform, write_json,
)


RECORDER_POLL_SECONDS = 1.0
RECORD_STOP_RETRY_SECONDS = 3.0
STILL_PREVIEW_WIDTH = int(os.environ.get("CAMERA_STILL_PREVIEW_WIDTH", "1920"))
STILL_PREVIEW_QUALITY = 85


def checkpoint_mounts(directory, mounts):
    path = directory / "mounts.json"
    if path.exists() and json.loads(path.read_text()) != mounts:
        raise Refused("mount configuration differs from the start of this session")
    write_json(path, mounts)


def read_mounts():
    source = Path(os.environ.get("CAMERA_MOUNTS", "/config/mounts.json"))
    data = json.loads(source.read_text())
    return {child: mounting_transform("base", child,
                                      data[child]["translation"], data[child]["rotation"])
            for child in ("theta_link", "insta360_base")}


def image_message(bgr, header):
    return Image(header=header, height=bgr.shape[0], width=bgr.shape[1],
                 encoding="bgr8", step=bgr.shape[1] * 3, data=array("B", bgr.tobytes()))


def reduced_jpeg(data, width, quality=STILL_PREVIEW_QUALITY):
    """Return JPEG bytes no wider than `width`: the input itself when it already fits,
    else a reduced copy. The JPEG is decoded at 1/2, 1/4 or 1/8 scale where that still
    covers `width`, so an 11K still never decodes at full size."""
    import cv2
    import numpy as np

    raw = np.frombuffer(data, dtype=np.uint8)
    smallest = cv2.imdecode(raw, cv2.IMREAD_REDUCED_COLOR_8)
    if smallest is None:
        raise ValueError("still is not a decodable JPEG")
    full_width = smallest.shape[1] * 8
    if full_width <= width:
        return bytes(data)
    flags = {8: cv2.IMREAD_REDUCED_COLOR_8, 4: cv2.IMREAD_REDUCED_COLOR_4,
             2: cv2.IMREAD_REDUCED_COLOR_2, 1: cv2.IMREAD_COLOR}
    factor = next(f for f in (8, 4, 2, 1) if full_width // f >= width)
    bgr = smallest if factor == 8 else cv2.imdecode(raw, flags[factor])
    if bgr.shape[1] > width:
        height = max(1, round(bgr.shape[0] * width / bgr.shape[1]))
        bgr = cv2.resize(bgr, (width, height), interpolation=cv2.INTER_AREA)
    ok, encoded = cv2.imencode(".jpg", bgr, [cv2.IMWRITE_JPEG_QUALITY, quality])
    if not ok:
        raise ValueError("reduced still did not encode")
    return encoded.tobytes()


def safe_file(path, writer):
    temp = path.with_suffix(path.suffix + ".part")
    fd = os.open(temp, os.O_WRONLY | os.O_CREAT | os.O_EXCL, SESSION_FILE_MODE)
    os.close(fd)
    try:
        writer(temp)
        if not temp.stat().st_size:
            raise Refused("camera delivered an empty file")
        with temp.open("rb") as stream:
            os.fchmod(stream.fileno(), SESSION_FILE_MODE)
            os.fsync(stream.fileno())
        temp.replace(path)
    finally:
        temp.unlink(missing_ok=True)


@dataclass
class LiveBag:
    path: Path
    metadata: CaptureMetadata
    activity: FileLock
    request: Request
    kind: str
    confirmed: bool = False
    stop_reason: str | None = None
    stop_result: dict | None = None
    next_rpc_at: float = 0.0


@dataclass(frozen=True)
class RecordingStopped:
    directory: str
    error: str | None = None


class CameraService:
    """Mixin for a camera node. The concrete node owns the device operations."""

    def init_service(self, camera, child, interfaces, *, clock_source=kernel_clock,
                     mounts=None, recorder=None):
        msg, srv = interfaces
        self.camera = camera
        self.commands = ReentrantCallbackGroup()
        self.data_lock = RLock()
        self.root = Path(os.environ.get("CAMERA_SESSION_ROOT", "/sessions")).resolve()
        self.files = Sessions(self.root, camera)
        self.arb = Arbitration(self.files.log)
        offset = self.declare_parameter(
            "pose_clock_offset_uncertainty_ns", 0,
            descriptor=ParameterDescriptor(read_only=True)).value
        self.poses = PoseBuffer(offset)
        self.capture_clock = CaptureClock(clock_source)
        self.mounts = mounts if mounts is not None else read_mounts()
        self.mount = self.mounts[child]
        self.recorder = recorder if recorder is not None else RecorderClient(
            self.root, os.environ.get("CAMERA_RECORDER_SOCKET", "/run/cameras/record.sock"))
        self.bag = None
        self.internal_recording = None
        self.recorder_lock = Lock()
        self.recovery_pending = True
        self.orphan_bag = None
        self.next_recovery_at = 0.0
        self.last_stop = None
        self.pose_log_dirty = False
        self.pending_bag = self.root / f".{camera}-recording.json"
        self.preview_end = ("", "")
        self.last_stamp = 0
        self.status_type = msg.Status
        self.still_frame = child
        # A reduced copy of each finished still, for a client that cannot read the session
        # files; stamped with the wall time in the still's file name.
        self.still_preview_pub = self.create_publisher(
            CompressedImage, "still/preview",
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                       reliability=ReliabilityPolicy.RELIABLE))
        self.status_pub = self.create_publisher(
            msg.Status, "status", QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.gate = self.create_publisher(
            Float64, "_preview_deadline",
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.gate.publish(Float64(data=0.0))
        self.create_subscription(PoseStamped, "/app/robot_pose", self.pose_received, 1)
        self.mount_broadcaster = StaticTransformBroadcaster(self)
        self.publish_mount()
        self.service_tick_group = MutuallyExclusiveCallbackGroup()
        self.create_timer(0.1, self.tick_service, clock=Clock(clock_type=ClockType.STEADY_TIME),
                          callback_group=self.service_tick_group)
        for service_type, name, action, operation, reply in (
            (srv.Capture, "capture", "capture", self.capture, "file"),
            (srv.RecordStart, "record/start", "record/start", self.record_start, "directory"),
            (srv.RecordStop, "record/stop", "record/stop", self.record_stop, "directory"),
            (srv.PreviewLease, "preview/lease", "preview", self.preview, "expires_at_monotonic"),
            (srv.DecodedFrames, "decoded/request", "decoded/request", self.decoded, "image"),
        ):
            self.create_service(service_type, name, self.callback(action, operation, reply),
                                callback_group=self.commands)
        synchronized = self.capture_clock.sample().synchronized
        self.get_logger().info(f"system clock synchronized={synchronized}")

    @property
    def recording(self):
        if self.bag is not None and self.bag.confirmed:
            return self.bag.metadata
        return self.internal_recording

    def publish_still_preview(self, path):
        """Publish a reduced JPEG of the finished still at `path` on still/preview, in a
        background thread so the still's reply does not wait for it. A failure is only
        logged: the still itself is already written and answered."""
        def run():
            try:
                stamp_ns = int(path.name.split("_")[1])
                data = reduced_jpeg(path.read_bytes(), STILL_PREVIEW_WIDTH)
                message = CompressedImage()
                sec, nanosec = divmod(stamp_ns, 1_000_000_000)
                message.header.stamp = Time(sec=sec, nanosec=nanosec)
                message.header.frame_id = self.still_frame
                message.format = "jpeg"
                message.data = array("B", data)
                self.still_preview_pub.publish(message)
            except Exception as exc:
                self.get_logger().warning(f"still preview of {path.name} not published: {exc}")
        Thread(target=run, name="still-preview", daemon=True).start()

    def publish_mount(self):
        transform = TransformStamped()
        transform.header.stamp = self.get_clock().now().to_msg()
        transform.header.frame_id = self.mount["parent"]
        transform.child_frame_id = self.mount["child"]
        t = transform.transform
        t.translation.x, t.translation.y, t.translation.z = self.mount["translation"]
        t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w = self.mount["rotation"]
        self.mount_broadcaster.sendTransform(transform)

    def callback(self, action, operation, field):
        def handle(message, response):
            preview = action == "preview"
            request = Request(
                f"{action}/{message.action}" if preview else action, message.origin,
                message.session_id, getattr(message, "holder", ""))
            try:
                result = self.arb.run(request, lambda: operation(request, message))
            except Exception as exc:
                response.reason = str(exc)
            else:
                setattr(response, "granted" if preview else "success", True)
                if isinstance(result, RecordingStopped):
                    response.directory = result.directory
                    response.reason = result.error or ""
                else:
                    setattr(response, field, result)
            return response
        return handle

    def pose_received(self, message):
        p, q = message.pose.position, message.pose.orientation
        pose = {"position": [p.x, p.y, p.z], "orientation": [q.x, q.y, q.z, q.w]}
        if not all(math.isfinite(x) for values in pose.values() for x in values):
            return
        stamp = message.header.stamp
        with self.data_lock:
            sample = self.capture_clock.sample()
            self.poses.received(pose, message.header.frame_id,
                                stamp.sec * 1_000_000_000 + stamp.nanosec, sample)
            if self.recording:
                self.log_recording_pose(self.recording, sample, "received")

    def log_recording_pose(self, metadata, sample, kind):
        if metadata.data.get("pose_log_error") is not None:
            return
        try:
            self.log_pose(metadata, sample, kind)
        except OSError as exc:
            metadata.data["pose_log_error"] = str(exc)
            self.pose_log_dirty = True
            self.get_logger().error(f"pose log write failed: {exc}")
            try:
                metadata.write()
            except OSError as write_error:
                self.get_logger().error(f"cannot checkpoint pose log failure: {write_error}")
            else:
                self.pose_log_dirty = False

    def log_pose(self, metadata, sample, kind):
        pose, reason = self.poses.at(sample)
        raw = self.poses.latest
        received = None if raw is None else {
            "pose": raw[0], "frame_id": raw[1], "stamp_ns": raw[2],
            "arrival_steady_ns": raw[3].steady_ns,
        }
        append_json(metadata.path.parent / metadata.data["pose_log"], {
            "kind": kind, "pose": pose, "invalid_reason": reason, "received": received,
            "clock": asdict(sample),
        })

    def begin(self, request, path, profile, transfer=None):
        with self.data_lock:
            checkpoint_mounts(path.parent, self.mounts)
            return CaptureMetadata(path, request, self.camera, profile, self.mount,
                                   self.capture_clock, self.poses, transfer)

    def begin_recording(self, request, profile, transfer=None, **fields):
        with self.data_lock:
            path = self.files.file(request.session, "json")
            metadata = self.begin(request, path, profile, transfer)
            metadata.data.update(pose_log=path.with_suffix(".pose.jsonl").name, **fields)
            self.log_recording_pose(metadata, self.capture_clock.sample(), "start")
            metadata.write()
            self.pose_log_dirty = False
            return metadata

    def activity(self):
        return FileLock(self.root / ".activity.lock", shared=True)

    def persist_bag(self, bag):
        write_json(self.pending_bag, {
            "metadata": str(bag.metadata.path.relative_to(self.root)),
            "holder": bag.request.holder, "kind": bag.kind,
            "confirmed": bag.confirmed, "stop_reason": bag.stop_reason,
        })

    def start_live_bag(self, request, profile, kind="recording"):
        if self.bag is not None or self.orphan_bag is not None or self.recovery_pending:
            raise Refused("previous MCAP recording is awaiting reconciliation")
        activity = self.activity()
        try:
            with self.data_lock:
                metadata = self.begin_recording(
                    request, profile, recording_holder=request.holder, recording_kind=kind)
                bag = LiveBag(metadata.path.with_suffix(""), metadata, activity, request, kind)
                self.persist_bag(bag)
                self.bag = bag
                self.last_stop = None
        except Exception:
            activity.close()
            raise
        try:
            with self.recorder_lock:
                result = self.recorder.command("start", self.camera, bag.path)
        except RecorderRejected as exc:
            bag.stop_result = {"state": "inactive", "file": None, "error": str(exc)}
            self.finish_live_bag(bag)
            raise
        except Refused as exc:
            try:
                with self.recorder_lock:
                    active = self.recorder.status(self.camera)["active"]
            except Refused:
                active = None
            if active is None or self.root / active["bag"] != bag.path:
                reason = f"MCAP recording start unconfirmed: {exc}"
                self.mark_live_failure(bag, reason)
                self.queue_live_stop(bag, reason)
                raise Refused(reason) from exc
            result = active
        self.confirm_live_bag(bag, result)
        return str(bag.metadata.path.parent)

    def confirm_live_bag(self, bag, result):
        with self.data_lock:
            metadata = bag.metadata
            file = self.root / result["file"]
            metadata.data.update(
                file=str(file.relative_to(metadata.path.parent)),
                recorder_start_monotonic=result["start_monotonic"],
                recorder_start_stamp_ns=result["start_stamp_ns"],
            )
            bag.confirmed = True
            try:
                self.persist_bag(bag)
                metadata.write()
                self.write_bag_sidecar(metadata.path, metadata.data)
            except OSError as exc:
                self.get_logger().error(f"cannot checkpoint MCAP start: {exc}")
        self.last_stop = None
        self.arb.grant(bag.request, bag.kind)

    def recover_live_bag(self):
        try:
            with self.recorder_lock:
                status = self.recorder.status(self.camera)
        except Refused:
            self.next_recovery_at = time.monotonic() + RECORD_STOP_RETRY_SECONDS
            return
        self.recovery_pending = False
        active = status["active"]
        activity = None
        path = None
        try:
            try:
                pending = json.loads(self.pending_bag.read_text())
            except FileNotFoundError:
                if active is None:
                    return
                pending = {"metadata": active["bag"] + ".json"}
            path = self.root / pending["metadata"]
            if (not path.is_relative_to(self.root) or path.resolve() != path
                    or not path.name.startswith(f"{self.camera}_") or path.suffix != ".json"):
                raise Refused("invalid pending recording metadata path")
            data = json.loads(path.read_text())
            if data["end_stamp_ns"] is not None:
                with self.data_lock:
                    self.write_bag_sidecar(path, data)
                    self.pending_bag.unlink(missing_ok=True)
                if active is not None:
                    self.orphan_bag = self.root / active["bag"]
                return
            request = Request("record/start", data["origin"], data["session_id"] or "",
                              pending.get("holder", data.get("recording_holder", "")))
            kind = pending.get("kind", data.get("recording_kind", "recording"))
            if kind not in {"recording", "manual live"}:
                raise Refused("invalid pending recording hold")
            activity = self.activity()
            with self.data_lock:
                metadata = CaptureMetadata.resume(path, data, self.capture_clock, self.poses)
            bag = LiveBag(path.with_suffix(""), metadata, activity, request, kind,
                          stop_reason=pending.get("stop_reason"))
            self.bag = bag
            if active is not None and self.root / active["bag"] == bag.path:
                self.confirm_live_bag(bag, active)
                self.live_bag_recovered(bag)
            else:
                reason = bag.stop_reason or "reconciled after camera service restart"
                self.queue_live_stop(bag, reason)
                if active is not None:
                    self.orphan_bag = self.root / active["bag"]
        except Exception as exc:
            self.bag = None
            if activity is not None:
                activity.close()
            if active is not None:
                self.orphan_bag = self.root / active["bag"]
            if path is None and active is not None:
                path = self.root / (active["bag"] + ".json")
            self.record_recovery_failure(path, exc)

    def record_recovery_failure(self, path, exc):
        reason = f"cannot recover pending recording: {exc}"
        self.get_logger().error(reason)
        session = ""
        if path is not None and path.parent.parent == self.root:
            session = path.parent.name
        try:
            self.files.log(Request("record/recover", session=session), "failure", reason)
        except OSError as write_error:
            self.get_logger().error(f"cannot log recording recovery failure: {write_error}")
        try:
            self.pending_bag.replace(self.pending_bag.with_suffix(".failed.json"))
        except FileNotFoundError:
            pass
        except OSError as write_error:
            self.get_logger().error(f"cannot archive recording pointer: {write_error}")

    def live_bag_recovered(self, _bag):
        pass

    def queue_live_stop(self, bag, reason, *, requested=False):
        if bag.stop_reason is None or requested:
            bag.stop_reason = reason
        try:
            self.persist_bag(bag)
        except OSError as exc:
            self.get_logger().error(f"cannot checkpoint MCAP stop request: {exc}")

    def mark_live_failure(self, bag, reason):
        with self.data_lock:
            if not bag.metadata.data.get("recording_failure"):
                bag.metadata.data["recording_failure"] = reason
                try:
                    bag.metadata.write()
                except OSError as exc:
                    self.get_logger().error(f"cannot checkpoint recording failure: {exc}")

    def stop_live_bag(self, reason="live recording stopped", *, requested=False):
        bag = self.bag
        self.queue_live_stop(bag, reason, requested=requested)
        bag.next_rpc_at = time.monotonic() + RECORD_STOP_RETRY_SECONDS
        if bag.stop_result is None:
            with self.recorder_lock:
                bag.stop_result = self.recorder_stop(bag.path)
        return self.finish_live_bag(bag)

    def recorder_stop(self, path):
        try:
            return self.recorder.command("stop", self.camera, path)
        except RecorderUnavailable:
            bag = self.bag
            if bag is not None and bag.confirmed and bag.path == path:
                result = self.recorder.closed_bag(self.camera, path)
                if result is not None:
                    return result
            raise
        except RecorderRejected as exc:
            active = self.recorder.status(self.camera)["active"]
            if active is not None and self.root / active["bag"] == path:
                raise
            reason = f"MCAP recorder confirms the bag is inactive after stop refusal: {exc}"
            return {"state": "inactive", "file": None, "error": reason}

    def request_live_stop(self, request):
        if self.bag is None or not self.bag.confirmed:
            if self.last_stop is not None:
                owner, stopped = self.last_stop
                same_holder = self.request_key(request) == self.request_key(owner)
                if request.origin == "operator" or same_holder:
                    return stopped
            raise Refused("no active recording")
        if request.origin != "operator":
            self.arb.owned(request, self.bag.kind)
        return self.stop_live_bag(f"live recording stopped by {request.origin}", requested=True)

    @staticmethod
    def request_key(request):
        return request.origin, request.session, request.holder

    def finish_live_bag(self, bag):
        metadata = bag.metadata
        result = bag.stop_result
        with self.data_lock:
            error = (metadata.data.get("recording_failure") or result["error"]
                     or metadata.data.get("pose_log_error"))
            file = metadata.data["file"]
            if result.get("file"):
                file = str((self.root / result["file"]).relative_to(metadata.path.parent))
            try:
                metadata.finish(error, file=file, recording_stats=result)
                self.write_bag_sidecar(metadata.path, metadata.data)
                self.pending_bag.unlink(missing_ok=True)
            except OSError as exc:
                self.get_logger().error(f"cannot finalize recording metadata: {exc}")
                error = error or str(exc)
                self.recovery_pending = True
                self.next_recovery_at = time.monotonic() + RECORD_STOP_RETRY_SECONDS
            finally:
                self.bag = None
                bag.activity.close()
        reason = bag.stop_reason or "live recording stopped"
        if bag.kind in self.arb.holds:
            self.arb.end(bag.kind, "failure" if error else "stop",
                         f"{reason}: {error}" if error else reason)
        self.hold_event(Request("recording_rate", metadata.data["origin"],
                                metadata.data["session_id"] or ""),
                        "measurement", json.dumps(result))
        stopped = RecordingStopped(str(metadata.path.parent), error)
        if bag.stop_reason and " stopped by " in reason:
            self.last_stop = (bag.request, stopped)
        self.live_bag_finished(bag)
        return stopped

    def live_bag_finished(self, _bag):
        pass

    def check_live_stream(self, _bag):
        return None

    def poll_recording(self):
        now = time.monotonic()
        if not self.arb.lock.acquire(timeout=0.25):
            return
        try:
            bag = self.bag
            if bag is not None and bag.stop_reason is None:
                failure = self.check_live_stream(bag)
                if bag.stop_reason is not None:
                    bag.next_rpc_at = now
                if failure:
                    self.mark_live_failure(bag, failure)
                    self.queue_live_stop(bag, "live recording stopped after capture failure")
                    bag.next_rpc_at = now
            orphan = self.orphan_bag if now >= self.next_recovery_at else None
            recover = self.recovery_pending and now >= self.next_recovery_at
            if orphan is not None:
                self.next_recovery_at = now + RECORD_STOP_RETRY_SECONDS
            if bag is None or now < bag.next_rpc_at:
                bag = None
            else:
                stop = bag.stop_reason is not None
                interval = RECORD_STOP_RETRY_SECONDS if stop else RECORDER_POLL_SECONDS
                bag.next_rpc_at = now + interval
        finally:
            self.arb.lock.release()
        if recover:
            with self.arb.lock:
                self.recover_live_bag()
            return
        if orphan is not None:
            with self.recorder_lock:
                self.recorder_stop(orphan)
            with self.arb.lock:
                self.orphan_bag = None
            return
        if bag is None:
            return
        other_active = False
        try:
            with self.recorder_lock:
                if stop:
                    result = self.recorder_stop(bag.path)
                else:
                    active = self.recorder.status(self.camera)["active"]
                    if active is None or self.root / active["bag"] != bag.path:
                        other_active = active is not None
                        result = self.recorder_stop(bag.path)
                        stop = True
                    elif active["error"]:
                        result = None
                        failure = active["error"]
                    else:
                        return
        except RecorderUnavailable as exc:
            result = self.recorder.closed_bag(self.camera, bag.path) if bag.confirmed else None
            with self.arb.lock:
                if bag is not self.bag:
                    return
                if result is None or bag.stop_reason is None:
                    failure = result["error"] if result is not None else None
                    self.mark_live_failure(bag, failure or str(exc))
                    self.queue_live_stop(bag, "live recording stopped after recorder loss")
                if result is not None:
                    bag.stop_result = result
                    self.finish_live_bag(bag)
            return
        with self.arb.lock:
            if bag is not self.bag:
                return
            if stop:
                bag.stop_result = result
                self.finish_live_bag(bag)
                if other_active:
                    self.recovery_pending = True
            else:
                self.mark_live_failure(bag, failure)
                self.queue_live_stop(bag, "live recording stopped after recorder write failure")

    def write_bag_sidecar(self, path, data):
        if data["file"]:
            write_json((path.parent / data["file"]).with_suffix(".mcap.json"), data)

    def preview(self, request, message):
        if not request.holder:
            raise Refused("preview holder is required")
        action = message.action
        if action == "start":
            self.arb.require(request, {"preview"})
            restore = self.prepare_preview(request)
            expires = self.arb.grant(request, "preview", PREVIEW_SECONDS, restore)
        elif action == "renew":
            expires = self.arb.renew(request, "preview", PREVIEW_SECONDS)
        elif action == "stop":
            self.arb.stop(request, "preview")
            expires = 0.0
        else:
            raise Refused("preview action must be start, renew or stop")
        self.gate.publish(Float64(data=expires))
        return expires

    def hold_event(self, request, outcome, reason=""):
        try:
            self.files.log(request, outcome, reason)
        except OSError as exc:
            self.get_logger().error(f"cannot write request log: {exc}")
        if request.action == "preview/start" and outcome in {"expiry", "stop", "takeover"}:
            self.preview_end = (request.holder, reason)
            self.gate.publish(Float64(data=0.0))

    def tick_service(self):
        sample = self.capture_clock.sample()
        try:
            with self.data_lock:
                metadata = self.recording
                if metadata:
                    if metadata.data["profile"] == "5.7K30":
                        self.log_recording_pose(metadata, sample, "sample")
                    if self.pose_log_dirty or sample.generation > metadata.clock_generation:
                        metadata.checkpoint(sample)
                        self.pose_log_dirty = False
        except OSError as exc:
            self.get_logger().error(f"recording checkpoint: {exc}", throttle_duration_sec=3.0)
        try:
            self.poll_recording()
        except (Refused, OSError) as exc:
            self.get_logger().error(f"recorder reconciliation: {exc}", throttle_duration_sec=3.0)
        try:
            if not self.arb.lock.acquire(timeout=0.25):
                return
            try:
                self.arb.expire()
                preview = self.arb.holds.get("preview")
                holder, expiry = ("", 0.0) if preview is None else (
                    preview.request.holder, preview.expiry)
                ended, reason = self.preview_end
                hold = (self.arb.holds.get("ptz hold") or self.arb.holds.get("recording")
                        or self.arb.holds.get("manual live"))
                if not holder and hold is not None:
                    holder = hold.request.holder or hold.request.origin
                    expiry = hold.expiry or 0.0
                state = self.device_status()
                self.status_pub.publish(self.status_type(
                    holder=holder, lease_expires_at_monotonic=expiry,
                    recording=self.recording is not None, ended_preview_holder=ended,
                    preview_end_reason=reason, **state))
            finally:
                self.arb.lock.release()
        except Exception as exc:
            self.get_logger().error(str(exc), throttle_duration_sec=3.0)

    def close_live_bag(self):
        if self.bag is not None:
            try:
                self.stop_live_bag()
            except Refused as exc:
                self.get_logger().error(str(exc))
            finally:
                if self.bag is not None:
                    self.bag.activity.close()

    def initialize_policy_events(self):
        self.arb.log = self.hold_event

    def increasing_stamp(self, candidate):
        with self.data_lock:
            self.last_stamp = max(self.last_stamp + 1, candidate)
            return self.last_stamp


def spin_camera(factory, args=None):
    rclpy.init(args=args)
    node = None
    executor = MultiThreadedExecutor(num_threads=4)
    try:
        node = factory()
        executor.add_node(node)
        executor.spin()
    except (ExternalShutdownException, KeyboardInterrupt):
        pass
    finally:
        executor.shutdown()
        if node is not None:
            try:
                node.close_camera()
            finally:
                node.destroy_node()
        rclpy.try_shutdown()
