"""ROS adapters for the shared camera policy and session lifecycle."""

from array import array
from dataclasses import asdict
import json
import math
import os
from pathlib import Path
from threading import RLock

from geometry_msgs.msg import PoseStamped, TransformStamped
import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import Image
from std_msgs.msg import Float64
from tf2_ros import StaticTransformBroadcaster

from .linux_support import FileLock, RecorderClient, kernel_clock
from .policy import Arbitration, PREVIEW_SECONDS, Refused, Request
from .session import (
    CaptureClock, CaptureMetadata, PoseBuffer, Sessions, append_json,
    mounting_transform, write_json,
)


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


def safe_file(path, writer):
    temp = path.with_suffix(path.suffix + ".part")
    try:
        writer(temp)
        if not temp.stat().st_size:
            raise Refused("camera delivered an empty file")
        with temp.open("rb") as stream:
            os.fsync(stream.fileno())
        temp.replace(path)
    finally:
        temp.unlink(missing_ok=True)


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
        self.poses = PoseBuffer()
        self.capture_clock = CaptureClock(clock_source)
        self.mounts = mounts if mounts is not None else read_mounts()
        self.mount = self.mounts[child]
        self.recorder = recorder if recorder is not None else RecorderClient(
            self.root, os.environ.get("CAMERA_RECORDER_SOCKET", "/run/cameras/record.sock"))
        self.recording = None
        self.preview_end = ("", "")
        self.last_stamp = 0
        self.status_type = msg.Status
        self.status_pub = self.create_publisher(
            msg.Status, "status", QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.gate = self.create_publisher(
            Float64, "_preview_deadline",
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.gate.publish(Float64(data=0.0))
        self.create_subscription(PoseStamped, "/app/robot_pose", self.pose_received, 1)
        self.mount_broadcaster = StaticTransformBroadcaster(self)
        self.publish_mount()
        self.create_timer(0.1, self.tick_service, clock=Clock(clock_type=ClockType.STEADY_TIME))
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
                setattr(response, field, result)
            return response
        return handle

    def pose_received(self, message):
        p, q = message.pose.position, message.pose.orientation
        pose = {"position": [p.x, p.y, p.z], "orientation": [q.x, q.y, q.z, q.w]}
        if not all(math.isfinite(x) for values in pose.values() for x in values):
            return
        stamp = message.header.stamp
        sample = self.capture_clock.sample()
        with self.data_lock:
            self.poses.received(pose, message.header.frame_id,
                                stamp.sec * 1_000_000_000 + stamp.nanosec, sample)
            if self.recording:
                self.log_pose(self.recording, sample, "received")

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
        checkpoint_mounts(path.parent, self.mounts)
        return CaptureMetadata(path, request, self.camera, profile, self.mount,
                               self.capture_clock, self.poses, transfer)

    def begin_recording(self, request, profile, transfer=None):
        path = self.files.file(request.session, "json")
        with self.data_lock:
            if self.recording is not None:
                raise Refused("recording metadata already active")
            metadata = self.begin(request, path, profile, transfer)
            pose_log = path.with_suffix(".pose.jsonl").name
            metadata.data.update(pose_log=pose_log)
            self.log_pose(metadata, self.capture_clock.sample(), "start")
            metadata.write()
            self.recording = metadata
            return metadata

    def finish_recording(self, error=None, **fields):
        with self.data_lock:
            metadata, self.recording = self.recording, None
            if metadata is not None:
                metadata.finish(error, **fields)

    def activity(self):
        return FileLock(self.root / ".activity.lock", shared=True)

    def start_live_bag(self, request, profile):
        activity = self.activity()
        bag = None
        try:
            metadata = self.begin_recording(request, profile)
            bag = metadata.path.with_suffix("")
            result = self.recorder.command("start", self.camera, bag)
            mcap_path = self.root / result["file"]
            metadata.data["file"] = str(mcap_path.relative_to(metadata.path.parent))
            metadata.write()
            write_json(mcap_path.with_suffix(".mcap.json"), metadata.data)
        except Exception as exc:
            if bag is not None:
                try:
                    self.recorder.command("stop", self.camera, bag)
                except Exception as stop_error:
                    self.get_logger().error(str(stop_error))
            if self.recording is not None:
                self.finish_recording(str(exc))
            activity.close()
            raise
        return bag, metadata, activity

    def stop_live_bag(self, live_bag):
        bag, metadata, activity = live_bag
        try:
            result = self.recorder.command("stop", self.camera, bag)
            self.finish_recording(result["error"], recording_stats=result)
            self.files.log(Request("recording_rate", metadata.data["origin"],
                                   metadata.data["session_id"] or ""),
                           "measurement", json.dumps(result))
            if result["error"]:
                raise Refused(result["error"])
        except Exception as exc:
            self.finish_recording(str(exc))
            raise
        finally:
            activity.close()
            file = metadata.data["file"]
            if file:
                write_json((metadata.path.parent / file).with_suffix(".mcap.json"), metadata.data)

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
        self.files.log(request, outcome, reason)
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
                        self.log_pose(metadata, sample, "sample")
                    jumps = metadata.data["clock_discontinuities"]
                    known = metadata.data["clock"]["generation"] + len(jumps)
                    if sample.generation > known:
                        metadata.checkpoint(sample)
            if not self.arb.lock.acquire(blocking=False):
                return
            try:
                self.arb.expire()
                preview = self.arb.holds.get("preview")
                holder, expiry = ("", 0.0) if preview is None else (
                    preview.request.holder, preview.expiry)
                ended, reason = self.preview_end
                hold = self.arb.holds.get("ptz hold") or self.arb.holds.get("recording")
                if not holder and hold is not None:
                    holder = hold.request.holder or hold.request.origin
                    expiry = hold.expiry or 0.0
                state = self.device_status()
                self.status_pub.publish(self.status_type(
                    holder=holder, lease_expires_at_monotonic=expiry,
                    recording=metadata is not None, ended_preview_holder=ended,
                    preview_end_reason=reason, **state))
            finally:
                self.arb.lock.release()
        except Exception as exc:
            self.get_logger().error(str(exc), throttle_duration_sec=3.0)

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
