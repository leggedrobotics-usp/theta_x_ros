"""Record the selected camera's native CompressedImage messages to MCAP."""

import json
import os
from pathlib import Path
import socketserver
from threading import RLock, Thread
import time
from uuid import uuid4

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
import rosbag2_py
from sensor_msgs.msg import CompressedImage

from .linux_support import FileLock, RECORDER_RECEIPT, RECORDER_WRITER_LOCK
from .session import write_json


TOPICS = {
    "theta": "/theta/image_4k/compressed",
    "insta360": "/insta360/camera/image_raw/compressed",
}


class Bag:
    def __init__(self, path, topic, activity=None):
        self.path = path
        self.activity = activity
        self.writer_lock = None
        self.topic = topic
        self.lock = RLock()
        self.count = 0
        self.start = time.monotonic()
        self.start_stamp_ns = time.time_ns()
        self.failure = None
        self.subscription = None
        self.writer = rosbag2_py.SequentialWriter()
        options = rosbag2_py.StorageOptions(uri=str(path), storage_id="mcap")
        self.writer.open(options, rosbag2_py.ConverterOptions("cdr", "cdr"))
        self.writer.create_topic(rosbag2_py.TopicMetadata(
            name=topic, type="sensor_msgs/msg/CompressedImage",
            serialization_format="cdr", offered_qos_profiles=""))
        if activity is not None:
            self.writer_lock = FileLock(path / RECORDER_WRITER_LOCK)
        self.last_stamp = 0
        self.first_frame = self.last_frame = None

    def write(self, message):
        with self.lock:
            if self.writer is None or self.failure is not None:
                return
            try:
                # Raw subscription receives serialized ROS CDR without decoding the image.
                self.last_stamp = max(time.time_ns(), self.last_stamp + 1)
                self.writer.write(self.topic, message, self.last_stamp)
                self.last_frame = time.monotonic()
                if self.first_frame is None:
                    self.first_frame = self.last_frame
                self.count += 1
            except Exception as exc:
                self.failure = str(exc) or type(exc).__name__

    def status(self, root):
        with self.lock:
            path = self.path.relative_to(root)
            return {"bag": str(path), "file": str(path / f"{path.name}_0.mcap"),
                    "start_monotonic": self.start, "start_stamp_ns": self.start_stamp_ns,
                    "error": self.failure}

    def close(self):
        with self.lock:
            if self.writer is not None:
                # Older Humble bindings close on destruction.
                writer, self.writer = self.writer, None
                try:
                    if hasattr(writer, "close"):
                        writer.close()
                except Exception as exc:
                    self.failure = self.failure or str(exc) or type(exc).__name__
                finally:
                    del writer
                    if self.activity is not None:
                        self.activity.close()
                        self.activity = None
                    if self.writer_lock is not None:
                        self.writer_lock.close()
                        self.writer_lock = None
            elapsed = time.monotonic() - self.start
            frame_span = self.last_frame - self.first_frame if self.count > 1 else 0.0
            return {"frames": self.count, "seconds": elapsed, "frame_span_seconds": frame_span,
                    "fps": (self.count - 1) / frame_span if frame_span else 0.0,
                    "error": self.failure or (None if self.count else "no frames recorded")}


class Recorder(Node):
    def __init__(self, root):
        super().__init__("camera_mcap_recorder", enable_rosout=False)
        self.root = Path(root).resolve()
        self.bags = {}
        self.recorder_id = uuid4().hex
        self.last_stop = {}

    def command(self, request):
        camera, operation = request["camera"], request["operation"]
        topic = TOPICS[camera]
        bag = self.bags.get(camera)
        if operation == "status":
            return {"recorder_id": self.recorder_id,
                    "active": bag.status(self.root) if bag is not None else None}
        relative = Path(request["bag"])
        if (relative.is_absolute() or ".." in relative.parts
                or not relative.name.startswith(camera + "_")):
            raise ValueError("invalid recording path")
        path = self.root / relative
        if operation == "stop":
            # Stop by the identity supplied at start, even after a directory rename.
            if bag is not None and bag.path == path:
                return self.finish(camera, bag)
            cached = self.last_stop.get(camera)
            if cached is not None and cached["bag"] == str(relative):
                return cached
            receipt = path / RECORDER_RECEIPT
            if receipt.resolve() == receipt and receipt.is_file():
                return json.loads(receipt.read_text())
            return {"state": "inactive", "bag": str(relative), "file": None,
                    "error": "MCAP recorder confirms the bag is inactive"}
        if operation != "start":
            raise ValueError("unknown recorder command")
        if path.resolve() != path or not path.parent.is_dir() or path.exists():
            raise ValueError("invalid or already used recording path")
        if bag is not None:
            raise ValueError(f"{camera} already records")
        activity = FileLock(self.root / ".activity.lock", shared=True)
        try:
            bag = Bag(path, topic, activity)
        except Exception:
            activity.close()
            raise
        try:
            bag.subscription = self.create_subscription(
                CompressedImage, topic, bag.write, qos_profile_sensor_data, raw=True)
            match_deadline = time.monotonic() + 1
            while not self.count_publishers(topic):
                if time.monotonic() >= match_deadline:
                    raise RuntimeError(f"MCAP recorder did not match {topic}")
                time.sleep(0.02)
        except Exception:
            if bag.subscription is not None:
                self.destroy_subscription(bag.subscription)
            bag.close()
            raise
        self.bags[camera] = bag
        return bag.status(self.root)

    def finish(self, camera, bag):
        self.destroy_subscription(bag.subscription)
        activity, bag.activity = bag.activity, None
        writer_lock, bag.writer_lock = bag.writer_lock, None
        try:
            result = {**bag.status(self.root), **bag.close(), "state": "finished"}
            self.last_stop[camera] = result
            del self.bags[camera]
            try:
                receipt = bag.path / RECORDER_RECEIPT
                if receipt.resolve() != receipt:
                    raise OSError("recorder result path traverses a symlink")
                write_json(receipt, result)
            except OSError as exc:
                self.get_logger().warning(f"cannot persist recorder stop result: {exc}")
            return result
        finally:
            writer_lock.close()
            activity.close()


class Control(socketserver.StreamRequestHandler):
    def handle(self):
        self.connection.settimeout(3)
        try:
            request = json.loads(self.rfile.readline(8192))
            reply = {"success": True, "result": self.server.recorder.command(request)}
        except Exception as exc:
            reply = {"success": False, "reason": str(exc)}
        try:
            self.wfile.write(json.dumps(reply).encode() + b"\n")
        except OSError:
            self.server.recorder.get_logger().warning("recorder command reply disconnected")


def main():
    spool = Path(os.environ.get("CAMERA_RECORDER_SOCKET", "/run/cameras/record.sock"))
    with FileLock(spool.with_suffix(".lock"), "MCAP recorder"):
        spool.unlink(missing_ok=True)
        rclpy.init()
        recorder = Recorder(os.environ.get("CAMERA_SESSION_ROOT", "/sessions"))
        with socketserver.UnixStreamServer(str(spool), Control) as server:
            spool.chmod(0o660)
            server.recorder = recorder
            server_thread = Thread(target=server.serve_forever)
            server_thread.start()
            try:
                rclpy.spin(recorder)
            except (KeyboardInterrupt, ExternalShutdownException):
                pass
            finally:
                server.shutdown()
                server_thread.join()
                for camera, bag in tuple(recorder.bags.items()):
                    recorder.finish(camera, bag)
                recorder.destroy_node()
                rclpy.try_shutdown()
                spool.unlink(missing_ok=True)
