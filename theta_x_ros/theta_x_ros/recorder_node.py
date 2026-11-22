"""Record the selected camera's native CompressedImage messages to MCAP."""

import json
import os
from pathlib import Path
import socketserver
from threading import RLock, Thread
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
import rosbag2_py
from sensor_msgs.msg import CompressedImage

from .linux_support import FileLock


TOPICS = {
    "theta": "/theta/image_4k/compressed",
    "insta360": "/insta360/camera/image_raw/compressed",
}


class Bag:
    def __init__(self, path, topic, activity=None):
        self.path = path
        self.activity = activity
        self.topic = topic
        self.lock = RLock()
        self.count = 0
        self.start = time.monotonic()
        self.failure = None
        self.subscription = None
        self.writer = rosbag2_py.SequentialWriter()
        options = rosbag2_py.StorageOptions(uri=str(path), storage_id="mcap")
        self.writer.open(options, rosbag2_py.ConverterOptions("cdr", "cdr"))
        self.writer.create_topic(rosbag2_py.TopicMetadata(
            name=topic, type="sensor_msgs/msg/CompressedImage",
            serialization_format="cdr", offered_qos_profiles=""))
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
                self.failure = str(exc)

    def close(self):
        with self.lock:
            if self.writer is not None:
                # Older Humble bindings close on destruction.
                writer, self.writer = self.writer, None
                try:
                    if hasattr(writer, "close"):
                        writer.close()
                finally:
                    del writer
                    if self.activity is not None:
                        self.activity.close()
                        self.activity = None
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

    def command(self, request):
        camera, operation = request["camera"], request["operation"]
        topic = TOPICS[camera]
        path = self.root / request["bag"]
        if (not path.is_relative_to(self.root) or path.resolve() != path
                or not path.name.startswith(camera + "_") or not path.parent.is_dir()):
            raise ValueError("invalid recording path")
        if operation == "start":
            if camera in self.bags:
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
            return {"file": str(path.relative_to(self.root) / f"{path.name}_0.mcap")}
        if operation != "stop":
            raise ValueError("unknown recorder command")
        bag = self.bags.get(camera)
        if bag is None or bag.path != path:
            raise ValueError("recording is not active")
        self.bags.pop(camera)
        self.destroy_subscription(bag.subscription)
        return bag.close()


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
                for bag in recorder.bags.values():
                    bag.close()
                recorder.destroy_node()
                rclpy.try_shutdown()
                spool.unlink(missing_ok=True)
