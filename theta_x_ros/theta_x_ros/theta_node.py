"""Humble interface for the THETA X camera service."""

from array import array
import json
import os
from pathlib import Path
import re
import subprocess
import time

from builtin_interfaces.msg import Time
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage
from std_srvs.srv import Trigger
from theta_x_ros_interfaces import msg, srv

from .camera_service import CameraService, image_message, safe_file, spin_camera
from .linux_support import device_lock, kernel_clock
from .live import Live
from .policy import Refused, Request
from .ptp import PowerSavingRefused, Ptp
from .session import write_json


TOPIC = "/theta/image_4k/compressed"
UNAVAILABLE_PTP_STATUS = {
    "mode": "unavailable",
    "capture_state": "unavailable",
    "battery_percent": -1,
    "recording_seconds_left": -1,
    "sleep_delay_seconds": -1,
    "auto_power_off_delay_seconds": -1,
}


def decode(payload):
    import cv2
    import numpy as np

    # Vision's one-shot decode uses a keyframe sequence, independent of preview.
    result = subprocess.run([
        "ffmpeg", "-nostdin", "-v", "error", "-f", "h264", "-i", "pipe:0",
        "-an", "-frames:v", "1", "-f", "image2pipe", "-vcodec", "png", "pipe:1",
    ], input=payload, capture_output=True, timeout=5, check=True)
    bgr = cv2.imdecode(np.frombuffer(result.stdout, dtype=np.uint8), cv2.IMREAD_COLOR)
    if bgr is None:
        raise Refused("THETA keyframe did not decode")
    return bgr


class ThetaCamera(CameraService, Node):
    def __init__(self, ptp=None, live_factory=Live, *, mounts=None, recorder=None,
                 clock_source=kernel_clock, **kwargs):
        super().__init__("theta_camera", namespace="theta", **kwargs)
        self.ptp = ptp if ptp is not None else Ptp(
            still_timeout=float(os.environ.get("THETA_STILL_TIMEOUT", "35")))
        self.ptp.report_power_settings = self.record_power_settings
        self.ptp.check_power_saving()
        self.live = live_factory(self.publish_h264, self.get_logger().error)
        self.auto_bag = None
        self.live_bag = None
        self.video_before = None
        self.video_activity = None
        self.video_previous_mode = None
        self.resume_live = False
        self.cached_status = {**UNAVAILABLE_PTP_STATUS, **self.ptp.power_settings}
        self.last_header = None
        self.frame_pub = self.create_publisher(CompressedImage, TOPIC, qos_profile_sensor_data)
        self.init_service("theta", "theta_link", (msg, srv), clock_source=clock_source,
                          mounts=mounts, recorder=recorder)
        self.initialize_policy_events()
        self.status_group = MutuallyExclusiveCallbackGroup()
        self.create_timer(1.0, self.poll_usb, callback_group=self.status_group)
        for name, operation in (
            ("mode/live", lambda request: self.manual_mode(request, "live")),
            ("mode/survey", lambda request: self.manual_mode(request, "photo")),
            ("photo", lambda request: self.take_still(request, "11K")),
        ):
            self.create_service(Trigger, name, self.trigger(name, operation),
                                callback_group=self.commands)
        self.create_service(srv.TransferVideo, "video/transfer",
                            self.callback("video/transfer", self.transfer, "file"),
                            callback_group=self.commands)

    def trigger(self, name, operation):
        def run(_message, response):
            request = Request.trusted("capture" if name == "photo" else name, f"/theta/{name}")
            try:
                result = self.arb.run(request, lambda: operation(request))
            except Exception as exc:
                response.message = str(exc)
            else:
                response.success, response.message = True, result
            return response
        return run

    def publish_h264(self, payload):
        wall = self.increasing_stamp(time.time_ns())
        sec, ns = divmod(wall, 1_000_000_000)
        image = CompressedImage()
        image.header.stamp = Time(sec=sec, nanosec=ns)
        image.header.frame_id = "theta_link"
        image.format = "h264"
        image.data = array("B", payload)
        self.last_header = image.header
        self.frame_pub.publish(image)

    def record_power_settings(self, device, settings):
        power_record = {
            **settings, "power_saving_usb": f"05ca:{device.product} {device.port}",
        }
        path = os.environ.get("THETA_START_RECORD")
        if path:
            record_path = Path(path)
            record = json.loads(record_path.read_text())
            write_json(record_path, {**record, **power_record})
        self.get_logger().info(json.dumps(power_record, sort_keys=True))

    def poll_usb(self):
        if not self.ptp.io_lock.acquire(blocking=False):
            return
        try:
            # Skip a pending camera command. The PTP lock still serializes USB
            # traffic if a command arrives while this snapshot is in progress.
            if not self.arb.lock.acquire(blocking=False):
                return
            self.arb.lock.release()
            self.cached_status = self.ptp.status()
        except (RuntimeError, ValueError, OSError) as exc:
            self.cached_status = UNAVAILABLE_PTP_STATUS.copy()
            if isinstance(exc, PowerSavingRefused):
                self.cached_status.update(exc.settings)
            self.get_logger().warning(str(exc), throttle_duration_sec=5.0)
        finally:
            self.ptp.io_lock.release()

    def device_status(self):
        return {**self.cached_status, "stream_available": self.live.ready}

    def change_mode(self, request, mode):
        def log(reason):
            self.files.log(request, "mode_change", reason)

        if mode != "live":
            self.live.stop()
            self.last_header = None
            if self.auto_bag is not None:
                bag, self.auto_bag = self.auto_bag, None
                try:
                    self.stop_live_bag(bag)
                except Exception as exc:
                    log(f"live bag closed with error: {exc}")
        actual = self.ptp.change("photo" if mode == "asleep" else mode, log)
        if mode == "asleep":
            self.ptp.set("other/d80e", 1)
            actual = self.ptp.wait(lambda: self.ptp.mode() == "asleep" and "asleep",
                                   5, "THETA did not restore sleep mode")
            log(f"read back mode {actual}")
        self.cached_status["mode"] = actual
        self.cached_status.update(self.ptp.power_settings)
        return actual

    def open_live(self, request, automatic):
        previous = self.ptp.mode()
        self.change_mode(request, "live")
        try:
            if self.live.ready:
                return
            usb = self.ptp.usb()
            if usb is None or usb.speed < 5000:
                raise Refused("THETA live 4K requires a USB 3 link")
            bag = self.start_live_bag(request, "live4k")
            if automatic:
                self.auto_bag = bag
            else:
                self.live_bag = bag
            self.live.start()
        except Exception:
            try:
                self.close_live(request, previous)
            except Exception as exc:
                self.files.log(request, "restore_failed", str(exc))
            raise

    def close_live(self, request, previous):
        self.live.stop()
        if self.live_bag is not None:
            bag, self.live_bag = self.live_bag, None
            try:
                self.stop_live_bag(bag)
            except Exception as exc:
                self.files.log(request, "recording_failed", str(exc))
        if self.auto_bag is not None:
            bag, self.auto_bag = self.auto_bag, None
            try:
                self.stop_live_bag(bag)
            except Exception as exc:
                self.files.log(request, "recording_failed", str(exc))
        self.change_mode(request, previous)

    def manual_mode(self, request, mode):
        self.arb.require(request, {"recording", "preview"}, preempt={"preview"})
        if mode == "live":
            self.open_live(request, automatic=True)
        else:
            self.change_mode(request, mode)
        return mode

    def capture(self, request, message):
        return self.take_still(request, message.profile or "11K")

    def take_still(self, request, profile):
        self.arb.require(request, {"recording", "preview"}, preempt={"preview"})
        with self.activity():
            self.change_mode(request, "photo")
            image = self.files.file(request.session, "jpg")
            metadata = self.begin(request, image.with_suffix(".jpg.json"), profile)
            try:
                safe_file(image, lambda temp: self.ptp.still(
                    temp, profile, lambda line: self.files.log(request, "mode_change", line)))
            except Exception as exc:
                metadata.finish(str(exc))
                raise
            metadata.finish(file=image.name)
        return image.name

    def prepare_preview(self, request):
        self.arb.require(request, {"recording"})
        previous, was_streaming = self.ptp.mode(), self.live.ready
        self.open_live(request, automatic=True)

        def restore():
            if not was_streaming:
                self.close_live(request, previous)
            elif self.ptp.mode() != previous:
                self.live.stop()
                self.open_live(request, automatic=True)

        return restore

    def decoded(self, request, _message):
        self.arb.require(request, {"recording"} if self.video_before is not None else ())
        previous, was_streaming = self.ptp.mode(), self.live.ready
        if not was_streaming:
            self.open_live(request, automatic=True)
        try:
            payload = self.ptp.wait(self.live.decode_input, 5, "no THETA keyframe")
            return image_message(decode(payload), self.last_header)
        finally:
            if not was_streaming:
                self.close_live(request, previous)

    def record_start(self, request, message):
        if request.origin not in {"operator", "mission"}:
            raise Refused("recording can be started only by operator and mission origins")
        self.arb.require(request, {"recording", "preview"}, preempt={"preview"})
        profile = message.profile or "5.7K30"
        if profile not in {"5.7K30", "live4k"}:
            raise Refused("THETA recording profile must be 5.7K30 or live4k")
        self.video_previous_mode = self.ptp.mode()
        self.resume_live = self.live.ready
        if profile == "live4k":
            # Replace an automatic live bag with the mission's named bag.
            self.close_live(request, self.video_previous_mode)
            self.open_live(request, automatic=False)
        else:
            activity = self.activity()
            before = metadata = None
            try:
                self.change_mode(request, "video")
                self.ptp.verify_video_settings(os.environ.get("THETA_VIDEO_PROPERTY"),
                                               os.environ.get("THETA_VIDEO_VALUE"))
                before = set(self.ptp.video_files())
                metadata = self.begin_recording(request, profile, transfer="recording")
                metadata.data["camera_files_before"] = sorted(before)
                metadata.write()
                self.ptp.video_start()
            except Exception as exc:
                self.finish_recording(str(exc))
                if metadata is not None:
                    # A timed-out command can have reached the camera. Preserve
                    # the hold and metadata until an operator can confirm stop.
                    try:
                        possibly_recording = self.ptp.get("other/d808") != "0"
                    except Exception:
                        possibly_recording = True
                    if possibly_recording:
                        self.video_before, self.video_activity = before, activity
                        self.recording = metadata
                        self.arb.grant(request, "recording")
                    else:
                        activity.close()
                else:
                    activity.close()
                raise
            self.video_activity, self.video_before = activity, before
        self.arb.grant(request, "recording")
        return str(self.recording.path.parent)

    def record_stop(self, request, _message):
        self.arb.owned(request, "recording")
        if self.recording is None:
            raise Refused("recording metadata is unavailable")
        directory = str(self.recording.path.parent)
        if self.video_before is not None:
            file = self.ptp.video_stop(self.video_before)
            self.finish_recording(camera_file=file, transfer="pending")
            self.video_before = None
            self.video_activity.close()
            self.video_activity = None
            self.arb.end("recording", "stop", f"internal video file confirmed after stop by {request.origin}")
            self.change_mode(request, "photo")
        else:
            bag, self.live_bag = self.live_bag, None
            self.live.stop()
            self.arb.end("recording", "stop", f"live recording stopped by {request.origin}")
            try:
                self.stop_live_bag(bag)
            finally:
                if self.resume_live:
                    self.open_live(request, automatic=True)
                else:
                    self.change_mode(request, self.video_previous_mode)
        return directory

    def transfer(self, request, message):
        if request.origin != "operator" or not message.idle_confirmed:
            raise Refused("operator confirmation of idle is required for transfer")
        self.arb.require(request, {"recording", "preview"})
        if self.auto_bag is not None:
            raise Refused("live capture is active; stop it before transfer")
        directory = self.files.directory(request.session)
        name = message.metadata_file
        if not re.fullmatch(r"theta_[0-9]+_[a-f0-9]{32}\.json", name):
            raise Refused("name the THETA recording metadata file")
        path = directory / name
        if path.is_symlink():
            raise Refused("metadata path must not be a symlink")
        data = json.loads(path.read_text())
        if data["camera"] != "theta" or data["session_id"] != (request.session or None):
            raise Refused("recording metadata does not match this session")
        if not data["complete"] or not data["camera_file"]:
            raise Refused("THETA internal recording is incomplete")
        if data["transfer"] == "verified":
            return data["file"]
        with self.activity():
            output = path.with_suffix(".mp4")
            checksum = None

            def download(temp):
                nonlocal checksum
                checksum = self.ptp.transfer(data["camera_file"], temp)

            try:
                self.change_mode(request, "photo")
                safe_file(output, download)
            except Exception as exc:
                data.update(transfer="failed", transfer_reason=str(exc))
                write_json(path, data)
                raise
            data.update(transfer="verified", file=output.name, sha256=checksum,
                        transfer_reason=None)
            write_json(path, data)
            write_json(output.with_suffix(".mp4.json"), data)
        return output.name

    def close_camera(self):
        self.live.stop()
        for bag in (self.auto_bag, self.live_bag):
            if bag is not None:
                try:
                    self.stop_live_bag(bag)
                except Exception as exc:
                    self.get_logger().error(str(exc))
        if self.video_activity:
            # The camera may still be recording. Persist incomplete metadata.
            self.finish_recording("service interrupted before internal stop")
            self.video_activity.close()


def main(args=None):
    try:
        with device_lock("theta"):
            spin_camera(ThetaCamera, args)
    except (Refused, PowerSavingRefused) as exc:
        raise SystemExit(str(exc)) from exc
