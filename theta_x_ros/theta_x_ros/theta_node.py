"""Humble interface for the THETA X camera service."""

from array import array
import json
import os
from pathlib import Path
import re
import shutil
import subprocess
import time

from builtin_interfaces.msg import Time
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage
from std_srvs.srv import Trigger
from theta_x_ros_interfaces import msg, srv

from .camera_service import CameraService, RecordingStopped, image_message, safe_file, spin_camera
from .linux_support import device_lock, kernel_clock
from .live import Live
from .policy import MAX_LEASE_SECONDS, Refused, Request
from .ptp import (
    STORAGE_UNAVAILABLE, PowerSavingRefused, Ptp, UvcReleaseError, health_values, power_off_flags,
)
from .session import write_json


MANUAL_LIVE_DISK_FLOOR_BYTES = 2 * 1024 ** 3
INTERNAL_CLIP_LIMIT_SECONDS = 300


TOPIC = "/theta/image_4k/compressed"
UNAVAILABLE_PTP_STATUS = {
    "mode": "unavailable",
    "capture_state": "unavailable",
    "recording_seconds_left": -1,
    "sleep_delay_seconds": -1,
    "auto_power_off_delay_seconds": -1,
    "functional_mode": -1,
    "usb_shooting_allowed": False,
    "recording_elapsed_seconds": -1,
    "remaining_video_seconds": -1,
    **STORAGE_UNAVAILABLE,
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
        try:
            self.ptp.check_power_saving()
        except (RuntimeError, ValueError, OSError) as exc:
            self.destroy_node()
            raise Refused(f"THETA startup refused: {exc}") from exc
        self.live = live_factory(self.publish_h264, self.get_logger().error)
        self.ptp.stream_active = lambda: self.live.active
        self.video_before = None
        self.video_activity = None
        self.video_last_recording = None
        self.live_previous_mode = None
        self.cached_status = {**UNAVAILABLE_PTP_STATUS, **self.ptp.power_settings}
        self.health = health_values()
        self.health_stamp_ns = 0
        self.last_error_info = -1
        self.usb_loss_reported = False
        self.power_off_cause = ""
        self.live_end_health = None
        self.frame_pub = self.create_publisher(CompressedImage, TOPIC, qos_profile_sensor_data)
        self.init_service("theta", "theta_link", (msg, srv), clock_source=clock_source,
                          mounts=mounts, recorder=recorder)
        self.initialize_policy_events()
        self.recover_live_bag()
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
        self.frame_pub.publish(image)
        return image.header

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

    def remember_health(self, readings, phase):
        previous, self.health = self.health, readings
        valid = any(readings[key] >= 0 for key in ("battery_percent", "error_info", "battery_status_code"))
        self.health_stamp_ns = time.time_ns() if valid else 0
        if readings["error_info"] >= 0:
            self.last_error_info = readings["error_info"]
        if valid:
            self.usb_loss_reported = False
            self.power_off_cause = ""
        if previous != readings or phase in {"before_live", "after_live"}:
            row = json.dumps({"event": "theta_health_changed" if previous != readings else "theta_health",
                              "phase": phase, **self.health_snapshot()}, sort_keys=True)
            log = self.get_logger()
            if readings["board_temperature_warning"]:
                log.warning(row)
            else:
                log.info(row)

    def health_snapshot(self):
        return {**self.health, "health_stamp_ns": self.health_stamp_ns,
                "power_off_cause": self.power_off_cause, "last_error_info": self.last_error_info}

    def refresh_health(self, phase):
        self.remember_health(self.ptp.health(), phase)
        return self.health_snapshot()

    def report_usb_loss(self, reason):
        if not self.usb_loss_reported:
            self.usb_loss_reported = True
            self.power_off_cause = ", ".join(power_off_flags(self.last_error_info))
            self.health, self.health_stamp_ns = health_values(), 0
            self.get_logger().warning(json.dumps({
                "event": "theta_usb_lost", "last_error_info": self.last_error_info,
                "power_off_cause": self.power_off_cause or None,
            }, sort_keys=True))
        if self.power_off_cause:
            return f"{reason}: {self.power_off_cause} (last ErrorInfo 0x{self.last_error_info:08x})"
        return reason

    def begin(self, request, path, profile, transfer=None):
        if not self.live.active:
            self.refresh_health("capture_start")
        with self.data_lock:
            metadata = super().begin(request, path, profile, transfer)
            metadata.data["theta_health_start"] = self.health_snapshot()
            metadata.write()
            return metadata

    def poll_usb(self):
        if not self.ptp.io_lock.acquire(blocking=False):
            return
        recording = None
        connected = True
        try:
            # Skip a pending camera command. The PTP lock still serializes USB
            # traffic if a command arrives while this snapshot is in progress.
            if not self.arb.lock.acquire(blocking=False):
                return
            recording = self.internal_recording
            self.arb.lock.release()
            connected = self.ptp.usb() is not None
            status = self.ptp.status()
            if "error_info" in status:
                self.remember_health({name: status.pop(name) for name in self.health}, "poll")
            self.cached_status = status
        except (RuntimeError, ValueError, OSError) as exc:
            if not connected:
                self.report_usb_loss("THETA USB unavailable")
            self.cached_status = UNAVAILABLE_PTP_STATUS.copy()
            if isinstance(exc, PowerSavingRefused):
                self.cached_status.update(exc.settings)
            self.get_logger().warning(str(exc), throttle_duration_sec=5.0)
        finally:
            self.ptp.io_lock.release()
        if recording is not None:
            observed = self.capture_clock.sample()
            with self.arb.lock:
                if recording is self.internal_recording:
                    self.check_internal_video(connected, observed)

    def device_status(self):
        return {**self.cached_status, **self.health, "health_stamp_ns": self.health_stamp_ns,
                "power_off_cause": self.power_off_cause, "stream_available": self.live.ready}

    def change_mode(self, request, mode):
        def log(reason):
            self.hold_event(request, "mode_change", reason)

        with self.ptp.io_lock:
            if mode != "live":
                self.stop_live()
            actual = self.ptp.change("photo" if mode == "asleep" else mode, log)
            if mode == "asleep":
                self.ptp.set("other/d80e", 1)
                actual = self.ptp.wait(lambda: self.ptp.mode() == "asleep" and "asleep",
                                       5, "THETA did not restore sleep mode")
                log(f"read back mode {actual}")
            self.cached_status["mode"] = actual
            self.cached_status.update(self.ptp.power_settings)
            return actual

    def stop_live(self):
        opened = self.live.opened
        self.live.stop()
        if opened:
            device = self.ptp.usb()
            if device is None:
                self.report_usb_loss("THETA USB unavailable after live")
                self.live_end_health = self.health_snapshot()
                raise UvcReleaseError("THETA disappeared during live stream shutdown")
            self.ptp.wait_for_live_interface(device)
            self.live_end_health = self.refresh_health("after_live")

    def open_live(self, request):
        with self.ptp.io_lock:
            if self.live.ready:
                return
            self.stop_live()
            self.change_mode(request, "live")
            usb = self.ptp.usb()
            if usb is None or usb.speed < 5000:
                raise Refused("THETA live 4K requires a USB 3 link")
            self.live_end_health = None
            self.refresh_health("before_live")
            self.live.start()

    def end_live(self, request, previous):
        with self.ptp.io_lock:
            if previous == "live":
                self.stop_live()
            return self.change_mode(request, previous)

    def restore_live(self, request, previous):
        try:
            self.end_live(request, previous)
        except (RuntimeError, ValueError, OSError) as exc:
            self.hold_event(request, "restore_failed", str(exc))

    def require_reconciled_mode(self):
        if (self.orphan_bag is not None
                or (self.bag is not None and not self.bag.confirmed)
                or (self.recovery_pending and self.pending_bag.exists())):
            raise Refused("previous MCAP recording is awaiting reconciliation")

    def fit_manual_recording(self):
        return shutil.disk_usage(self.root).free >= MANUAL_LIVE_DISK_FLOOR_BYTES

    def manual_mode(self, request, mode):
        self.require_reconciled_mode()
        self.arb.require(request, {"recording", "manual live", "preview"}, preempt={"preview"})
        if mode == "live":
            if not self.fit_manual_recording():
                raise Refused("THETA manual live recording disk floor reached")
            self.start_uvc_recording(request, "manual live")
        else:
            self.change_mode(request, mode)
        return mode

    def start_uvc_recording(self, request, kind):
        if self.bag is not None or self.orphan_bag is not None or self.recovery_pending:
            raise Refused("previous MCAP recording is awaiting reconciliation")
        previous = self.ptp.mode()
        try:
            self.open_live(request)
            return self.start_live_bag(request, "live4k", kind)
        except UvcReleaseError:
            raise
        except Exception:
            if self.bag is None:
                self.restore_live(request, previous)
            raise
        finally:
            if self.bag is not None:
                self.live_previous_mode = previous

    def live_bag_recovered(self, bag):
        self.live_previous_mode = "photo"
        if bag.stop_reason is None:
            try:
                self.open_live(bag.request)
            except (RuntimeError, OSError, ValueError) as exc:
                self.mark_live_failure(bag, str(exc))
                self.queue_live_stop(bag, "live recording stopped after recovery failure")

    def check_live_stream(self, bag):
        if not bag.confirmed:
            return None
        if self.ptp.usb() is None:
            return self.report_usb_loss("THETA camera lost during live recording")
        if not self.live.ready:
            return "THETA UVC stream lost during recording"
        if bag.kind == "manual live":
            started = bag.metadata.data["recorder_start_monotonic"]
            if time.monotonic() - started >= MAX_LEASE_SECONDS:
                self.queue_live_stop(bag, "manual live recording reached its time limit")
            elif not self.fit_manual_recording():
                return "THETA manual live recording disk floor reached"
        return None

    def live_bag_finished(self, bag):
        if self.live_previous_mode is not None:
            previous, self.live_previous_mode = self.live_previous_mode, None
            self.restore_live(bag.request, previous)
        with self.data_lock:
            try:
                bag.metadata.data["theta_health_end"] = self.live_end_health or self.health_snapshot()
                bag.metadata.write()
                self.write_bag_sidecar(bag.metadata.path, bag.metadata.data)
            except OSError as exc:
                self.get_logger().error(f"cannot write final THETA health: {exc}")

    def capture(self, request, message):
        return self.take_still(request, message.profile or "11K")

    def take_still(self, request, profile):
        self.require_reconciled_mode()
        self.arb.require(request, {"recording", "manual live", "preview"}, preempt={"preview"})
        with self.activity():
            self.change_mode(request, "photo")
            image = self.files.file(request.session, "jpg")
            metadata = self.begin(request, image.with_suffix(".jpg.json"), profile)
            try:
                safe_file(image, lambda temp: self.ptp.still(
                    temp, profile, lambda line: self.files.log(request, "mode_change", line)))
            except Exception as exc:
                with self.data_lock:
                    metadata.finish(str(exc))
                raise
            with self.data_lock:
                metadata.finish(file=image.name)
        self.publish_still_preview(image)
        return image.name

    def prepare_preview(self, request):
        self.require_reconciled_mode()
        self.arb.require(request, {"recording", "manual live"})
        previous, was_streaming = self.ptp.mode(), self.live.ready
        try:
            self.open_live(request)
        except UvcReleaseError:
            raise
        except Exception:
            if not was_streaming:
                self.restore_live(request, previous)
            raise

        def restore():
            try:
                if not was_streaming:
                    actual = self.end_live(request, previous)
                else:
                    actual = self.ptp.mode()
                    if actual != previous:
                        self.open_live(request)
                        actual = self.ptp.mode()
            except (RuntimeError, OSError, ValueError) as exc:
                try:
                    actual = self.ptp.read_mode(allow_ptp=not isinstance(exc, UvcReleaseError))
                except (RuntimeError, OSError, ValueError):
                    actual = "unknown (PTP readback failed)"
                raise Refused(f"THETA preview could not restore {previous}; observed {actual}: {exc}") from exc
            if actual != previous:
                raise Refused(f"THETA preview could not restore {previous}; observed {actual}")

        return restore

    def decoded(self, request, _message):
        self.require_reconciled_mode()
        if self.internal_recording is not None:
            raise Refused("decoded frames unavailable during internal recording")
        if self.bag is not None and not self.live.ready:
            raise Refused("decoded frames unavailable while recording stream is unavailable")
        was_streaming = self.live.ready
        previous = None if was_streaming else self.ptp.mode()
        try:
            if not was_streaming:
                self.open_live(request)
            payload, header = self.ptp.wait(self.live.decode_input, 5, "no THETA keyframe")
            return image_message(decode(payload), header)
        finally:
            if previous is not None:
                self.restore_live(request, previous)

    def record_start(self, request, message):
        if request.origin not in {"operator", "mission"}:
            raise Refused("recording can be started only by operator and mission origins")
        if request.origin == "mission" and not request.holder.strip():
            raise Refused("mission recording requires a holder")
        self.arb.require(request, {"recording", "manual live", "preview"}, preempt={"preview"})
        if self.bag is not None or self.orphan_bag is not None or self.recovery_pending:
            raise Refused("previous MCAP recording is awaiting reconciliation")
        profile = message.profile or "5.7K30"
        if profile == "live4k":
            return self.start_uvc_recording(request, "recording")
        if profile != "5.7K30":
            raise Refused("THETA recording profile must be 5.7K30 or live4k")
        return self.start_internal_video(request, profile)

    def start_internal_video(self, request, profile):
        activity = self.activity()
        metadata = None
        attempted_start = False
        try:
            self.change_mode(request, "video")
            if self.ptp.get("other/d808") == "1":
                raise Refused("THETA camera already reports internal recording")
            self.ptp.verify_video_settings(os.environ.get("THETA_VIDEO_PROPERTY"),
                                           os.environ.get("THETA_VIDEO_VALUE"))
            limit = int(self.ptp.get("other/d823"), 10)
            before = set(self.ptp.video_files())
            metadata = self.begin_recording(
                request, profile, transfer="recording", camera_files_before=sorted(before),
                max_recordable_seconds=limit)
            if limit != INTERNAL_CLIP_LIMIT_SECONDS:
                raise Refused(f"THETA clip limit is {limit} s; expected {INTERNAL_CLIP_LIMIT_SECONDS} s")
            attempted_start = True
            self.ptp.video_start()
        except Exception as exc:
            try:
                if attempted_start:
                    try:
                        self.ptp.terminate_video()
                    except (RuntimeError, ValueError, OSError) as stop_error:
                        self.hold_event(request, "cleanup_failed", str(stop_error))
                if metadata is not None:
                    with self.data_lock:
                        metadata.finish(str(exc), start_error=str(exc), transfer="failed")
            finally:
                activity.close()
            raise
        with self.data_lock:
            self.internal_recording = metadata
        self.video_activity, self.video_before = activity, before
        self.video_last_recording = self.capture_clock.sample()
        self.arb.grant(request, "recording")
        return str(metadata.path.parent)

    def check_internal_video(self, connected, observed):
        state = self.cached_status
        if not connected or state["mode"] not in {"video", "unavailable"}:
            error = "THETA camera lost during internal recording"
            if not connected:
                error = self.report_usb_loss(error)
            self.finish_internal_video("camera lost during internal recording", observed, error=error)
            return
        if state["mode"] != "video":
            return
        capture_ended = state["capture_state"] not in {"recording", "unavailable"}
        if state["recording_seconds_left"] == 0 or capture_ended:
            self.finish_internal_video("camera_clip_limit", observed, automatic=True)
        elif state["capture_state"] == "recording":
            self.video_last_recording = observed

    def finish_internal_video(self, reason, observed=None, *, automatic=False, error=None):
        hold = self.arb.holds["recording"]
        metadata, activity = self.internal_recording, self.video_activity
        files = []
        try:
            if error is None:
                files = self.ptp.video_stop_files(self.video_before, terminate=not automatic)
                self.refresh_health("internal_stop")
                if len(files) > 1 and not automatic:
                    error = "more than one new video, so camera file identity is ambiguous"
        except (RuntimeError, ValueError, OSError) as exc:
            error = str(exc)
        try:
            with self.data_lock:
                error = error or metadata.data.get("pose_log_error")
                fields = {
                    "camera_files": files, "camera_file": files[0] if len(files) == 1 else None,
                    "transfer": "failed" if error else "pending", "end_reason": reason,
                    "theta_health_end": self.health_snapshot(),
                }
                if automatic:
                    fields["camera_end_window_ns"] = [
                        self.video_last_recording.wall_ns, observed.wall_ns]
                metadata.finish(error, end_sample=observed, **fields)
        except OSError as exc:
            error = error or str(exc)
            self.get_logger().error(f"cannot finalize internal video metadata: {exc}")
        finally:
            with self.data_lock:
                self.internal_recording = None
            self.video_activity = self.video_before = self.video_last_recording = None
            activity.close()
            self.arb.end("recording", "failure" if error else "stop",
                         f"{reason}: {error}" if error else reason)
        stopped = RecordingStopped(str(metadata.path.parent), error)
        self.last_stop = (hold.request, stopped)
        if self.ptp.usb() is not None:
            try:
                self.change_mode(hold.request, "photo")
            except (RuntimeError, ValueError, OSError) as exc:
                self.hold_event(hold.request, "restore_failed", str(exc))
        return stopped

    def record_stop(self, request, _message):
        if self.internal_recording is None:
            return self.request_live_stop(request)
        if request.origin != "operator":
            self.arb.owned(request, "recording")
        disconnected = None
        if self.ptp.usb() is None:
            disconnected = self.report_usb_loss("THETA camera lost during internal recording")
        return self.finish_internal_video(f"internal recording stopped by {request.origin}",
                                          error=disconnected)

    def transfer(self, request, message):
        if request.origin != "operator" or not message.idle_confirmed:
            raise Refused("operator confirmation of idle is required for transfer")
        self.require_reconciled_mode()
        self.arb.require(request, {"recording", "manual live", "preview"})
        directory = self.files.directory(request.session)
        name = message.metadata_file
        if not re.fullmatch(r"theta_[0-9]+_[a-f0-9]{32}\.json", name):
            raise Refused("name the THETA recording metadata file")
        path = directory / name
        if path.is_symlink():
            raise Refused("metadata path must not be a symlink")
        with self.data_lock:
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
                with self.data_lock:
                    data.update(transfer="failed", transfer_reason=str(exc))
                    write_json(path, data)
                raise
            with self.data_lock:
                data.update(transfer="verified", file=output.name, sha256=checksum,
                            transfer_reason=None)
                write_json(path, data)
                write_json(output.with_suffix(".mp4.json"), data)
        return output.name

    def close_camera(self):
        self.close_live_bag()
        try:
            with self.ptp.io_lock:
                self.stop_live()
        except (RuntimeError, OSError, ValueError) as exc:
            self.get_logger().warning(str(exc))
        if self.internal_recording is not None:
            self.finish_internal_video("camera service interrupted",
                                       error="service interrupted before internal stop")


def main(args=None):
    try:
        with device_lock("theta"):
            spin_camera(ThetaCamera, args)
    except (Refused, PowerSavingRefused) as exc:
        raise SystemExit(str(exc)) from exc
