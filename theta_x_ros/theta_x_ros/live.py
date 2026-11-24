"""Read native per-UVC-frame H.264 from the managed THETA helper."""

import re
import struct
import subprocess
from threading import Condition, Thread
import time

from .ptp import UvcReleaseError


STOP_TIMEOUT = 3
MAX_FRAME_BYTES = 16 * 1024 * 1024
START_CODE = re.compile(b"\x00\x00(?:\x00)?\x01")


def frames(stream):
    while prefix := stream.read(4):
        if len(prefix) != 4:
            raise RuntimeError("truncated THETA frame prefix")
        size, = struct.unpack("<I", prefix)
        if not 0 < size <= MAX_FRAME_BYTES:
            raise RuntimeError("invalid THETA frame size")
        body = stream.read(size)
        if len(body) != size:
            raise RuntimeError("truncated THETA frame")
        yield body


class GstH264:
    """Move UVC access units through GStreamer without parsing or decoding."""

    def __enter__(self):
        import gi

        gi.require_version("Gst", "1.0")
        from gi.repository import Gst

        self.Gst = Gst
        Gst.init(None)
        self.pipeline = Gst.parse_launch(
            'appsrc name=source is-live=true format=time do-timestamp=true '
            'caps="video/x-h264,stream-format=byte-stream,alignment=au" '
            '! appsink name=sink sync=false async=false max-buffers=1')
        self.source = self.pipeline.get_by_name("source")
        self.sink = self.pipeline.get_by_name("sink")
        state = self.pipeline.set_state(Gst.State.PLAYING)
        if state == Gst.StateChangeReturn.FAILURE:
            self.pipeline.set_state(Gst.State.NULL)
            raise RuntimeError("THETA GStreamer passthrough did not start")
        return self

    def frame(self, payload):
        gst = self.Gst
        if self.source.emit("push-buffer", gst.Buffer.new_wrapped(payload)) != gst.FlowReturn.OK:
            raise RuntimeError("THETA GStreamer source refused H.264 data")
        sample = self.sink.emit("try-pull-sample", gst.SECOND)
        if sample is None:
            raise RuntimeError("THETA GStreamer sink timed out")
        buffer = sample.get_buffer()
        return buffer.extract_dup(0, buffer.get_size())

    def __exit__(self, *_):
        self.pipeline.set_state(self.Gst.State.NULL)


class Live:
    def __init__(self, publish, log, popen=subprocess.Popen, pipeline=GstH264):
        self.publish, self.log, self.popen = publish, log, popen
        self.pipeline = pipeline
        self.condition = Condition()
        self.process = self.thread = None
        self.last = 0.0
        self.parameter_sets = {}
        self.keyframe = None
        self.failure = None

    @property
    def opened(self):
        return self.process is not None

    @property
    def active(self):
        return self.process is not None and self.process.poll() is None

    @property
    def ready(self):
        return self.active and self.failure is None and time.monotonic() - self.last < 2

    def start(self):
        if self.process is not None:
            raise RuntimeError("THETA capture helper already started")
        self.last, self.failure = 0.0, None
        self.process = self.popen(["theta_dump", "-", "0", "uhd", "--framed"],
                                  stdout=subprocess.PIPE, close_fds=True)
        self.thread = Thread(target=self.pump, args=(self.process,))
        self.thread.start()
        with self.condition:
            ready = self.condition.wait_for(lambda: self.last or self.failure, timeout=5)
        if not ready or self.failure:
            error = self.failure or "no live H.264 frame received"
            self.stop()
            raise RuntimeError(error)

    def pump(self, process):
        try:
            with self.pipeline() as pipeline:
                for native in frames(process.stdout):
                    payload = pipeline.frame(native)
                    header = self.publish(payload)
                    self.remember(payload, header)
        except Exception as exc:
            self.log(str(exc))
        finally:
            with self.condition:
                self.failure = "THETA UVC read ended"
                self.condition.notify_all()

    def remember(self, payload, header):
        delimiters = list(START_CODE.finditer(payload))
        nal_types = set()
        with self.condition:
            for i, marker in enumerate(delimiters):
                if marker.end() >= len(payload):
                    continue
                code = payload[marker.end()] & 31
                nal_types.add(code)
                if code in (7, 8):
                    end = delimiters[i + 1].start() if i + 1 < len(delimiters) else len(payload)
                    self.parameter_sets[code] = payload[marker.start():end]
            if 5 in nal_types:
                parameters = b"".join(self.parameter_sets.get(code, b"") for code in (7, 8))
                self.keyframe = parameters + payload, header
            self.last = time.monotonic()
            self.condition.notify_all()

    def decode_input(self):
        with self.condition:
            if self.keyframe is None or not self.ready:
                raise RuntimeError("no decodable live THETA key frame")
            return self.keyframe

    def stop(self):
        process = self.process
        if process is None:
            return
        if self.active:
            process.terminate()
            try:
                process.wait(timeout=STOP_TIMEOUT)
            except subprocess.TimeoutExpired as exc:
                raise UvcReleaseError("THETA UVC helper did not exit; mode change refused") from exc
        self.thread.join(timeout=STOP_TIMEOUT)
        if self.thread.is_alive():
            raise UvcReleaseError("THETA UVC frame reader did not exit; mode change refused")
        process.stdout.close()
        self.process = self.thread = None
        with self.condition:
            self.keyframe = None
            self.parameter_sets.clear()
