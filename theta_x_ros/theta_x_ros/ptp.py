"""THETA X PTP operations and USB re-enumeration."""

from dataclasses import dataclass
import hashlib
from pathlib import Path
import re
import subprocess
import struct
import time


MODE = {"photo": 1, "video": 32770, "live": 32773}
CAPTURE = {0: "standby", 1: "recording", 2: "self-timer", 3: "bracket", 4: "saving video"}


@dataclass(frozen=True)
class UsbDevice:
    product: str
    bus: int
    device: int
    speed: float

    @property
    def port(self):
        return f"usb:{self.bus:03d},{self.device:03d}"


def theta_usb(sysfs=Path("/sys/bus/usb/devices")):
    devices = []
    for entry in sysfs.iterdir():
        try:
            if (entry / "idVendor").read_text().strip() != "05ca":
                continue
            product = (entry / "idProduct").read_text().strip()
            if product in {"0373", "2717"}:
                devices.append(UsbDevice(
                    product, int((entry / "busnum").read_text()), int((entry / "devnum").read_text()),
                    float((entry / "speed").read_text())))
        except (FileNotFoundError, NotADirectoryError):
            continue
    if len(devices) > 1:
        raise RuntimeError("multiple THETA X USB devices found")
    return devices[0] if devices else None


def jpeg_size(path):
    sof_markers = {0xC0, 0xC1, 0xC2, 0xC3, 0xC5, 0xC6, 0xC7, 0xC9, 0xCA,
                   0xCB, 0xCD, 0xCE, 0xCF}
    with path.open("rb") as stream:
        if stream.read(2) != bytes((255, 216)):
            raise RuntimeError("camera file is not JPEG")
        stream.seek(-2, 2)
        if stream.read(2) != bytes((255, 217)):
            raise RuntimeError("camera JPEG is incomplete")
        stream.seek(2)
        while stream.read(1) == bytes((255,)):
            marker = stream.read(1)
            while marker == bytes((255,)):
                marker = stream.read(1)
            if not marker or marker[0] in (0xD9, 0xDA):
                break
            length = stream.read(2)
            if len(length) != 2 or int.from_bytes(length, "big") < 2:
                break
            if marker[0] in sof_markers:
                data = stream.read(5)
                if len(data) == 5:
                    height, width = struct.unpack(">HH", data[1:])
                    return f"{width}x{height}"
                break
            stream.seek(int.from_bytes(length, "big") - 2, 1)
    raise RuntimeError("camera JPEG has no complete frame header")


def digest(path):
    with path.open("rb") as stream:
        digest = hashlib.sha256()
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
        return digest.hexdigest()


class Ptp:
    def __init__(self, usb=theta_usb, run=subprocess.run, monotonic=time.monotonic,
                 sleep=time.sleep, still_timeout=10, transfer_timeout=1800):
        self.usb, self.run, self.monotonic, self.sleep = usb, run, monotonic, sleep
        self.still_timeout = still_timeout
        self.transfer_timeout = transfer_timeout

    def execute(self, *args, timeout=5, allow_disconnect=False):
        device = self.usb()
        if device is None:
            raise RuntimeError("THETA X USB device not found")
        try:
            result = self.run(["gphoto2", "--port", device.port, *args],
                              capture_output=True, text=True, timeout=timeout, check=False)
        except subprocess.TimeoutExpired as exc:
            raise RuntimeError(f"THETA gphoto2 {args[0]} timed out") from exc
        if result.returncode and (not allow_disconnect or self.usb() == device):
            raise RuntimeError(f"THETA gphoto2 {args[0]}: {result.stderr.strip()}")
        return result.stdout

    def get(self, path):
        text = self.execute("--get-config", "/main/" + path)
        for line in text.splitlines():
            if line.startswith("Current: "):
                return line.removeprefix("Current: ").strip()
        raise RuntimeError(f"gphoto2 returned no current value for {path}")

    def set(self, path, value, **kwargs):
        self.execute("--set-config", f"/main/{path}={value}", **kwargs)

    def wait(self, predicate, seconds, message):
        deadline = self.monotonic() + seconds
        while True:
            try:
                result = predicate()
            except RuntimeError:
                result = None
            if result:
                return result
            if self.monotonic() >= deadline:
                raise RuntimeError(message)
            self.sleep(0.5)

    def product_is(self, product):
        device = self.usb()
        return device is not None and device.product == product

    def mode(self):
        if self.product_is("2717"):
            return "live"
        if not self.product_is("0373"):
            raise RuntimeError("THETA X USB device not found")
        mode = int(self.get("other/5013"), 10)
        return next((name for name, value in MODE.items() if mode == value),
                    "asleep" if mode == 0 else f"unknown ({mode})")

    def wake(self, log):
        for path, value in (("other/d80e", 0), ("other/d837", 1)):
            try:
                self.set(path, value)
            except RuntimeError as exc:
                log(str(exc))
        self.wait(lambda: self.mode() not in {"asleep"},
                  5, "THETA did not wake")

    def change(self, target, log):
        current = self.mode()
        log(f"observed mode {current}; requested {target}")
        if current == target:
            return current
        if current == "asleep":
            self.wake(log)
        if current != "live" and int(self.get("other/d808"), 10) == 1:
            raise RuntimeError("camera reports internal recording")
        self.set("other/5013", MODE[target], allow_disconnect="live" in {current, target})
        if current == "live":
            self.wait(lambda: self.product_is("0373"), 10, "THETA did not return to PTP")
            self.sleep(1)
        actual = self.wait(lambda: target if self.mode() == target else None,
                           10, f"THETA did not reach {target} mode")
        log(f"read back mode {actual}")
        return actual

    def status(self):
        mode = self.mode()

        def integer(path):
            try:
                return int(self.get(path).rstrip("%"), 10)
            except (RuntimeError, ValueError):
                return -1

        state = integer("other/d808") if mode != "live" else -1
        return {
            "mode": mode, "capture_state": CAPTURE.get(state, "unavailable"),
            "recording_seconds_left": integer("other/d80a") if mode == "video" else -1,
            "battery_percent": integer("status/batterylevel") if mode != "live" else -1,
        }

    def still(self, path, profile, log):
        self.wake(log)
        if profile != "11K" and not re.fullmatch(r"[0-9]+x[0-9]+", profile):
            raise RuntimeError("still profile must be 11K or WIDTHxHEIGHT")
        resolution = "11008x5504" if profile == "11K" else profile
        # The standard ImageSize property on the PTP shooting screen is 0x5003.
        prop = "imgsettings/imagesize"
        try:
            current = self.get(prop)
        except RuntimeError:
            prop = "other/5003"
            current = self.get(prop)
        if current != resolution:
            self.set(prop, resolution)
            if self.get(prop) != resolution:
                raise RuntimeError(f"THETA did not select {resolution}")
        self.execute("--capture-image-and-download", "--keep", "--filename", str(path),
                     timeout=self.still_timeout)
        if jpeg_size(path) != resolution:
            raise RuntimeError(f"THETA JPEG does not match requested size {resolution}")

    def video_files(self):
        folder = ""
        entries = {}
        for line in self.execute("--list-files", timeout=10).splitlines():
            match = re.search(r"in folder '([^']+)'", line)
            if match:
                folder = match[1]
            match = re.match(r"#(\d+)\s+(\S+\.MP4)(?:\s|$)", line, re.I)
            if match and folder:
                index, name = match.groups()
                entries[(folder, name)] = {"folder": folder, "name": name, "index": int(index)}
        return entries

    def verify_video_settings(self, property_path, property_value):
        if not property_path or not property_value:
            raise RuntimeError("configure the camera's gphoto2 5.7K30 video setting")
        if self.get(property_path) != property_value:
            self.set(property_path, property_value)
        if self.get(property_path) != property_value:
            raise RuntimeError("THETA did not read back the 5.7K30 setting")
        if int(self.get("other/d80a"), 10) <= 0:
            raise RuntimeError("no internal recording time remains")

    def video_start(self):
        self.execute("--set-config", "opcode=0x101C,0x0,0x0")
        self.wait(lambda: self.get("other/d808") == "1", 5,
                  "THETA did not confirm internal recording")

    def video_stop(self, before):
        if self.get("other/d808") == "1":
            self.execute("--set-config", "opcode=0x1018,0xFFFFFFFF")

        def new_file():
            current = self.video_files()
            added = current.keys() - before
            if len(added) == 1:
                return current[added.pop()]
            if len(added) > 1:
                raise ValueError("more than one new video, so camera file identity is ambiguous")
            return None

        # The THETA can keep reporting d808=4 after the file has closed.
        return self.wait(new_file, 60, "THETA did not list a new internal video file")

    def transfer(self, file, path):
        identity = (file["folder"], file["name"])
        current = self.video_files().get(identity)
        if current is None:
            raise RuntimeError("recorded file is missing from the camera")
        verification = path.with_suffix(".verify")
        try:
            for destination in (path, verification):
                self.execute("--folder", current["folder"], "--get-file", str(current["index"]),
                             "--filename", str(destination), timeout=self.transfer_timeout)
            first, second = digest(path), digest(verification)
            if path.stat().st_size == 0 or first != second:
                raise RuntimeError("internal-video readback mismatch")
            return first
        finally:
            verification.unlink(missing_ok=True)
