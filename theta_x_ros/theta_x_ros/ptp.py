"""THETA X PTP operations and USB re-enumeration."""

from dataclasses import dataclass, field
import errno
import hashlib
import math
from pathlib import Path
import re
import subprocess
import struct
from threading import RLock
import time


MODE = {"photo": 1, "video": 32770, "live": 32773}
CAPTURE = {0: "standby", 1: "recording", 2: "self-timer", 3: "bracket", 4: "saving video"}
# Ricoh's USB API specifies 0 for OFF, while the THETA Web API uses 65535.
# https://docs-theta-api.ricoh360.com/usb-api/property/sleep_delay.html
# https://github.com/ricohapi/theta-api-specs/blob/main/theta-web-api-v2.1/options/sleep_delay.md
SLEEP_OFF = frozenset({0, 65535})


# THETA X tables in Ricoh's USB API, property/error_info.md and battery_status.md.
ERROR_FLAGS = {
    0x00000001: "insufficient_memory",
    0x00000004: "excessive_file_number",
    0x00000008: "clock_not_set",
    0x00000010: "electronic_compass_error",
    0x00000020: "unsupported_media_type",
    0x00000040: "unsupported_file_system",
    0x00000100: "media_not_ready",
    0x00000200: "insufficient_battery",
    0x00000400: "invalid_file",
    0x00000800: "plugin_boot_error",
    0x00001000: "in_progress_or_cannot_record",
    0x00002000: "cannot_record_due_to_low_battery",
    0x00100000: "board_temperature_warning",
    0x00200000: "battery_temperature_error",
    0x00400000: "shooting_hardware_failure",
    0x00800000: "software_error",
    0x08000000: "internal_memory_access_error",
    0x20000000: "miscellaneous_error",
    0x40000000: "charging_error",
    0x80000000: "board_temperature_error",
}
POWER_OFF_BITS = (0x00200000, 0x40000000, 0x80000000)
# Ricoh's "shootable state" column: the camera powers off, cannot shoot, or can still shoot.
ERROR_TIERS = {
    "power_off_flags": POWER_OFF_BITS,
    "not_shootable_flags": (0x00000001, 0x00000004, 0x00001000, 0x00002000, 0x00400000,
                            0x00800000, 0x08000000, 0x20000000),
    "warning_flags": (0x00000008, 0x00000010, 0x00000020, 0x00000040, 0x00000100,
                      0x00000200, 0x00000400, 0x00000800, 0x00100000),
}
# 0x5002 FunctionalMode: 0 when shooting over USB is allowed, 0x8001 when it is not.
USB_SHOOTING_ALLOWED = 0
# Seconds between GetStorageIDs/GetStorageInfo reads (gphoto2 --storage-info).
STORAGE_PERIOD_S = 10.0
STORAGE_MEDIA = {0x0001: "sd", 0x0002: "internal"}
STORAGE_UNAVAILABLE = {
    "storage": "unavailable", "storage_usable": False, "storage_total_bytes": -1,
    "storage_free_bytes": -1, "remaining_shots": -1, "storage_stamp_ns": 0,
}
CHARGING_STATUS = {0: "not charging", 1: "charging", 2: "fully charged"}
HEALTH_PATHS = ("status/batterylevel", "other/d006", "other/d80c")


def parse_integer(value):
    value = value.rstrip("%")
    return int(value, 16 if value.lower().startswith("0x") else 10)


def health_values(percent=-1, error=-1, charging=-1):
    flags = [flag for mask, flag in ERROR_FLAGS.items() if error >= 0 and error & mask]
    battery_status = "unavailable" if charging == -1 else CHARGING_STATUS.get(charging, "unknown")
    raised = {bit for bit in ERROR_FLAGS if error >= 0 and error & bit}
    tiers = {key: [ERROR_FLAGS[bit] for bit in ERROR_FLAGS if bit in raised and bit in bits]
             for key, bits in ERROR_TIERS.items()}
    return {
        "battery_percent": percent, "error_info": error, "battery_status_code": charging,
        "battery_status": battery_status, "error_flags": flags,
        "board_temperature_warning": "board_temperature_warning" in flags, **tiers,
    }


def parse_storage_info(text):
    """Pick the camera's storage from `gphoto2 --storage-info` (PTP 0x1004 and 0x1005).

    The storage ID in `basedir=/store_XXXXYYYY` holds the medium (XXXX: 1 SD card, 2 internal
    memory) and whether it can be used (YYYY: 1 usable, 0 not). The first usable storage wins.
    """
    found = []
    for block in re.split(r"^\[Storage \d+\]\s*$", text, flags=re.M)[1:]:
        fields = dict(line.split("=", 1) for line in block.splitlines() if "=" in line)
        match = re.fullmatch(r"/store_([0-9A-Fa-f]{8})", fields.get("basedir", "").strip())
        if not match:
            continue
        ident = int(match[1], 16)
        try:
            total = int(fields["totalcapacity"].split()[0]) * 1024
            free = int(fields["free"].split()[0]) * 1024
            shots = int(fields["freeimages"].strip())
        except (KeyError, IndexError, ValueError):
            total = free = shots = -1
        found.append({
            "storage": STORAGE_MEDIA.get(ident >> 16, "unknown"),
            "storage_usable": bool(ident & 0xFFFF), "storage_total_bytes": total,
            "storage_free_bytes": free, "remaining_shots": shots,
        })
    if not found:
        return None
    return next((entry for entry in found if entry["storage_usable"]), found[0])


def power_off_flags(error):
    return [ERROR_FLAGS[mask] for mask in POWER_OFF_BITS if error >= 0 and error & mask]


class UvcReleaseError(RuntimeError):
    """An unsafe UVC-to-PTP hand-off, including loss of its USB identity."""


class PowerSavingRefused(RuntimeError):
    def __init__(self, settings):
        self.settings = settings
        sleep_delay = settings["sleep_delay_seconds"]
        super().__init__(
            f"THETA SleepDelay (0xD803) read back {sleep_delay}, expected OFF (0 or 65535)")


@dataclass(frozen=True)
class UsbDevice:
    product: str
    bus: int
    device: int
    speed: float
    sysfs_path: Path | None = field(default=None, compare=False)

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
                    float((entry / "speed").read_text()), entry))
        except OSError as exc:
            # A sysfs attribute can disappear while USB is re-enumerating.
            if exc.errno not in {errno.ENOENT, errno.ENOTDIR, errno.ENODEV}:
                raise
    if len(devices) > 1:
        raise RuntimeError("multiple THETA X USB devices found")
    return devices[0] if devices else None


def live_interface_released(device):
    """Read the live USB interface without opening or sending anything to the camera."""
    path = device.sysfs_path
    if path is None:
        return False
    interfaces = list(path.glob(f"{path.name}:*.3"))
    if len(interfaces) != 1:
        return False
    interface, = interfaces
    try:
        alternate = int((interface / "bAlternateSetting").read_text())
    except FileNotFoundError:
        return False
    try:
        driver = (interface / "driver").readlink().name
    except FileNotFoundError:
        driver = ""
    # The kernel represents a userspace claim as an usbfs driver binding.
    # uvcvideo may rebind on close; its idle altsetting is safe for PTP.
    # Linux drivers/usb/core/devio.c, claimintf() and releaseintf().
    return alternate == 0 and driver in {"", "uvcvideo"}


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
                 sleep=time.sleep, still_timeout=35, transfer_timeout=1800,
                 interface_released=live_interface_released):
        self.usb, self.run, self.monotonic, self.sleep = usb, run, monotonic, sleep
        self.still_timeout = still_timeout
        self.transfer_timeout = transfer_timeout
        self.io_lock = RLock()
        self.stream_active = lambda: False
        self.interface_released = interface_released
        self.report_power_settings = None
        self.power_device = None
        self.power_settings = {}
        self.storage = dict(STORAGE_UNAVAILABLE)
        self.storage_read_at = -math.inf
        self.functional_mode = -1

    def execute(self, *args, timeout=5, allow_disconnect=False):
        with self.io_lock:
            if self.stream_active():
                raise UvcReleaseError("THETA UVC helper is active; PTP command refused")
            device = self.usb()
            if device is None:
                raise RuntimeError("THETA X USB device not found")
            if device.product == "2717" and not self.interface_released(device):
                raise UvcReleaseError("THETA live USB interface 3 is not released; PTP command refused")
            if self.usb() != device:
                raise UvcReleaseError("THETA USB device changed before PTP command")
            try:
                # gphoto2 may recreate a staging file when overwriting it.
                result = self.run(["gphoto2", "--port", device.port, *args],
                                  capture_output=True, text=True, timeout=timeout, check=False,
                                  umask=0o027)
            except subprocess.TimeoutExpired as exc:
                raise RuntimeError(f"THETA gphoto2 {args[0]} timed out") from exc
            if result.returncode and (not allow_disconnect or self.usb() == device):
                raise RuntimeError(f"THETA gphoto2 {args[0]}: {result.stderr.strip()}")
            return result.stdout

    @staticmethod
    def current_values(text):
        return [line.removeprefix("Current: ").strip()
                for line in text.splitlines() if line.startswith("Current: ")]

    def get(self, path):
        values = self.current_values(self.execute("--get-config", "/main/" + path))
        if values:
            return values[0]
        raise RuntimeError(f"gphoto2 returned no current value for {path}")

    def integer(self, path):
        try:
            return parse_integer(self.get(path))
        except UvcReleaseError:
            raise
        except (RuntimeError, ValueError):
            return -1

    def health(self):
        args = [part for path in HEALTH_PATHS for part in ("--get-config", "/main/" + path)]
        try:
            percent, error, charging = map(parse_integer, self.current_values(self.execute(*args)))
        except UvcReleaseError:
            raise
        except (RuntimeError, ValueError):
            # Keep the available readings if firmware does not expose one property.
            percent, error, charging = (self.integer(path) for path in HEALTH_PATHS)
        return health_values(percent, error, charging)

    def integers(self, paths):
        """Read several integer properties in one gphoto2 call, -1 for any it cannot read."""
        args = [part for path in paths for part in ("--get-config", "/main/" + path)]
        try:
            values = list(map(parse_integer, self.current_values(self.execute(*args))))
            if len(values) != len(paths):
                raise ValueError("missing property values")
        except UvcReleaseError:
            raise
        except (RuntimeError, ValueError):
            values = [self.integer(path) for path in paths]
        return dict(zip(paths, values))

    def storage_info(self):
        try:
            text = self.execute("--storage-info")
        except UvcReleaseError:
            raise
        except RuntimeError:
            return dict(STORAGE_UNAVAILABLE)
        storage = parse_storage_info(text)
        if storage is None:
            return dict(STORAGE_UNAVAILABLE)
        return {**storage, "storage_stamp_ns": time.time_ns()}

    def usb_status(self, mode):
        """USB shooting permission, video times in video mode, and storage at most every 10 s."""
        video = mode == "video"
        paths = ["other/5002", *(("other/d809", "other/d80d") if video else ())]
        values = self.integers(paths)
        self.functional_mode = values["other/5002"]
        if self.monotonic() - self.storage_read_at >= STORAGE_PERIOD_S:
            self.storage = self.storage_info()
            self.storage_read_at = self.monotonic()
        return {
            "functional_mode": self.functional_mode,
            "usb_shooting_allowed": self.functional_mode == USB_SHOOTING_ALLOWED,
            "recording_elapsed_seconds": values.get("other/d809", -1),
            "remaining_video_seconds": values.get("other/d80d", -1),
            **self.storage,
        }

    def unread_usb_status(self):
        """The last values while the UVC stream runs, when no PTP command may be sent."""
        return {
            "functional_mode": self.functional_mode,
            "usb_shooting_allowed": self.functional_mode == USB_SHOOTING_ALLOWED,
            "recording_elapsed_seconds": -1, "remaining_video_seconds": -1, **self.storage,
        }

    def set(self, path, value, **kwargs):
        self.execute("--set-config", f"/main/{path}={value}", **kwargs)

    def wait(self, predicate, seconds, message):
        deadline = self.monotonic() + seconds
        while True:
            try:
                result = predicate()
            except (PowerSavingRefused, UvcReleaseError):
                raise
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

    def check_power_saving(self):
        """Apply and verify the sleep policy once per USB enumeration."""
        device = self.usb()
        if device is None:
            self.power_device = None
            self.power_settings = {}
            raise RuntimeError("THETA X USB device not found")
        if device != self.power_device:
            self.configure_power_saving(device)
        if self.power_settings["sleep_delay_seconds"] not in SLEEP_OFF:
            raise PowerSavingRefused(self.power_settings)
        return device

    def configure_power_saving(self, device):
        self.power_device = None
        self.power_settings = {}
        # A new USB enumeration may be another card or camera state: read storage again.
        self.storage_read_at = -math.inf
        try:
            self.set("other/d803", 0)
            settings = {
                "sleep_delay_seconds": int(self.get("other/d803"), 10),
                "auto_power_off_delay_seconds": int(self.get("other/d81b"), 10),
            }
        except UvcReleaseError:
            raise
        except (OSError, RuntimeError, ValueError) as exc:
            raise RuntimeError(f"THETA power-saving check failed: {exc}") from exc
        if self.usb() != device:
            raise RuntimeError("THETA re-enumerated during the power-saving check")
        if self.report_power_settings is not None:
            self.report_power_settings(device, settings)
        self.power_settings = settings
        self.power_device = device

    def mode(self):
        device = self.usb()
        if device is not None and device.product == "2717" and self.stream_active():
            return "live"  # The USB ID is available without sending PTP.
        device = self.check_power_saving()
        return self.read_mode(device)

    def read_mode(self, device=None, *, allow_ptp=True):
        """Observe the mode without applying settings to a new USB enumeration."""
        device = self.usb() if device is None else device
        if device is None:
            return "unavailable (USB absent)"
        if device.product == "2717":
            return "live"
        if not allow_ptp:
            return f"unknown (USB 05ca:{device.product})"
        mode = int(self.get("other/5013"), 10)
        return next((name for name, value in MODE.items() if mode == value),
                    "asleep" if mode == 0 else f"unknown ({mode})")

    def wake(self, log):
        for path, value in (("other/d80e", 0), ("other/d837", 1)):
            try:
                self.set(path, value)
            except UvcReleaseError:
                raise
            except RuntimeError as exc:
                log(str(exc))
        self.wait(lambda: self.get("other/5013") not in {"", "0"},
                  5, "THETA did not wake")

    def wait_for_live_interface(self, device):
        if device is None or device.product != "2717":
            return
        if self.stream_active():
            raise UvcReleaseError("THETA UVC helper is active; mode change refused")
        deadline = self.monotonic() + 3
        while self.usb() == device:
            if self.interface_released(device) and self.usb() == device:
                return
            if self.monotonic() >= deadline:
                raise UvcReleaseError("THETA USB interface 3 did not release; mode change refused")
            self.sleep(0.5)
        raise UvcReleaseError("THETA USB device changed while waiting for interface 3 to release")

    def change(self, target, log):
        self.wait_for_live_interface(self.usb())
        current = self.mode()
        log(f"observed mode {current}; requested {target}")
        if current != target:
            leaving_uvc = self.product_is("2717")
            if leaving_uvc:
                self.wake(log)
                ptp_mode = self.get("other/5013")
                log(f"live USB PTP mode read back {ptp_mode}")
                if ptp_mode == "1" and self.product_is("2717"):
                    raise RuntimeError(
                        "THETA is still USB live but reports photo mode; restart the camera")
            elif current == "asleep":
                self.wake(log)
            if current != "live" and int(self.get("other/d808"), 10) == 1:
                raise RuntimeError("camera reports internal recording")
            self.set("other/5013", MODE[target], allow_disconnect="live" in {current, target})
            if leaving_uvc:
                self.wait(lambda: self.product_is("0373"), 10, "THETA did not return to PTP")
                self.wait(self.check_power_saving, 5, "THETA PTP did not become ready")
                self.wake(log)
        # The PTP mode property can change before the UVC device appears.
        product = "2717" if target == "live" else "0373"
        actual = self.wait(lambda: target if self.product_is(product) and self.mode() == target else None,
                           10, f"THETA did not reach {target} mode (expected USB 05ca:{product})")
        log(f"read back mode {actual}")
        return actual

    def status(self):
        mode = self.mode()
        state = self.integer("other/d808") if mode != "live" else -1
        streaming = self.stream_active()
        health = {} if streaming else self.health()
        usb = self.unread_usb_status() if streaming else self.usb_status(mode)
        return {
            "mode": mode, "capture_state": CAPTURE.get(state, "unavailable"),
            "recording_seconds_left": self.integer("other/d80a") if mode == "video" else -1,
            **health, **usb, **self.power_settings,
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
                     "--force-overwrite", timeout=self.still_timeout)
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

    def terminate_video(self):
        if self.get("other/d808") == "1":
            self.execute("--set-config", "opcode=0x1018,0xFFFFFFFF")

    def video_stop_files(self, before, *, terminate=True):
        if terminate:
            self.terminate_video()

        def new_files():
            current = self.video_files()
            return [current[key] for key in sorted(current.keys() - before)]

        # The THETA can keep reporting d808=4 after the file has closed.
        return self.wait(new_files, 60, "THETA did not list new internal video files")

    def transfer(self, file, path):
        identity = (file["folder"], file["name"])
        current = self.video_files().get(identity)
        if current is None:
            raise RuntimeError("recorded file is missing from the camera")
        verification = path.with_suffix(".verify")
        try:
            for destination in (path, verification):
                self.execute("--folder", current["folder"], "--get-file", str(current["index"]),
                             "--filename", str(destination), "--force-overwrite",
                             timeout=self.transfer_timeout)
            first, second = digest(path), digest(verification)
            if path.stat().st_size == 0 or first != second:
                raise RuntimeError("internal-video readback mismatch")
            return first
        finally:
            verification.unlink(missing_ok=True)
