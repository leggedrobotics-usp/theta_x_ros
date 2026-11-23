"""Serialize camera operations and enforce origin, ownership and lease policy."""

from dataclasses import dataclass, replace
import math
from threading import RLock
import time


PRIORITY = {"preview": 0, "vision": 1, "mission": 2, "operator": 3}
MAX_LEASE_SECONDS = 60
PREVIEW_SECONDS = 30


class Refused(ValueError):
    """The operation could not be granted."""


@dataclass(frozen=True)
class Request:
    action: str
    origin: str = ""
    session: str = ""
    holder: str = ""
    adapter: str = ""

    @classmethod
    def trusted(cls, action, adapter, holder=""):
        return cls(action, "operator", holder=holder, adapter=adapter)


@dataclass
class Hold:
    request: Request
    kind: str
    expiry: float | None = None
    restore: object = None

    @property
    def description(self):
        return f"{self.request.origin} {self.kind}"


class Arbitration:
    """One camera's policy. All stateful device changes run under the same lock."""

    def __init__(self, log, monotonic=time.monotonic):
        self.log = log
        self.monotonic = monotonic
        self.lock = RLock()
        self.holds = {}

    def run(self, request, operation):
        # Refuse callers arriving during a synchronous command. Queuing them
        # could execute a request after the caller's service timeout.
        self.log(request, "request")
        if not self.lock.acquire(blocking=False):
            reason = "camera operation in progress"
            self.log(request, "refusal", reason)
            raise Refused(reason)
        try:
            if request.origin not in PRIORITY:
                raise Refused("origin is missing or invalid")
            self.expire()
            result = operation()
            self.log(request, "success")
            return result
        except Exception as exc:
            self.log(request, "refusal", str(exc))
            raise
        finally:
            self.lock.release()

    def require(self, request, kinds, preempt=()):
        """Check all conflicts before changing any state."""
        conflicts = [hold for kind, hold in self.holds.items() if kind in kinds]
        for hold in conflicts:
            if (hold.kind not in preempt
                    or PRIORITY[request.origin] <= PRIORITY[hold.request.origin]):
                raise Refused(f"camera held by {hold.description}")
        for hold in conflicts:
            self.end(hold.kind, "takeover", f"taken over by {request.origin} {request.action}")

    def grant(self, request, kind, duration=None, restore=None):
        if kind in self.holds:
            raise Refused(f"camera held by {self.holds[kind].description}")
        if duration is not None and (
            not request.holder or not math.isfinite(duration)
            or not 0 < duration <= MAX_LEASE_SECONDS
        ):
            raise Refused("lease needs a holder and a duration within 60 seconds")
        if kind == "preview":
            request = replace(request, origin="preview")
        expiry = None if duration is None else self.monotonic() + duration
        self.holds[kind] = Hold(request, kind, expiry, restore)
        self.log(request, "grant", f"{kind} granted")
        return expiry

    def renew(self, request, kind, duration):
        hold = self.owned(request, kind)
        if (hold.expiry is None or not math.isfinite(duration)
                or not 0 < duration <= MAX_LEASE_SECONDS):
            raise Refused("lease duration must be within 60 seconds")
        hold.expiry = self.monotonic() + duration
        self.log(request, "renewal", f"{kind} renewed")
        return hold.expiry

    def owned(self, request, kind):
        hold = self.holds.get(kind)
        if hold is None:
            raise Refused(f"no active {kind}")
        if kind == "recording" and request.origin == "operator":
            return hold
        if kind == "preview":
            matches = request.holder and request.holder == hold.request.holder
        else:
            matches = (request.origin, request.session, request.holder) == (
                hold.request.origin, hold.request.session, hold.request.holder
            )
        if not matches:
            raise Refused(f"only the holder may renew or stop {hold.description}")
        return hold

    def stop(self, request, kind):
        self.owned(request, kind)
        self.end(kind, "stop", f"{kind} stopped by holder")

    def end(self, kind, outcome, reason):
        hold = self.holds.pop(kind)
        self.log(hold.request, outcome, reason)
        if hold.restore is not None:
            try:
                hold.restore()
            except Exception as exc:
                self.log(hold.request, "restore_failed", str(exc))
                raise

    def expire(self):
        with self.lock:
            now = self.monotonic()
            for kind, hold in tuple(self.holds.items()):
                if hold.expiry is not None and now >= hold.expiry:
                    self.end(kind, "expiry", f"{kind} lease expired")
