"""Pure helpers for the Orin diagnostic node (no ROS or Jetson dependencies)."""
from collections import deque
from dataclasses import dataclass
from math import isfinite
from threading import Lock
from time import monotonic

OK, WARN, ERROR = 0, 1, 2


def number(value, lower=0.0, upper=None):
    if isinstance(value, bool):
        return None
    try:
        value = float(value)
    except (TypeError, ValueError, OverflowError):
        return None
    return value if isfinite(value) and value >= lower and (
        upper is None or value <= upper) else None


def high_level(value, warning, error):
    if value is None:
        return WARN
    return ERROR if value >= error else WARN if value >= warning else OK


def first(values):
    return values[0] if isinstance(values, (list, tuple)) and values else None


def fan_feedback(stats, fans):
    fan = fans.get("pwmfan", {})
    if not isinstance(fan, dict):
        fan = {}
    pwm = number(first(fan.get("speed")), upper=100)
    if pwm is None:
        pwm = number(stats.get("Fan pwmfan0"), upper=100)
    rpm = number(first(fan.get("rpm")))
    return pwm, rpm, fan.get("profile", "n/a"), fan.get("control", "n/a")


class FanMonitor:
    """A zero PWM is an intentional stop; positive PWM needs tach feedback."""
    def __init__(self, delay=5.0):
        self.delay = delay
        self.zero_since = None

    def evaluate(self, pwm, rpm, now):
        if pwm is None or rpm is None:
            self.zero_since = None
            return WARN, "Fan feedback unavailable"
        if pwm == 0 or rpm > 0:
            self.zero_since = None
            return OK, "Fan idle" if pwm == 0 else "Fan running"
        if self.zero_since is None:
            self.zero_since = now
        if now - self.zero_since >= self.delay:
            return ERROR, "Fan commanded but not rotating"
        return WARN, "Waiting for fan rotation"


class History:
    def __init__(self, window=60.0):
        self.window = window
        self.values = deque()

    def update(self, value, now):
        self.expire(now)
        if value is not None:
            self.values.append((now, value))
        return self.average()

    def expire(self, now):
        while self.values and now - self.values[0][0] > self.window:
            self.values.popleft()

    def average(self):
        return (sum(v for _, v in self.values) / len(self.values)
                if self.values else None)


@dataclass(frozen=True)
class Snapshot:
    stamp: float
    stats: dict
    fan: dict
    power: dict
    temperature: dict


class SnapshotCache:
    def __init__(self, now=monotonic):
        self.now = now
        self.started = now()
        self.lock = Lock()
        self.latest = None
        self.error = ""

    def put(self, snapshot):
        with self.lock:
            self.latest = snapshot
            self.error = ""

    def fail(self, error):
        with self.lock:
            self.error = str(error)

    def get(self, warn_after, error_after):
        with self.lock:
            snapshot, error = self.latest, self.error
        age = max(0.0, self.now() - (snapshot.stamp if snapshot else self.started))
        if age >= error_after:
            return None, age, ERROR, error or "Jtop data expired"
        if snapshot is None or age >= warn_after or error:
            return None, age, WARN, error or "Waiting for fresh jtop data"
        return snapshot, age, OK, ""


def validate_thresholds(pairs, warn_after, error_after, fan_delay):
    for name, warning, error in pairs:
        if number(warning) is None or number(error) is None or warning >= error:
            raise ValueError(f"Invalid {name} thresholds: require 0 <= warning < error")
        if name in ("ram", "cpu", "gpu", "storage") and error > 100:
            raise ValueError(f"Invalid {name} percentage")
    if (number(warn_after) is None or number(error_after) is None
            or not 0 < warn_after < error_after
            or number(fan_delay) is None or fan_delay <= 0):
        raise ValueError("Invalid diagnostic timeouts")
