"""Read-only hardware diagnostics for the Seeed A608 / Jetson Orin NX."""
from copy import deepcopy
from datetime import timedelta
import ipaddress
import socket
from threading import Event, Thread
from time import monotonic, time

import psutil
import rclpy
from rclpy.node import Node
from diagnostic_updater import Updater
from jtop import jtop

from qbo_driver.orin_metrics import (
    OK, WARN, ERROR, FanMonitor, History, Snapshot, SnapshotCache,
    fan_feedback, high_level, number, validate_thresholds,
)


def fmt(value, suffix="", precision=1):
    return "n/a" if value is None else f"{value:.{precision}f}{suffix}"


def scaled(value, factor=1000.0):
    value = number(value)
    return None if value is None else value / factor


def as_dict(value):
    """Normalize dicts and jtop GenericInterface objects (e.g. Fan)."""
    if isinstance(value, dict):
        return value
    items = getattr(value, "items", None)
    if callable(items):
        try:
            return dict(items())
        except (TypeError, ValueError, RuntimeError):
            pass
    return {}


def safe_read(getter):
    try:
        return getter()
    except Exception:
        return None


def network_info():
    """Find a local IPv4, preferring the active default route without a probe."""
    routes = {}
    try:
        with open("/proc/net/route", encoding="ascii") as route_file:
            next(route_file, None)
            for line in route_file:
                fields = line.split()
                if len(fields) >= 8 and fields[1] == "00000000" and int(fields[3], 16) & 1:
                    metric = int(fields[6])
                    routes[fields[0]] = min(metric, routes.get(fields[0], metric))
    except (OSError, ValueError):
        pass
    interfaces = psutil.net_if_stats()
    candidates = []
    for iface, addresses in psutil.net_if_addrs().items():
        if iface not in interfaces or not interfaces[iface].isup:
            continue
        for address in addresses:
            if address.family != socket.AF_INET:
                continue
            ip = ipaddress.IPv4Address(address.address)
            if ip.is_loopback or ip.is_link_local or ip.is_unspecified:
                continue
            candidates.append((iface not in routes, routes.get(iface, 0), iface, str(ip)))
    if not candidates:
        return None, None, False
    fallback, _, iface, ip = min(candidates)
    return iface, ip, not fallback


class OrinA608Diagnostics(Node):
    def __init__(self):
        super().__init__("orin_a608_diag")
        defaults = {
            "power": (40.0, 60.0), "temp": (60.0, 70.0),
            "ram": (80.0, 95.0), "cpu": (80.0, 95.0),
            "gpu": (80.0, 95.0), "storage": (85.0, 95.0),
        }
        self.thresholds = {
            key: tuple(self.declare_parameter(f"{key}_{stage}_threshold", value).value
                       for stage, value in zip(("warning", "error"), values))
            for key, values in defaults.items()
        }
        self.warn_after = self.declare_parameter("jtop_warn_timeout_sec", 3.0).value
        self.error_after = self.declare_parameter("jtop_error_timeout_sec", 10.0).value
        fan_delay = self.declare_parameter("fan_stall_timeout_sec", 5.0).value
        validate_thresholds(
            [(key, *values) for key, values in self.thresholds.items()],
            self.warn_after, self.error_after, fan_delay)
        self.storage_path = self.declare_parameter("storage_path", "/").value
        if not self.storage_path:
            raise ValueError("storage_path must not be empty")

        self.cache = SnapshotCache()
        self.stop_event = Event()
        self.fan_monitor = FanMonitor(fan_delay)
        self.histories = {key: History() for key in ("ram", "cpu", "gpu")}
        self.last_gpu_stamp = None
        self.snapshot = None
        self.age = 0.0
        self.jtop_level = WARN
        self.jtop_message = "Waiting for jtop"
        # Prime the nonblocking CPU measurement. Subsequent calls use the delta.
        safe_read(lambda: psutil.cpu_percent(interval=None))

        self.updater = Updater(self)
        self.updater.setHardwareID("orin-nx-16g")
        # Updater calls the tasks in registration order. Power refreshes the
        # shared snapshot once per DiagnosticArray; other tasks read it.
        self.updater.add("A608 Power", self.diag_power)
        self.updater.add("A608 Temp", self.diag_temp)
        self.updater.add("A608 Fan/RAM/CPU", self.diag_misc)
        self.updater.add("A608 Network", self.diag_net)
        self.updater.add("A608 Storage", self.diag_storage)
        self.updater.add("A608 System", self.diag_system)
        # No additional timer / force_update: diagnostic_updater.period is enough.
        self.worker = Thread(target=self._collect_jtop, name="orin-jtop", daemon=True)
        self.worker.start()

    def _collect_jtop(self):
        # The blocking jtop update loop is isolated from the ROS executor.
        # Only a successful ok() cycle renews the monotonic sample date.
        while not self.stop_event.is_set():
            try:
                with jtop(interval=1.0) as jetson:
                    while not self.stop_event.is_set() and jetson.ok():
                        stats = deepcopy(as_dict(jetson.stats))
                        if not stats:
                            raise RuntimeError("Empty jtop statistics")
                        fan = deepcopy(as_dict(safe_read(lambda: jetson.fan)))
                        power = deepcopy(as_dict(safe_read(lambda: jetson.power)))
                        temp = deepcopy(as_dict(safe_read(lambda: jetson.temperature)))
                        self.cache.put(Snapshot(monotonic(), stats, fan, power, temp))
                if not self.stop_event.is_set():
                    self.cache.fail("Jtop connection closed")
            except Exception as exc:
                self.cache.fail(f"Jtop: {exc}")
            self.stop_event.wait(2.0)

    def _summary(self, stat, levels):
        level = max((item[0] for item in levels), default=OK)
        # Humble generates DiagnosticStatus.level (byte) as bytes of length 1.
        # Keep numeric severities internally for ordering, convert at the ROS boundary.
        stat.summary(bytes((level,)), "; ".join(msg for lvl, msg in levels if lvl != OK) or "OK")
        return stat

    def _jtop_health(self):
        return [(self.jtop_level, self.jtop_message)] if self.jtop_level else []

    def _high(self, key, value, label, missing=WARN):
        if value is None:
            return missing, f"{label} unavailable"
        level = high_level(value, *self.thresholds[key])
        return level, f"High {label}: {value:.1f}"

    def diag_power(self, stat):
        self.snapshot, self.age, self.jtop_level, self.jtop_message = self.cache.get(
            self.warn_after, self.error_after)
        s = self.snapshot.stats if self.snapshot else {}
        power = self.snapshot.power if self.snapshot else {}
        total = as_dict(power.get("tot"))
        cpu = scaled(s.get("Power VDD_CPU_GPU_CV"))
        soc = scaled(s.get("Power VDD_SOC"))
        watts = scaled(s.get("Power TOT"))
        if total.get("online") is False:
            watts = None
        rails = as_dict(power.get("rail"))
        if as_dict(rails.get("VDD_CPU_GPU_CV")).get("online") is False:
            cpu = None
        if as_dict(rails.get("VDD_SOC")).get("online") is False:
            soc = None
        stat.add("CPU W", fmt(cpu, " W"))
        stat.add("SOC W", fmt(soc, " W"))
        stat.add("VDD_IN W", fmt(watts, " W"))
        stat.add("VDD_IN Voltage", fmt(scaled(total.get("volt")) if total.get("online") is not False else None, " V", 3))
        stat.add("VDD_IN Current", fmt(scaled(total.get("curr")) if total.get("online") is not False else None, " A", 3))
        stat.add("VDD_IN Average W", fmt(scaled(total.get("avg")) if total.get("online") is not False else None, " W"))
        levels = self._jtop_health()
        if self.snapshot:
            levels.append(self._high("power", watts, "power", ERROR))
            if cpu is None or soc is None:
                levels.append((WARN, "Power rail data incomplete"))
        return self._summary(stat, levels)

    def diag_temp(self, stat):
        s = self.snapshot.stats if self.snapshot else {}
        temps = self.snapshot.temperature if self.snapshot else {}
        levels = self._jtop_health()
        for sensor, label in (("cpu", "CPU"), ("gpu", "GPU"), ("soc0", "SOC0"),
                              ("soc1", "SOC1"), ("soc2", "SOC2"), ("tj", "TJ")):
            entry = as_dict(temps.get(sensor))
            value = number(s.get("Temp " + sensor), lower=-40, upper=200)
            if entry.get("online") is False:
                value = None
            stat.add(f"{label} °C", fmt(value))
            # Preserve the CPU/GPU thresholds; other sensors are telemetry only.
            if self.snapshot and sensor in ("cpu", "gpu"):
                levels.append(self._high("temp", value, f"{label} temperature", ERROR))
        return self._summary(stat, levels)

    def diag_misc(self, stat):
        now = monotonic()
        s = self.snapshot.stats if self.snapshot else {}
        fans = self.snapshot.fan if self.snapshot else {}
        pwm, rpm, profile, control = fan_feedback(s, fans)
        stat.add("FAN %", fmt(pwm, precision=0))
        stat.add("FAN RPM", fmt(rpm, precision=0))
        stat.add("FAN Profile", str(profile))
        stat.add("FAN Control", str(control))
        levels = self._jtop_health()
        # Missing or stale data resets the stall timer, rather than inventing a stall.
        fan_time = self.snapshot.stamp if self.snapshot else now
        fan_level, fan_msg = self.fan_monitor.evaluate(pwm, rpm, fan_time)
        stat.add("FAN State", fan_msg)
        if self.snapshot:
            levels.append((fan_level, fan_msg))

        values = {
            "ram": number(safe_read(lambda: psutil.virtual_memory().percent), upper=100),
            "cpu": number(safe_read(lambda: psutil.cpu_percent(interval=None)), upper=100),
            "gpu": number(s.get("GPU"), upper=100),
        }
        for key, value in values.items():
            history = self.histories[key]
            if key != "gpu" or (self.snapshot and self.snapshot.stamp != self.last_gpu_stamp):
                avg = history.update(value, now)
            else:
                history.expire(now)
                avg = history.average()
            stat.add(f"{key.upper()} %", fmt(value, " %"))
            stat.add(f"{key.upper()} Average %", fmt(avg, " %"))
            if key != "gpu" or self.snapshot:
                levels.append(self._high(key, avg if value is not None else None, key.upper()))
        if self.snapshot:
            self.last_gpu_stamp = self.snapshot.stamp
        return self._summary(stat, levels)

    def diag_net(self, stat):
        result = safe_read(network_info)
        iface, ip, default = result if result else (None, None, False)
        stat.add("Hostname", socket.gethostname())
        stat.add("IP Address", ip or "n/a")
        stat.add("Interface", iface or "n/a")
        stat.add("Default Route", str(default))
        stat.add("Internet Reachability", "Not tested")
        return self._summary(stat, [(OK, "")] if ip else [(WARN, "No local IPv4 address")])

    def diag_storage(self, stat):
        usage = safe_read(lambda: psutil.disk_usage(self.storage_path))
        stat.add("Path", self.storage_path)
        stat.add("Total GiB", fmt(scaled(usage.total, 2**30) if usage else None))
        stat.add("Free GiB", fmt(scaled(usage.free, 2**30) if usage else None))
        stat.add("Used %", fmt(number(usage.percent, upper=100) if usage else None, " %"))
        return self._summary(stat, [self._high("storage", number(usage.percent, upper=100)
                                                if usage else None, "storage")])

    def diag_system(self, stat):
        swap = safe_read(psutil.swap_memory)
        uptime = safe_read(lambda: str(timedelta(seconds=max(0, int(time() - psutil.boot_time())))))
        s = self.snapshot.stats if self.snapshot else {}
        stat.add("Uptime", uptime or "n/a")
        stat.add("SWAP Used GiB", fmt(scaled(swap.used, 2**30) if swap else None))
        stat.add("SWAP Total GiB", fmt(scaled(swap.total, 2**30) if swap else None))
        stat.add("SWAP %", fmt(number(swap.percent, upper=100) if swap else None, " %"))
        stat.add("NVP Model", str(s.get("nvp model", "n/a")))
        stat.add("Jetson Clocks", str(s.get("jetson_clocks", "n/a")))
        stat.add("Jtop State", "Fresh" if self.snapshot else "Unavailable")
        stat.add("Jtop Age s", fmt(self.age, precision=2))
        levels = self._jtop_health()
        if swap is None or uptime is None:
            levels.append((WARN, "System data incomplete"))
        return self._summary(stat, levels)

    def destroy_node(self):
        self.stop_event.set()
        self.worker.join(timeout=3.0)
        if self.worker.is_alive():
            self.get_logger().warn("Jtop worker still closing")
        return super().destroy_node()


def main():
    rclpy.init()
    node = None
    try:
        node = OrinA608Diagnostics()
        node.get_logger().info("Diagnostics node Orin and A608 start")
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
