"""Verify the actual PulseAudio capture stream, not just the default source."""
from dataclasses import dataclass
import json
import os
import subprocess


class AudioRouteError(RuntimeError):
    pass


@dataclass(frozen=True)
class CaptureRoute:
    stream_id: int
    source_id: int
    source_name: str


class PulseCapture:
    def __init__(self, pattern, pid=None):
        self.pattern = pattern.casefold()
        self.pid = str(os.getpid() if pid is None else pid)

    def _run(self, *args):
        # PulseAudio 15 can emit locale-dependent decimal separators in JSON.
        # Keep the robot's locale and PulseAudio connection settings unchanged.
        env = os.environ.copy()
        env["LC_ALL"] = "C"
        try:
            return subprocess.run(
                ["pactl", *args], capture_output=True, encoding="utf-8",
                env=env, check=True, timeout=1.5).stdout
        except (OSError, subprocess.SubprocessError, UnicodeError) as exc:
            raise AudioRouteError(f"PulseAudio unavailable: {exc}") from exc

    def _list(self, kind):
        try:
            result = json.loads(self._run("--format=json", "list", kind))
            if not isinstance(result, list) or not all(isinstance(item, dict) for item in result):
                raise ValueError("expected list of objects")
            return result
        except (ValueError, TypeError) as exc:
            raise AudioRouteError(f"Invalid PulseAudio {kind} response: {exc}") from exc

    def _expected(self, sources):
        matches = [s for s in sources
                   if self.pattern in str(s.get("name", "")).casefold()
                   and s.get("name") and not str(s["name"]).endswith(".monitor")]
        if not matches:
            raise AudioRouteError("Configured microphone unavailable")
        if len(matches) != 1:
            raise AudioRouteError("Configured microphone is ambiguous")
        return matches[0]

    def prepare(self):
        target = self._expected(self._list("sources"))
        self._run("set-default-source", target["name"])
        return target["name"]

    def _owned_output(self, outputs):
        def pid(obj):
            return str((obj.get("properties") or {}).get("application.process.id", ""))

        # Some ALSA Pulse clients expose PID only on the owning client.
        clients = {}
        if any(not pid(out) for out in outputs):
            clients = {str(c["index"]): pid(c) for c in self._list("clients")}
        owned = [o for o in outputs
                 if (pid(o) or clients.get(str(o.get("client")), "")) == self.pid]
        if len(owned) != 1:
            raise AudioRouteError("Cannot identify unique Listen capture stream")
        return owned[0]

    def inspect(self):
        output = self._owned_output(self._list("source-outputs"))
        sources = self._list("sources")
        actual = next((s for s in sources if str(s["index"]) == str(output["source"])), None)
        if actual is None:
            raise AudioRouteError("Active capture source unavailable")
        route = CaptureRoute(int(output["index"]), int(actual["index"]), actual["name"])
        return route, self._expected(sources)

    def verify(self, expected_route=None):
        route, expected = self.inspect()
        if route.source_id != int(expected["index"]) or route.source_name != expected["name"]:
            raise AudioRouteError(f"Incorrect capture source: {route.source_name}")
        if expected_route is not None and route != expected_route:
            raise AudioRouteError("Capture stream or microphone changed")
        return route

    def bind(self):
        """Only move our own recording stream, never another application's."""
        route, target = self.inspect()
        moved = route.source_id != int(target["index"])
        if moved:
            self._run("move-source-output", str(route.stream_id), target["name"])
        return self.verify(), moved
