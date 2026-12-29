"""D6 boot-readiness observations, not a second decision engine.

Only qualified diagnostic identities/fields, bounded monotonic and source age.
A healthy launch process alone is not functional readiness. No ROS imports.
"""
from dataclasses import dataclass
import math

MAX_AGE_S = 4.0
CONTRACTS = {
    "VOICE_OUTPUT": ("PicoTTS", "qbo_tts_pico: TTS Status",
                     {"Engine": ("PicoTTS",), "Backend": ("pulse", "alsa"),
                      "Active": ("False",), "Queue depth": ("0",)}),
    "VOICE_INPUT": ("reSpeaker_XVF3800", "qbo_listen",
                    {"Route verified": ("True",), "Audio stream": ("Active",),
                     "Transcript logging": ("False",), "TTS inhibited": ("False",)}),
    "CONVERSATION_ENGINE": ("AIML", "qbo_aiml: AIML Status",
                            {"Ready": ("True",), "Mode": ("v2",),
                             "Dialogue contract version": ("1",), "State": ("READY",)}),
}
BOOT_PREFIX = {
    "VOICE_OUTPUT": ("MINIMAL",),
    "VOICE_INPUT": ("MINIMAL", "VOICE_OUTPUT"),
    "CONVERSATION_ENGINE": ("MINIMAL", "VOICE_OUTPUT", "VOICE_INPUT"),
}
BOOT_ENV = {
    "VOICE_OUTPUT": "QBO_VOICE_OUTPUT_ON_BOOT",
    "VOICE_INPUT": "QBO_VOICE_INPUT_ON_BOOT",
    "CONVERSATION_ENGINE": "QBO_CONVERSATION_ENGINE_ON_BOOT",
}
BOOT_TTL = {"VOICE_OUTPUT": 300, "VOICE_INPUT": 300, "CONVERSATION_ENGINE": 420}


@dataclass
class Sample:
    stamp_ns: int
    received: float
    ready: bool
    count: int
    reason: str


class ProfileReadiness:
    def __init__(self):
        self.samples = {}

    def reset(self):
        self.samples.clear()

    def ingest(self, msg, now_s, ros_now_ns):
        stamp = msg.header.stamp
        if type(stamp.sec) is not int or type(stamp.nanosec) is not int or not 0 <= stamp.nanosec < 1_000_000_000:
            return
        ns = stamp.sec * 1_000_000_000 + stamp.nanosec
        if ns <= 0 or not math.isfinite(now_s):
            return
        for profile, (hardware, name, fields) in CONTRACTS.items():
            # A competing status of the same name but different hardware is ambiguous.
            matches = [s for s in msg.status if s.name == name]
            if not matches:
                continue
            previous = self.samples.get(profile)
            if previous and ns <= previous.stamp_ns:
                continue  # no refresh from duplicate/old samples
            status = matches[-1]
            level = status.level
            if isinstance(level, (bytes, bytearray)):
                level = level[0] if len(level) == 1 else None
            values = {}
            duplicates = set()
            for item in status.values:
                if item.key in fields:
                    if item.key in values:
                        duplicates.add(item.key)
                    values[item.key] = item.value
            age = (ros_now_ns - ns) / 1e9
            if len(matches) != 1 or status.hardware_id != hardware or duplicates:
                reason = "AMBIGUOUS_DIAGNOSTIC"
            elif not -2.0 <= age < MAX_AGE_S:
                reason = "INVALID_SOURCE_AGE"
            elif type(level) is not int or level != 0:
                reason = "DIAGNOSTIC_NOT_OK"
            else:
                bad = next((key for key, allowed in fields.items() if values.get(key) not in allowed), None)
                reason = "FIELDS_NOT_READY:" + bad if bad else "READY_SAMPLE"
            ok = reason == "READY_SAMPLE"
            continuous = (previous and previous.ready and 0 <= now_s - previous.received < MAX_AGE_S
                          and 0 < ns - previous.stamp_ns < MAX_AGE_S * 1e9)
            self.samples[profile] = Sample(ns, now_s, ok, min(2, previous.count+1) if ok and continuous else int(ok), reason)

    def status(self, profile, now_s, ros_now_ns):
        sample = self.samples.get(profile)
        if sample is None:
            return False, "DIAGNOSTIC_MISSING"
        if not (0 <= now_s - sample.received < MAX_AGE_S
                and -2.0 <= (ros_now_ns-sample.stamp_ns)/1e9 < MAX_AGE_S):
            return False, "DIAGNOSTIC_STALE"
        if not sample.ready:
            return False, sample.reason
        if sample.count < 2:
            return False, "CONFIRMATION_PENDING"
        return True, "READY"


def dependent_ready(profile, tracked_states, running_state, capabilities):
    """Exact prefix: no extra, transitioning, or ERROR profiles allowed."""
    prefix = BOOT_PREFIX.get(profile)
    if prefix is None or set(tracked_states) != set(prefix):
        return False
    if not all(tracked_states[name] == running_state for name in prefix):
        return False
    # D5 voice must remain available for alarms even when energy data are missing.
    return all(capabilities.get(name) is True for name in prefix if name != "MINIMAL")
