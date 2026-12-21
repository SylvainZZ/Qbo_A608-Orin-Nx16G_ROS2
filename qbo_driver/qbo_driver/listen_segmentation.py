"""Frame-based utterance segmentation and TTS gate (no ROS/audio dependencies)."""
from collections import deque
from dataclasses import dataclass
import math


@dataclass(frozen=True)
class Utterance:
    pcm: bytes
    duration_ms: int  # from first voiced frame, including trailing silence
    speech_ratio: float
    hard_cap: bool


class Segmenter:
    def __init__(self, frame_ms, pre_roll, silence_end, hard_stop, max_ms):
        if (frame_ms not in (10, 20, 30) or pre_roll < 0
                or not 1 <= silence_end <= hard_stop
                or not frame_ms <= max_ms <= 15000):
            raise ValueError("Invalid segmentation configuration")
        self.frame_ms = frame_ms
        self.pre = deque(maxlen=pre_roll)
        self.silence_end = silence_end
        self.hard_stop = hard_stop
        self.max_ms = max_ms
        self.reset()

    def reset(self):
        self.pre.clear()
        self.frames = []
        self.count = self.voiced = self.silent = 0

    @property
    def recording(self):
        return self.count > 0

    def feed(self, frame, voiced):
        if not self.recording:
            if not voiced:
                self.pre.append(frame)
                return None
            self.frames.extend(self.pre)
            self.pre.clear()
        self.frames.append(frame)
        self.count += 1
        self.voiced += int(voiced)
        self.silent = 0 if voiced else self.silent + 1
        elapsed = self.count * self.frame_ms
        cap = elapsed >= 15000
        limit = self.hard_stop if elapsed >= self.max_ms else self.silence_end
        if not cap and self.silent < limit:
            return None
        result = Utterance(b"".join(self.frames), elapsed,
                           self.voiced / self.count, cap)
        self.reset()
        return result


class TTSGate:
    """Caller serializes all access with the same lock as publication."""
    def __init__(self, margin_ms):
        if margin_ms < 0:
            raise ValueError("tts_ignore_ms must be nonnegative")
        self.margin = margin_ms / 1000
        self.active = False
        self.until = 0.0
        self.generation = 0

    def update(self, active, now):
        if active and not self.active:
            self.generation += 1
        elif not active and self.active:
            self.until = now + self.margin
        self.active = active

    def blocked(self, now):
        return self.active or now < self.until

    def valid(self, generation, now):
        return generation == self.generation and not self.blocked(now)


def reject_reason(utterance, min_ms, min_ratio):
    if utterance.duration_ms < min_ms:
        return "Too short"
    if utterance.duration_ms < 800 and utterance.speech_ratio < min_ratio:
        return "Low speech ratio"
    return None


def diagnostic_health(*, state, worker_alive, frame_age, error, inference_error,
                      recent_loss, source_configured):
    """Return numeric ROS diagnostic level and message; node encodes byte."""
    if state == "ERROR" or not worker_alive or error:
        return 2, error or "Audio worker stopped"
    if state == "STARTING":
        return 1, "Audio stream starting"
    if frame_age is None or frame_age > 2.0:
        return 2, "Audio frames unavailable or stale"
    if inference_error:
        return 2, inference_error
    if recent_loss:
        return 1, "Recent audio frames lost"
    if not source_configured:
        return 1, "Audio configuration not defined"
    return 0, "System input listening (source active)"


def valid_ratio(value):
    return math.isfinite(value) and 0 <= value <= 1
