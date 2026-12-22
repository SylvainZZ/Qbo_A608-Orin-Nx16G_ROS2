"""Bounded subprocess execution and request lifetime for Pico TTS."""
import math
import subprocess
import threading
import time
import wave
from dataclasses import dataclass, field


class TTSError(RuntimeError):
    pass


@dataclass
class TTSRequestItem:
    text: str
    lang: str
    deadline: float
    done: threading.Event = field(default_factory=threading.Event)
    cancel: threading.Event = field(default_factory=threading.Event)
    ok: bool = False
    message: str = ""

    def finish(self, ok, message):
        self.ok, self.message = ok, message
        self.done.set()


def validate_timeout(value):
    if not math.isfinite(value) or value <= 0:
        raise ValueError("TTS timeouts must be finite and positive")
    return value


def ensure_live(stop, item=None):
    if stop.is_set():
        raise TTSError("TTS shutting down")
    if item is not None and (item.cancel.is_set() or time.monotonic() >= item.deadline):
        raise TTSError("TTS request expired or cancelled")


def run_checked(cmd, timeout, stop, item=None, on_started=None):
    """Check exit status, kill/reap children on deadline or cancellation."""
    ensure_live(stop, item)
    deadline = time.monotonic() + validate_timeout(timeout)
    if item is not None:
        deadline = min(deadline, item.deadline)
    with subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                          text=True, errors="replace") as proc:
        try:
            if on_started is not None:
                on_started()
            while True:
                ensure_live(stop, item)
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    raise TTSError(f"{cmd[0]} timed out")
                try:
                    out, err = proc.communicate(timeout=min(0.1, remaining))
                    break
                except subprocess.TimeoutExpired:
                    continue
            ensure_live(stop, item)
            if proc.returncode:
                raise TTSError(f"{cmd[0]} exit {proc.returncode}: {(err or out).strip()[:300]}")
            return out
        finally:
            if proc.poll() is None:
                proc.kill()
                proc.communicate()


def sink_exists(output, name):
    return any(len(line.split()) >= 2 and line.split()[1] == name
               for line in output.splitlines())


def wav_duration(path):
    with wave.open(str(path), "rb") as wav:
        frames, rate = wav.getnframes(), wav.getframerate()
        if frames <= 0 or rate <= 0:
            raise TTSError("Empty or invalid WAV")
        # Header length alone does not establish that the samples exist.
        if len(wav.readframes(frames)) != frames * wav.getnchannels() * wav.getsampwidth():
            raise TTSError("Truncated WAV")
        return frames / rate
