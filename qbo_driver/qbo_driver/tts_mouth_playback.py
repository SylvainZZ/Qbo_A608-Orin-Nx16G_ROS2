"""Optional, bounded animation alongside one playback process (same Jetson)."""
from bisect import bisect_right
import math
import threading
import time

BEGIN, LEVEL, END = 0, 1, 2


def validate_offset(ms):
    if not math.isfinite(ms) or not 0 <= ms <= 500:
        raise ValueError("mouth offset must be in [0, 500] ms")
    return ms / 1000


class PlaybackStop:
    """Combine local completion with the TTS request lifetime."""
    def __init__(self, cancelled):
        self.event = threading.Event()
        self.cancelled = cancelled

    def set(self):
        self.event.set()

    def is_set(self):
        return self.event.is_set() or self.cancelled()

    def wait(self, timeout):
        deadline = time.monotonic() + timeout
        while not self.is_set():
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                return False
            self.event.wait(min(remaining, 0.01))
        return True


class AnimationPlayback:
    """One utterance; no retry/rearm, no backlog, no audio ownership.

    request(op, id, level, cancel) must return an ACK or raise within a bounded
    time. END uses a separate cancellation event for best-effort cleanup.
    """
    def __init__(self, envelope, request, update, offset_ms=0, clock=time.monotonic_ns,
                 cancelled=lambda: False):
        self.envelope = envelope
        self.request = request
        self.update = update
        self.offset_ns = round(validate_offset(offset_ms) * 1e9)
        self.clock = clock
        self.cancelled = cancelled
        self.stop = PlaybackStop(cancelled)
        self.interrupted = False
        self.thread = None

    def start(self):
        origin = self.clock()
        self.thread = threading.Thread(target=self._run, args=(origin,), daemon=True)
        self.thread.start()

    def finish(self):
        self.stop.set()
        if self.thread is not None:
            self.thread.join()

    def _wait_until(self, deadline):
        return not self.stop.wait(max(0, (deadline - self.clock()) / 1e9))

    def _run(self, origin):
        rate = self.envelope.sample_rate_hz
        frames = self.envelope.frames
        offsets = [f.start_sample * 1000000000 // rate for f in frames]
        start = origin + self.offset_ns
        end = start + self.envelope.total_samples * 1000000000 // rate
        sent = skipped = 0
        error = ""
        session = None
        end_state = "Not needed"
        self.update(mouth_state="Waiting", mouth_expected=len(frames),
                    mouth_not_sent=len(frames))
        try:
            if not self._wait_until(start) or self.clock() >= end:
                return
            session = self.clock()
            self.request(BEGIN, session, 0, self.stop)
            self.update(mouth_state="Playing")
            index = 0
            while index < len(frames) and not self.stop.is_set():
                if not self._wait_until(start + offsets[index]):
                    break
                now = self.clock()
                if now >= end:
                    skipped += len(frames) - index
                    break
                current = max(index, bisect_right(offsets, now - start) - 1)
                skipped += current - index
                self.request(LEVEL, session, frames[current].level, self.stop)
                sent += 1
                self.update(mouth_frames=sent, mouth_skipped=skipped,
                            mouth_not_sent=len(frames)-sent-skipped)
                index = current + 1
            if index == len(frames):
                self._wait_until(end)
        except Exception as exc:
            if not self.stop.is_set():
                error = str(exc)
        finally:
            if session is not None:
                try:
                    self.request(END, session, 0, threading.Event())
                    end_state = "ACK"
                except Exception as exc:
                    end_state = "Unconfirmed"
                    error = (error + "; " if error else "") + "END: " + str(exc)
            state = ("Failed" if error else "Interrupted"
                     if self.interrupted or self.cancelled() else "Finished")
            self.update(mouth_state=state, mouth_error=error, mouth_frames=sent,
                        mouth_skipped=skipped, mouth_end=end_state,
                        mouth_not_sent=len(frames)-sent-skipped)


def call_frame(client, request, cancel, timeout=0.075):
    """Wait for an ACK without spinning the node from the worker thread."""
    if cancel.is_set():
        raise RuntimeError("animation cancelled")
    if not client.service_is_ready():
        raise RuntimeError("animation service unavailable")
    future = client.call_async(request)
    deadline = time.monotonic() + timeout
    try:
        while not future.done():
            remaining = deadline - time.monotonic()
            if remaining <= 0 or cancel.wait(min(remaining, 0.005)):
                raise RuntimeError("animation ACK timeout or cancelled")
        if cancel.is_set() or time.monotonic() > deadline:
            raise RuntimeError("animation ACK timeout or cancelled")
        result = future.result()
        if result is None or not result.success:
            raise RuntimeError(f"animation NACK: {getattr(result, 'code', 'unknown')}")
    finally:
        if not future.done():
            client.remove_pending_request(future)
