"""Offline five-level mouth envelope from the final PicoTTS PCM16 WAV.

Pure Python, no ROS, playback, device access or modification of the WAV.
Sample offsets (not accumulated floating-point timestamps) are authoritative.
"""
from array import array
from dataclasses import asdict, dataclass
import argparse
import json
import math
import sys
import threading
import time
import wave

from .tts_runtime import TTSError, ensure_live


@dataclass(frozen=True)
class EnvelopeConfig:
    window_ms: int = 40
    thresholds_dbfs: tuple[float, float, float, float] = (-42.0, -32.0, -24.0, -16.0)
    hysteresis_db: float = 2.0
    attack_ms: float = 60.0
    release_ms: float = 120.0

    def __post_init__(self):
        if type(self.window_ms) is not int or not 20 <= self.window_ms <= 100:
            raise ValueError("window_ms must be an integer in [20, 100]")
        t = self.thresholds_dbfs
        if not isinstance(t, tuple) or len(t) != 4 or any(
                not math.isfinite(x) or not -80 <= x < 0 for x in t):
            raise ValueError("Four finite dBFS thresholds in [-80, 0) required")
        if not math.isfinite(self.hysteresis_db) or not 0 <= self.hysteresis_db <= 6:
            raise ValueError("hysteresis_db must be in [0, 6]")
        if any(b - a <= self.hysteresis_db for a, b in zip(t, t[1:])):
            raise ValueError("Thresholds must increase with spacing greater than hysteresis")
        for value in (self.attack_ms, self.release_ms):
            if not math.isfinite(value) or not 0 <= value <= 1000:
                raise ValueError("Attack/release must be in [0, 1000] ms")


@dataclass(frozen=True)
class MouthFrame:
    start_sample: int
    sample_count: int
    rms_dbfs: float | None
    target_level: int
    level: int


@dataclass(frozen=True)
class MouthEnvelope:
    sample_rate_hz: int
    channels: int
    total_samples: int  # PCM frames per channel
    config: EnvelopeConfig
    frames: tuple[MouthFrame, ...]

    @property
    def duration_s(self):
        return self.total_samples / self.sample_rate_hz

    def report(self, include_frames=True):
        """Stable JSON-safe summary. Silence is null (not -Infinity)."""
        def metrics(field):
            counts = [0] * 5
            changes = total_variation = maximum_step = previous = 0
            for frame in self.frames:
                level = getattr(frame, field)
                counts[level] += frame.sample_count
                delta = abs(level - previous)
                changes += int(delta > 0)
                total_variation += delta
                maximum_step = max(maximum_step, delta)
                previous = level
            return {
                "level_time_s": [n / self.sample_rate_hz for n in counts],
                "level_fraction": [n / self.total_samples for n in counts],
                "changes": changes,
                "total_variation": total_variation,
                "max_step": maximum_step,
                "last_level": previous,
            }

        result = {
            "schema": 1,
            "sample_rate_hz": self.sample_rate_hz,
            "channels": self.channels,
            "total_samples": self.total_samples,
            "duration_s": self.duration_s,
            "frame_count": len(self.frames),
            "config": asdict(self.config),
            "target": metrics("target_level"),
            "smoothed": metrics("level"),
        }
        if include_frames:
            result["frames"] = [
                dict(asdict(frame), start_s=frame.start_sample / self.sample_rate_hz,
                     duration_s=frame.sample_count / self.sample_rate_hz)
                for frame in self.frames
            ]
        return result


def _rms_dbfs(data, channels, count):
    """AC RMS of the louder channel: DC offset cannot animate the mouth.

    No L/R cancellation for an antiphase stereo file; PicoTTS normally mono.
    Integer sums avoid loss of precision in very quiet/DC-heavy windows.
    """
    samples = array("h")
    samples.frombytes(data)
    if sys.byteorder != "little":
        samples.byteswap()
    variance_numerator = 0
    for channel in range(channels):
        values = samples[channel::channels]
        total = sum(values)
        power = sum(v * v for v in values)
        variance_numerator = max(variance_numerator, count * power - total * total)
    if variance_numerator == 0:
        return None
    rms = math.sqrt(variance_numerator) / count
    return min(0.0, 20.0 * math.log10(rms / 32768.0))


def analyze_wav(source, config=EnvelopeConfig(), stop=None, item=None):
    """Return one immutable, bounded timeline (max 120 s, PCM16 mono/stereo).

    Window boundaries follow floor(i * rate * window_ms / 1000).
    The last window is shortened, never padded. The level is held over its
    own [start_sample, start_sample + sample_count) interval. No artificial
    tail: the eventual playback owner must explicitly stop animation.
    Stop/cancel/deadline checked at least once per audio window.
    """
    if not isinstance(config, EnvelopeConfig):
        raise ValueError("EnvelopeConfig required")
    if stop is None:
        stop = threading.Event()
    ensure_live(stop, item)
    try:
        with wave.open(str(source), "rb") as wav:
            channels, rate, count = wav.getnchannels(), wav.getframerate(), wav.getnframes()
            if (wav.getsampwidth() != 2 or wav.getcomptype() != "NONE"
                    or channels not in (1, 2) or not 8000 <= rate <= 96000 or count <= 0):
                raise TTSError("Mouth analysis requires non-empty PCM16 mono/stereo WAV, 8–96 kHz")
            if count > rate * 120:
                raise TTSError("Mouth WAV exceeds 120 s analysis limit")
            frames = []
            offset, index, target, aperture = 0, 0, 0, 0.0
            thresholds = config.thresholds_dbfs
            while offset < count:
                ensure_live(stop, item)
                end = min(count, (index + 1) * rate * config.window_ms // 1000)
                length = end - offset
                data = wav.readframes(length)
                if len(data) != length * channels * 2:
                    raise TTSError("Truncated PCM16 WAV during mouth analysis")
                db = _rms_dbfs(data, channels, length)
                if db is None:
                    target = 0
                else:
                    # Schmitt thresholds: persistent values close to a boundary
                    # do not flip the target on every 40 ms frame.
                    while target < 4 and db >= thresholds[target]:
                        target += 1
                    while target > 0 and db < thresholds[target - 1] - config.hysteresis_db:
                        target -= 1
                elapsed_ms = 1000.0 * length / rate
                slew_ms = config.attack_ms if target > aperture else config.release_ms
                step = 4.0 if slew_ms == 0 else 4.0 * elapsed_ms / slew_ms
                if target > aperture:
                    aperture = min(float(target), aperture + step)
                else:
                    aperture = max(float(target), aperture - step)
                level = min(4, max(0, math.floor(aperture + 0.5)))
                frames.append(MouthFrame(offset, length, db, target, level))
                offset, index = end, index + 1
            if wav.readframes(1):
                raise TTSError("Partial trailing PCM frame")
            ensure_live(stop, item)
            return MouthEnvelope(rate, channels, count, config, tuple(frames))
    except (wave.Error, EOFError, OSError) as exc:
        raise TTSError(f"Cannot analyze mouth WAV: {exc}") from exc


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("wav", help="Final PCM16 WAV (after TTS normalization)")
    parser.add_argument("--window-ms", type=int, default=40)
    parser.add_argument("--thresholds-dbfs", type=float, nargs=4,
                        default=(-42, -32, -24, -16), metavar="DBFS")
    parser.add_argument("--hysteresis-db", type=float, default=2)
    parser.add_argument("--attack-ms", type=float, default=60)
    parser.add_argument("--release-ms", type=float, default=120)
    parser.add_argument("--summary-only", action="store_true", help="Omit per-frame data")
    args = parser.parse_args()
    try:
        cfg = EnvelopeConfig(args.window_ms, tuple(args.thresholds_dbfs),
                             args.hysteresis_db, args.attack_ms, args.release_ms)
        start = time.perf_counter()
        report = analyze_wav(args.wav, cfg).report(not args.summary_only)
        report["analysis_s"] = time.perf_counter() - start
        print(json.dumps(report, indent=2, allow_nan=False))
    except (TTSError, ValueError) as exc:
        parser.exit(1, f"ERROR: {exc}\n")


if __name__ == "__main__":
    main()
