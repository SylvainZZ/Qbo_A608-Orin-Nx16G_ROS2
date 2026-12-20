"""Bounded peak normalization of PicoTTS PCM16 WAV files.

No external DSP dependency; preserve sample rate, channels and duration.
Process in chunks so cancellation/deadlines also apply to this stage.
"""
from array import array
from dataclasses import dataclass
import math
import sys
import wave

from .tts_runtime import TTSError, ensure_live


@dataclass(frozen=True)
class NormalizationResult:
    peak_before_dbfs: float | None
    peak_after_dbfs: float | None
    gain_db: float
    state: str


def validate_normalization(target_dbfs, max_gain_db):
    if not math.isfinite(target_dbfs) or not -60.0 <= target_dbfs <= -0.1:
        raise ValueError("Normalization peak must be between -60 and -0.1 dBFS")
    if not math.isfinite(max_gain_db) or not 0.0 <= max_gain_db <= 6.0:
        raise ValueError("Normalization maximum gain must be between 0 and 6 dB")


def _dbfs(peak):
    return 20.0 * math.log10(peak / 32768.0) if peak else None


def _chunks(wav, stop, item):
    remaining = wav.getnframes()
    while remaining:
        ensure_live(stop, item)
        frames = min(remaining, 8192)
        data = wav.readframes(frames)
        if len(data) != frames * wav.getnchannels() * 2:
            raise TTSError("Truncated PCM16 WAV")
        samples = array("h")
        samples.frombytes(data)
        if sys.byteorder != "little":
            samples.byteswap()
        yield samples
        remaining -= frames


def _peak(samples):
    return max(abs(min(samples)), abs(max(samples)))


def normalize_pcm16(source, destination, target_dbfs, max_gain_db, stop, item=None):
    """Use one gain across channels, never exceed the target or gain cap.

    A too-loud signal is attenuated to the target. Silence stays silent.
    Peak readings describe the actual integer PCM before/after, not a
    theoretical or acoustic level. Caller must supply a distinct output file.
    """
    validate_normalization(target_dbfs, max_gain_db)
    ensure_live(stop, item)
    if source == destination:
        raise ValueError("Normalization requires separate input and output")
    with wave.open(str(source), "rb") as wav:
        if (wav.getsampwidth() != 2 or wav.getcomptype() != "NONE"
                or wav.getnframes() <= 0 or wav.getframerate() <= 0):
            raise TTSError("Normalization requires non-empty PCM16 WAV")

        before = 0
        for samples in _chunks(wav, stop, item):
            before = max(before, _peak(samples))
        before_dbfs = _dbfs(before)
        desired = target_dbfs - before_dbfs if before else 0.0
        gain_db = min(desired, max_gain_db)
        factor = 10.0 ** (gain_db / 20.0)
        # Truncation toward zero avoids rounding upward above the target.
        # Also bound against floating-point rounding at integer boundaries.
        limit = int(32768.0 * 10.0 ** (target_dbfs / 20.0))
        after = 0
        wav.rewind()
        with wave.open(str(destination), "wb") as out:
            out.setparams(wav.getparams())
            for samples in _chunks(wav, stop, item):
                if factor != 1.0 or before > limit:
                    samples = array("h", (max(-limit, min(limit, int(s * factor)))
                                          for s in samples))
                after = max(after, _peak(samples))
                if sys.byteorder != "little":
                    samples.byteswap()
                out.writeframesraw(samples.tobytes())
        ensure_live(stop, item)

    state = "Silent" if not before else ("Gain limited" if desired > max_gain_db else "Normalized")
    return NormalizationResult(before_dbfs, _dbfs(after), gain_db, state)
