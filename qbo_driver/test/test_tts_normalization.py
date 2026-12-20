"""Tests on real PCM WAV files, no ROS, SoX or audio hardware required."""
import math
from pathlib import Path
import struct
import tempfile
import threading
import time
import unittest
import wave

from qbo_driver.tts_normalization import normalize_pcm16, validate_normalization
from qbo_driver.tts_runtime import TTSRequestItem, TTSError


class NormalizationTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.src = Path(self.tmp.name) / "source.wav"
        self.dst = Path(self.tmp.name) / "normalized.wav"
        self.stop = threading.Event()

    def write(self, samples, channels=1, rate=48000, width=2):
        with wave.open(str(self.src), "wb") as w:
            w.setnchannels(channels)
            w.setsampwidth(width)
            w.setframerate(rate)
            w.writeframes(struct.pack("<" + ("h" if width == 2 else "B") * len(samples), *samples))

    def apply(self, target=-3.0, maximum=6.0, item=None):
        return normalize_pcm16(self.src, self.dst, target, maximum, self.stop, item)

    def read(self):
        with wave.open(str(self.dst), "rb") as w:
            return w.getparams(), struct.unpack("<" + "h" * (w.getnchannels() * w.getnframes()),
                                                 w.readframes(w.getnframes()))

    def test_reference_peak_matches_qbo(self):
        self.write([14833, -12544, 500, -500, 0])
        result = self.apply()
        self.assertAlmostEqual(result.peak_before_dbfs, -6.88, places=2)
        self.assertAlmostEqual(result.peak_after_dbfs, -3.0, places=3)
        self.assertAlmostEqual(result.gain_db, 3.88, places=2)
        self.assertEqual(result.state, "Normalized")

    def test_very_quiet_audio_gain_is_limited(self):
        self.write([100, -25, 0])
        result = self.apply()
        self.assertEqual(result.gain_db, 6)
        self.assertEqual(result.state, "Gain limited")
        self.assertLessEqual(result.peak_after_dbfs - result.peak_before_dbfs, 6)
        self.assertLess(result.peak_after_dbfs, -3)

    def test_loud_audio_attenuated_including_negative_full_scale(self):
        self.write([-32768, 32767, 0])
        result = self.apply()
        self.assertEqual(result.peak_before_dbfs, 0)
        self.assertEqual(result.gain_db, -3)
        self.assertLessEqual(result.peak_after_dbfs, -3)
        self.assertAlmostEqual(result.peak_after_dbfs, -3, places=3)

    def test_silence_unchanged(self):
        self.write([0] * 100)
        result = self.apply()
        self.assertEqual(result.state, "Silent")
        self.assertIsNone(result.peak_before_dbfs)
        self.assertIsNone(result.peak_after_dbfs)
        self.assertEqual(result.gain_db, 0)
        self.assertEqual(self.read()[1], (0,) * 100)

    def test_zero_boost_still_allows_attenuation(self):
        self.write([1000, -500])
        self.assertEqual(self.apply(maximum=0).gain_db, 0)
        self.assertEqual(self.read()[1], (1000, -500))
        self.write([32767, -30000])
        self.assertLess(self.apply(maximum=0).gain_db, 0)

    def test_stereo_channels_and_duration_preserved_across_chunks(self):
        # Peak is in the second chunk. The same factor must affect both channels.
        samples = [1000, -2000] * 9000 + [12000, -6000]
        self.write(samples, channels=2, rate=16000)
        result = self.apply()
        params, out = self.read()
        self.assertEqual(params.nchannels, 2)
        self.assertEqual(params.framerate, 16000)
        self.assertEqual(params.nframes, 9001)
        self.assertEqual(params.sampwidth, 2)
        factor = 10 ** (result.gain_db / 20)
        self.assertEqual(out[0], int(1000 * factor))
        self.assertEqual(out[-1], int(-6000 * factor))
        self.assertLessEqual(result.peak_after_dbfs, -3)

    def test_invalid_configuration(self):
        for target, maximum in [(0, 6), (-61, 6), (-3, 7), (-3, -1), (math.nan, 6), (-3, math.inf)]:
            with self.subTest(target=target, maximum=maximum):
                with self.assertRaises(ValueError):
                    validate_normalization(target, maximum)

    def test_invalid_wav(self):
        self.write([100, 50], width=1)
        with self.assertRaisesRegex(TTSError, "PCM16"):
            self.apply()
        self.write([])
        with self.assertRaisesRegex(TTSError, "non-empty"):
            self.apply()

    def test_truncated_wav_fails(self):
        self.write([100] * 100)
        self.src.write_bytes(self.src.read_bytes()[:-2])
        with self.assertRaisesRegex(TTSError, "Truncated"):
            self.apply()

    def test_expired_request_never_creates_output(self):
        self.write([100])
        item = TTSRequestItem("test", "fr-FR", time.monotonic() - 0.1)
        with self.assertRaisesRegex(TTSError, "expired"):
            self.apply(item=item)
        self.assertFalse(self.dst.exists())

    def test_shutdown_never_creates_output(self):
        self.write([100])
        self.stop.set()
        with self.assertRaisesRegex(TTSError, "shutting down"):
            self.apply()
        self.assertFalse(self.dst.exists())


if __name__ == "__main__":
    unittest.main()
