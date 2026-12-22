"""Real PCM fixtures and deterministic envelope tests; no ROS or audio device."""
import math
from pathlib import Path
import struct
import tempfile
import threading
import time
import unittest
from unittest.mock import patch
import wave

from qbo_driver.tts_mouth_envelope import EnvelopeConfig, analyze_wav
from qbo_driver.tts_mouth_benchmark import benchmark
from qbo_driver.tts_normalization import normalize_pcm16
from qbo_driver.tts_runtime import TTSError, TTSRequestItem


class EnvelopeTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.path = Path(tmp.name) / "test.wav"

    def write(self, samples, rate=16000, channels=1, width=2):
        with wave.open(str(self.path), "wb") as out:
            out.setnchannels(channels)
            out.setsampwidth(width)
            out.setframerate(rate)
            out.writeframes(struct.pack("<" + ("h" if width == 2 else "B") * len(samples), *samples))

    def windows(self, amplitudes, rate=16000):
        data = []
        for amplitude in amplitudes:
            data.extend([amplitude, -amplitude] * (rate // 50))
        self.write(data, rate)

    def test_silence_and_dc_are_closed(self):
        for value in (0, 1000, -32768):
            self.write([value] * 1280)
            plan = analyze_wav(self.path)
            self.assertTrue(all(f.level == 0 and f.rms_dbfs is None for f in plan.frames))

    def test_five_levels_without_smoothing(self):
        self.windows([0, 400, 1200, 3500, 12000])
        plan = analyze_wav(self.path, EnvelopeConfig(hysteresis_db=0, attack_ms=0, release_ms=0))
        self.assertEqual([f.level for f in plan.frames], list(range(5)))
        self.assertAlmostEqual(plan.frames[-1].rms_dbfs, 20 * math.log10(12000 / 32768))

    def test_attack_release_slew(self):
        self.windows([16000] * 3 + [0] * 4)
        plan = analyze_wav(self.path)
        self.assertEqual([f.target_level for f in plan.frames], [4, 4, 4, 0, 0, 0, 0])
        self.assertEqual([f.level for f in plan.frames], [3, 4, 4, 3, 1, 0, 0])

    def test_hysteresis_near_first_threshold(self):
        db = [-43, -41, -43, -45]
        self.windows([round(32768 * 10 ** (x / 20)) for x in db])
        plan = analyze_wav(self.path, EnvelopeConfig(attack_ms=0, release_ms=0))
        self.assertEqual([f.target_level for f in plan.frames], [0, 1, 1, 0])

    def test_single_frame_spike_reduced(self):
        self.windows([0, 16000, 0, 0, 0])
        report = analyze_wav(self.path).report()
        self.assertLess(report["smoothed"]["max_step"], report["target"]["max_step"])
        self.assertLess(report["smoothed"]["total_variation"], report["target"]["total_variation"])
        self.assertEqual(report["smoothed"]["last_level"], 0)

    def test_partial_window_exact_duration_no_fake_tail(self):
        self.write([12000, -12000] * 325)
        plan = analyze_wav(self.path)
        self.assertEqual([(f.start_sample, f.sample_count) for f in plan.frames], [(0, 640), (640, 10)])
        self.assertEqual(plan.duration_s, 650 / 16000)
        self.assertGreater(plan.frames[-1].level, 0)  # caller must stop at EOF
        self.assertEqual(sum(f.sample_count for f in plan.frames), plan.total_samples)

    def test_nonintegral_rate_no_drift(self):
        rate, count = 11026, 11026 * 3 + 19
        self.write([0] * count, rate)
        plan = analyze_wav(self.path)
        self.assertEqual(len(plan.frames), 76)
        for i, frame in enumerate(plan.frames):
            self.assertEqual(frame.start_sample, i * rate * 40 // 1000)
        self.assertEqual(plan.frames[-1].start_sample + plan.frames[-1].sample_count, count)

    def test_mono_rates_same_levels(self):
        result = []
        for rate in (8000, 16000, 44100, 48000, 96000):
            self.windows([0, 600, 2000, 16000, 0, 0, 0], rate)
            result.append([f.level for f in analyze_wav(self.path).frames])
        self.assertTrue(all(levels == result[0] for levels in result))

    def test_stereo_louder_channel_and_antiphase(self):
        self.write([12000, -12000, -12000, 12000] * 320, channels=2)
        anti = analyze_wav(self.path)
        self.write([12000, 0, -12000, 0] * 320, channels=2)
        one = analyze_wav(self.path)
        self.assertEqual(anti.frames, one.frames)
        self.assertEqual(anti.frames[0].target_level, 4)

    def test_full_scale_negative_sample_safe(self):
        self.write([-32768, 32767] * 320)
        plan = analyze_wav(self.path)
        self.assertTrue(-0.001 < plan.frames[0].rms_dbfs <= 0)

    def test_silent_fractions_sum_and_json_safe(self):
        self.windows([0, 16000, 0])
        report = analyze_wav(self.path).report()
        import json
        json.dumps(report, allow_nan=False)
        self.assertAlmostEqual(sum(report["smoothed"]["level_fraction"]), 1.0)
        self.assertAlmostEqual(sum(report["smoothed"]["level_time_s"]), report["duration_s"])
        self.assertIsNone(report["frames"][0]["rms_dbfs"])

    def test_normalized_file_not_modified(self):
        self.windows([4000, 8000, 0])
        normalized = self.path.with_name("normalized.wav")
        normal = normalize_pcm16(self.path, normalized, -3, 6, threading.Event())
        before = normalized.read_bytes()
        plan = analyze_wav(normalized)
        self.assertEqual(before, normalized.read_bytes())
        self.assertLessEqual(normal.peak_after_dbfs, -3)
        self.assertEqual(plan.total_samples, 1920)

    def test_bad_config(self):
        for kwargs in ({"window_ms": 0}, {"window_ms": 40.1}, {"attack_ms": -1},
                       {"release_ms": math.inf}, {"hysteresis_db": -1},
                       {"thresholds_dbfs": (-40, -40, -25, -10)},
                       {"thresholds_dbfs": (-40, -30, -20, math.nan)},
                       {"hysteresis_db": 6, "thresholds_dbfs": (-40, -36, -24, -16)}):
            with self.subTest(kwargs=kwargs), self.assertRaises(ValueError):
                EnvelopeConfig(**kwargs)

    def test_invalid_wav(self):
        for samples, rate, channels, width in (([], 16000, 1, 2),
                                                ([100], 16000, 1, 1),
                                                ([0, 0, 0], 16000, 3, 2),
                                                ([0], 1000, 1, 2)):
            self.write(samples, rate, channels, width)
            with self.assertRaisesRegex(TTSError, "PCM16"):
                analyze_wav(self.path)
        self.path.write_bytes(b"not a wav")
        with self.assertRaises(TTSError):
            analyze_wav(self.path)

    def test_truncated_wav(self):
        self.windows([400, 2000])
        self.path.write_bytes(self.path.read_bytes()[:-2])
        with self.assertRaisesRegex(TTSError, "Truncated"):
            analyze_wav(self.path)

    def test_partial_trailing_pcm_frame(self):
        self.write([100, -100])
        b = bytearray(self.path.read_bytes())
        struct.pack_into("<I", b, 40, 5)
        struct.pack_into("<I", b, 4, 42)
        self.path.write_bytes(b + b"\x01\x00")  # extra PCM byte + RIFF pad
        with self.assertRaisesRegex(TTSError, "Partial trailing PCM frame"):
            analyze_wav(self.path)

    def test_oversize_header_rejected_before_samples(self):
        self.write([0])
        b = bytearray(self.path.read_bytes())
        struct.pack_into("<I", b, 40, 16000 * 121 * 2)
        struct.pack_into("<I", b, 4, 36 + 16000 * 121 * 2)
        self.path.write_bytes(b)
        with self.assertRaisesRegex(TTSError, "120 s"):
            analyze_wav(self.path)

    def test_cancel_before_and_during(self):
        self.windows([1000] * 3)
        stop = threading.Event()
        item = TTSRequestItem("test", "fr-FR", time.monotonic() - 0.1)
        with self.assertRaisesRegex(TTSError, "expired"):
            analyze_wav(self.path, stop=stop, item=item)
        stop.set()
        with self.assertRaisesRegex(TTSError, "shutting down"):
            analyze_wav(self.path, stop=stop)
        stop.clear()
        from qbo_driver.tts_mouth_envelope import _rms_dbfs
        def cancel(data, channels, count):
            stop.set()
            return _rms_dbfs(data, channels, count)
        with patch("qbo_driver.tts_mouth_envelope._rms_dbfs", side_effect=cancel):
            with self.assertRaisesRegex(TTSError, "shutting down"):
                analyze_wav(self.path, stop=stop)

    def test_benchmark_synthetic_only(self):
        report = benchmark(synthetic_only=True)
        self.assertTrue(report["offline"])
        case = report["cases"][0]
        self.assertEqual(case["case"], "synthetic")
        self.assertEqual(case["smoothed"]["last_level"], 0)
        self.assertLess(case["smoothed"]["total_variation"], case["target"]["total_variation"])

    def test_benchmark_real_pipeline_without_external_tools(self):
        def synthesize(cmd, timeout, stop):
            if cmd[0] == "pico2wave":
                dst = Path(cmd[4])
                self.windows([0, 8000, 12000, 0, 0, 0])
                dst.write_bytes(self.path.read_bytes())
            elif cmd[0] == "sox":
                # Fake conversion only; production benchmark calls actual SoX.
                Path(cmd[-1]).write_bytes(Path(cmd[1]).read_bytes())
            else:
                self.fail("Unexpected subprocess: " + cmd[0])

        with patch("qbo_driver.tts_mouth_benchmark.shutil.which", side_effect=lambda n: n), \
                patch("qbo_driver.tts_mouth_benchmark.run_checked", side_effect=synthesize):
            report = benchmark()
        self.assertEqual(len(report["cases"]), 4)
        for case in report["cases"][1:]:
            self.assertLessEqual(case["normalization"]["peak_after_dbfs"], -3)
            self.assertEqual(case["smoothed"]["last_level"], 0)


if __name__ == "__main__":
    unittest.main()
