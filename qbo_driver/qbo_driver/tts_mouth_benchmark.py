"""Offline envelope benchmark; never plays audio or commands the robot."""
from array import array
from dataclasses import asdict
import argparse
import json
from pathlib import Path
import shutil
import sys
import tempfile
import threading
import time
import wave

from .tts_mouth_envelope import EnvelopeConfig, analyze_wav
from .tts_normalization import normalize_pcm16
from .tts_runtime import TTSError, run_checked

PHRASES = (
    "Bonjour Sylvain. Je suis heureux de te retrouver.",
    "Un, deux, trois. Je peux parler doucement, puis reprendre la conversation.",
    "Attention, ma batterie est faible. Je dois retourner vers ma station de recharge.",
)


def synthetic(path, rate=48000):
    """Known levels, gaps, one-frame spikes and a long silence for review."""
    samples = array("h")
    for amplitude, windows in ((0, 5), (600, 5), (2000, 5), (6000, 5),
                               (16000, 5), (0, 6), (16000, 1),
                               (0, 1), (16000, 1), (0, 10)):
        samples.extend(array("h", (amplitude, -amplitude)) * (rate // 50 * windows))
    if sys.byteorder != "little":
        samples.byteswap()
    with wave.open(str(path), "wb") as out:
        out.setnchannels(1)
        out.setsampwidth(2)
        out.setframerate(rate)
        out.writeframes(samples.tobytes())


def benchmark(config=EnvelopeConfig(), synthetic_only=False, include_frames=True):
    stop = threading.Event()
    cases = []
    with tempfile.TemporaryDirectory(prefix="qbo_mouth_bench_") as temporary:
        root = Path(temporary)

        def evaluate(name, source, normalization=None, sentence=None):
            start = time.perf_counter()
            envelope = analyze_wav(source, config, stop)
            elapsed = time.perf_counter() - start
            data = envelope.report(include_frames)
            data.update(case=name, analysis_s=elapsed,
                        analysis_over_audio=elapsed / envelope.duration_s)
            if normalization is not None:
                data["normalization"] = asdict(normalization)
            if sentence is not None:
                data["sentence"] = sentence
            cases.append(data)

        src = root / "synthetic.wav"
        synthetic(src)
        evaluate("synthetic", src)
        if not synthetic_only:
            pico = shutil.which("pico2wave")
            if pico is None:
                raise TTSError("pico2wave unavailable; use --synthetic-only for offline synthetic benchmark")
            sox = shutil.which("sox")
            for index, sentence in enumerate(PHRASES, 1):
                source = root / f"pico_{index}.wav"
                run_checked([pico, "-l", "fr-FR", "-w", str(source), sentence], 10.0, stop)
                if sox:
                    converted = root / f"pico_{index}_48k.wav"
                    run_checked([sox, str(source), "-r", "48000", str(converted)], 10.0, stop)
                    source = converted
                normalized = root / f"pico_{index}_normalized.wav"
                norm = normalize_pcm16(source, normalized, -3.0, 6.0, stop)
                evaluate(f"pico_{index}", normalized, norm, sentence)
    return {
        "schema": 1,
        "offline": True,
        "synthetic_only": synthetic_only,
        "cases": cases,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--synthetic-only", action="store_true")
    parser.add_argument("--summary-only", action="store_true")
    parser.add_argument("--json", action="store_true", help="Write full JSON report to stdout")
    args = parser.parse_args()
    try:
        report = benchmark(synthetic_only=args.synthetic_only,
                           include_frames=args.json and not args.summary_only)
    except (TTSError, ValueError) as exc:
        parser.exit(1, f"ERROR: {exc}\n")
    if args.json:
        print(json.dumps(report, indent=2, allow_nan=False))
    else:
        for case in report["cases"]:
            tgt, smooth = case["target"], case["smoothed"]
            print(f"{case['case']}: {case['duration_s']:.3f}s | "
                  f"{case['sample_rate_hz']} Hz | frames={case['frame_count']} | "
                  f"analysis={case['analysis_s']*1000:.2f}ms")
            print("  level %:", " ".join(f"{i}={v*100:.1f}" for i, v in
                                          enumerate(smooth["level_fraction"])))
            print(f"  total variation {tgt['total_variation']} -> {smooth['total_variation']} | "
                  f"maximum step {tgt['max_step']} -> {smooth['max_step']} | "
                  f"last level {smooth['last_level']}")


if __name__ == "__main__":
    main()
