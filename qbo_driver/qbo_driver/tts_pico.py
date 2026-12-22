#!/usr/bin/env python3
import os
import re
import json
import shutil
import tempfile
import threading
import queue
import time
from diagnostic_updater import Updater
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor, ExternalShutdownException
from .tts_runtime import (TTSRequestItem, TTSError, ensure_live, run_checked,
                          sink_exists, validate_timeout, wav_duration)

from .tts_normalization import normalize_pcm16, validate_normalization
from .tts_mouth_envelope import analyze_wav, EnvelopeConfig
from .tts_mouth_playback import AnimationPlayback, call_frame, validate_offset

try:
    from qbo_msgs.srv import MouthAnimationFrame
except ImportError:
    MouthAnimationFrame = None

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from ament_index_python.packages import get_package_share_directory

from std_msgs.msg import Bool
from std_msgs.msg import String

try:
    from qbo_msgs.srv import Text2Speach  # <-- à adapter si nécessaire
except Exception:
    Text2Speach = None  # on gère l'erreur au runtime

class PicoTTSNode(Node):
    def __init__(self):
        super().__init__("talk_pico")

        if Text2Speach is None:
            raise RuntimeError(
                "Impossible d'importer le service Text2Speach. "
                "Modifiez l'import dans talk_pico.py pour pointer vers votre package."
            )

        # --------------------
        # Paramètres
        # --------------------
        self.declare_parameter("service_name", "/qbo_driver/say_to_TTS")
        self.declare_parameter("tts_active_topic", "/tts_active")

        self.declare_parameter("default_lang", "fr-FR")      # pico: fr-FR / en-US (selon installation)
        self.declare_parameter("allow_dynamic_lang", True)   # si le service a un champ langue (optionnel)

        self.declare_parameter("audio_backend", "pulse")     # "pulse" ou "alsa"
        self.declare_parameter("pulse_device", "")           # ex: "alsa_output.pci-0000_00_1f.3.analog-stereo"
        self.declare_parameter("force_default_pulse_sink", True)  # force pactl set-default-sink au demarrage
        self.declare_parameter("alsa_device", "default")     # ex: "hw:0,0" ou "default"

        self.declare_parameter("audio_playback_volume", 80)
        self.volume = int(self.get_parameter("audio_playback_volume").value)
        self.declare_parameter("audio_normalization_enabled", True)
        self.declare_parameter("audio_normalization_peak_db", -3.0)
        self.declare_parameter("audio_normalization_max_gain_db", 6.0)
        self._normalization_settings()
        self.declare_parameter("mouth_animation_enabled", False)
        self.declare_parameter("mouth_animation_service", "/qbo_arduqbo/mouth_ctrl/animation_frame")
        self.declare_parameter("mouth_animation_offset_ms", 200.0)
        self.declare_parameter("mouth_animation_attack_ms", 80.0)
        self.declare_parameter("mouth_animation_release_ms", 180.0)


        self.declare_parameter("sample_rate_hz", 16000)      # cible 16 kHz
        self.declare_parameter("force_mono", True)

        self.declare_parameter("block_on_call", True)        # service synchrone (attend fin lecture)
        self.declare_parameter("queue_size", 30)

        for name, value in (("pulse_timeout_s", 3.0), ("synthesis_timeout_s", 10.0),
                            ("conversion_timeout_s", 10.0), ("playback_margin_s", 5.0),
                            ("request_timeout_s", 120.0)):
            self.declare_parameter(name, value)
            validate_timeout(float(self.get_parameter(name).value))
        qsize = int(self.get_parameter("queue_size").value)
        if qsize <= 0 or not 0 <= self.volume <= 150:
            raise ValueError("Invalid TTS queue_size or volume")
        self._stop = threading.Event()
        self._q = queue.Queue(maxsize=qsize)
        self._accept_lock = threading.Lock()
        self._metrics_lock = threading.Lock()
        self._metrics = dict(active=False, accepted=0, completed=0, failed=0,
                             rejected=0, last_result="Not yet used",
                             last_failed=False, queue_full=False,
                             volume_error="", synth_s=0.0, playback_s=0.0,
                             normalization_state="Not yet used", peak_before=None,
                             peak_after=None, normalization_gain=None, mouth_state="Not yet used",
                             mouth_error="", mouth_analysis_s=0.0,
                             mouth_frames=0, mouth_skipped=0, mouth_expected=0,
                          mouth_not_sent=0, mouth_end="Not needed")
        self._service_group = MutuallyExclusiveCallbackGroup()
        self._volume_group = MutuallyExclusiveCallbackGroup()
        self._mouth_group = MutuallyExclusiveCallbackGroup()
        self._mouth_client = None
        if MouthAnimationFrame is not None:
            self._mouth_client = self.create_client(
                MouthAnimationFrame, self.get_parameter("mouth_animation_service").value,
                callback_group=self._mouth_group)

        # 1️⃣ Déclarer le paramètre AVANT tout accès
        self.declare_parameter("pronunciation_file", "")

        # 2️⃣ Lire la valeur
        file_param = self.get_parameter("pronunciation_file").value

        self.pronunciation_map = {}

        if not file_param:
            self.get_logger().warn("Paramètre pronunciation_file non défini.")
        else:
            # 3️⃣ Résolution chemin package si relatif
            pkg_share = get_package_share_directory("qbo_driver")

            if not os.path.isabs(file_param):
                file_path = os.path.join(pkg_share, file_param)
            else:
                file_path = file_param

            # 4️⃣ Chargement JSON
            if os.path.exists(file_path):
                try:
                    with open(file_path, "r", encoding="utf-8") as f:
                        mapping = json.load(f)
                    if not isinstance(mapping, dict) or not all(isinstance(k, str) and isinstance(v, str) for k, v in mapping.items()):
                        raise ValueError("Invalid pronunciation map")
                    self.pronunciation_map = mapping

                    self.get_logger().info(
                        f"Pronunciation map chargé: {len(self.pronunciation_map)} entrées"
                    )

                except Exception as e:
                    self.get_logger().error(
                        f"Erreur chargement pronunciation map: {e}"
                    )
            else:
                self.get_logger().warn(
                    f"Fichier pronunciation_map introuvable: {file_path}"
                )

        # --------------------
        # Publisher /tts_active (latched)
        # --------------------
        qos = QoSProfile(depth=1)
        qos.reliability = ReliabilityPolicy.RELIABLE
        qos.durability = DurabilityPolicy.TRANSIENT_LOCAL  # “latched”
        topic = self.get_parameter("tts_active_topic").value
        self.tts_active_pub = self.create_publisher(Bool, topic, qos)
        self._publish_tts_active(False)

        # --------------------
        # Service
        # --------------------
        srv_name = self.get_parameter("service_name").value
        self.srv = self.create_service(Text2Speach, srv_name, self._on_say_request,
                                       callback_group=self._service_group)

        # --------------------
        # Vérifs binaires
        # --------------------
        self._bin_pico2wave = shutil.which("pico2wave")
        self._bin_sox = shutil.which("sox")
        self._bin_paplay = shutil.which("paplay")
        self._bin_aplay = shutil.which("aplay")
        self._bin_pactl = shutil.which("pactl")

        self.pulseaudio_sink = str(self.get_parameter("pulse_device").value).strip()
        self._configure_audio()
        if not self._bin_sox:
            self.get_logger().warn("SoX unavailable; native WAV will be used")
        if not self._bin_paplay and self.get_parameter("audio_backend").value == "pulse":
            self.get_logger().warn("paplay unavailable; ALSA fallback")
        self._updater = Updater(self)
        self._updater.setHardwareID("PicoTTS")
        self._updater.add("TTS Status", self._diagnostic)
        self._worker = threading.Thread(target=self._worker_loop, daemon=True)
        self._worker.start()
        self.create_subscription(String, "/system_out_volume",
                                 self.out_volume_callback, 10,
                                 callback_group=self._volume_group)
        self.get_logger().info(f"PicoTTS prêt. Service: {srv_name}, /tts_active: {topic}")

    def _timeout(self, name):
        return validate_timeout(float(self.get_parameter(name).value))

    def _normalization_settings(self):
        enabled, target, maximum = (p.value for p in self.get_parameters([
            "audio_normalization_enabled", "audio_normalization_peak_db",
            "audio_normalization_max_gain_db"]))
        validate_normalization(target, maximum)
        return enabled, target, maximum

    def _set_metrics(self, **values):
        with self._metrics_lock:
            self._metrics.update(values)

    def _pulse(self, args, item=None):
        if not self._bin_pactl:
            raise TTSError("pactl unavailable")
        return run_checked([self._bin_pactl, *args], self._timeout("pulse_timeout_s"),
                           self._stop, item)

    def _resolve_sink(self, item=None):
        configured = str(self.get_parameter("pulse_device").value).strip()
        sink = configured or self._pulse(["get-default-sink"], item).strip()
        if not sink or not sink_exists(self._pulse(["list", "short", "sinks"], item), sink):
            raise TTSError(f"Pulse sink unavailable: {sink}")
        return sink

    def _backend(self):
        backend = str(self.get_parameter("audio_backend").value).lower().strip()
        if backend == "pulse" and not self._bin_paplay:
            backend = "alsa"
        if backend not in ("pulse", "alsa"):
            raise TTSError(f"Unknown audio backend: {backend}")
        if not (self._bin_paplay if backend == "pulse" else self._bin_aplay):
            raise TTSError(f"{backend} playback tool unavailable")
        return backend

    def _configure_audio(self):
        try:
            if self._backend() == "pulse":
                self.pulseaudio_sink = self._resolve_sink()
                if (self.get_parameter("force_default_pulse_sink").value
                        and self.get_parameter("pulse_device").value):
                    self._pulse(["set-default-sink", self.pulseaudio_sink])
                self._apply_volume()
        except Exception as exc:
            self._set_metrics(volume_error=str(exc))
            self.get_logger().warn(f"Audio setup: {exc}")

    def _diagnostic(self, stat):
        with self._metrics_lock:
            m = dict(self._metrics)
        level, message = 0, "OK"
        try:
            backend = self._backend()
            if not self._bin_pico2wave:
                raise TTSError("pico2wave unavailable")
            if backend == "pulse" and not self._bin_pactl:
                raise TTSError("pactl unavailable")
        except TTSError as exc:
            backend = "Unavailable"
            level, message = 2, str(exc)
        if m["last_failed"]:
            level, message = 2, m["last_result"]
        elif level == 0 and (m["volume_error"] or m["queue_full"] or not self._bin_sox):
            level, message = 1, m["volume_error"] or ("Queue full" if m["queue_full"] else "SoX unavailable; native WAV")
        if level == 0 and m.get("mouth_error"):
            level, message = 1, "Mouth animation degraded (audio independent)"
        stat.summary(bytes((level,)), message)
        for key, value in (
            ("Engine", "PicoTTS"), ("Language", self.get_parameter("default_lang").value),
            ("Backend", backend), ("Pulse sink", self.pulseaudio_sink or "n/a"),
            ("Volume requested %", self.volume), ("Volume error", m["volume_error"] or "None"),
            ("Active", m["active"]), ("Queue depth", self._q.qsize()),
            ("Accepted", m["accepted"]), ("Completed", m["completed"]),
            ("Failed", m["failed"]), ("Rejected", m["rejected"]),
            ("Last result", m["last_result"]), ("Synthesis s", round(m["synth_s"], 3)),
            ("Normalization enabled", self.get_parameter("audio_normalization_enabled").value),
            ("Normalization state", m["normalization_state"]),
            ("Audio Peak Before dBFS", "n/a" if m["peak_before"] is None else round(m["peak_before"], 2)),
            ("Audio Peak After dBFS", "n/a" if m["peak_after"] is None else round(m["peak_after"], 2)),
            ("Normalization Gain dB", "n/a" if m["normalization_gain"] is None else round(m["normalization_gain"], 2)),
            ("Playback s", round(m["playback_s"], 3)),
            ("Mouth animation enabled", self.get_parameter("mouth_animation_enabled").value),
            ("Mouth animation state", m["mouth_state"]),
            ("Mouth animation error", m["mouth_error"] or "None"),
            ("Mouth analysis ms", round(m["mouth_analysis_s"] * 1000, 2)),
            ("Mouth frames acknowledged", m["mouth_frames"]),
            ("Mouth frames skipped", m["mouth_skipped"]),
            ("Mouth frames expected", m["mouth_expected"]),
            ("Mouth frames not sent or not acknowledged", m["mouth_not_sent"]),
            ("Mouth END", m["mouth_end"]),
            ("Mouth offset ms", self.get_parameter("mouth_animation_offset_ms").value),
            ("Mouth attack ms", self.get_parameter("mouth_animation_attack_ms").value),
            ("Mouth release ms", self.get_parameter("mouth_animation_release_ms").value),
        ):
            stat.add(key, str(value))
        return stat

    # --------------------
    # Utils
    # --------------------
    def _publish_tts_active(self, active: bool):
        msg = Bool()
        msg.data = active
        self._set_metrics(active=active)
        self.tts_active_pub.publish(msg)

    def _sanitize_text(self, text: str) -> str:
        # Nettoyage minimal et déterministe
        t = text.strip()
        t = re.sub(r"\s+", " ", t)
        return t

    def apply_pronunciation_map(self, text: str) -> str:
        if not self.pronunciation_map:
            return text

        items = sorted(
            self.pronunciation_map.items(),
            key=lambda kv: len(kv[0]),
            reverse=True
        )

        for k, v in items:
            pattern = r"\b" + re.escape(k) + r"\b"
            text = re.sub(pattern, v, text)

        return text

    def normalize_symbols(self, text: str) -> str:
        """
        Normalise symboles techniques avant TTS.
        Stable et déterministe.
        """

        replacements = {
            "°C": " degrés",
            "°c": " degrés",
            "%": " pourcent",
            "kg.cm": " kilogramme centimètre",
            "rpm": " tours par minute",
            "V": " volts",
            "W": " watts",
            "A": " ampères",
        }

        for k, v in replacements.items():
            text = text.replace(k, v)

        return text

    def normalize_numbers(self, text: str) -> str:
        """
        Gestion simple et robuste des nombres techniques.
        """

        # 30:1 → 30 pour 1
        text = re.sub(r"(\d+):(\d+)", r"\1 pour \2", text)

        # Décimales 12.5 → 12 virgule 5
        text = re.sub(r"(\d+)\.(\d+)", r"\1 virgule \2", text)

        # IP → lecture chiffre par chiffre
        def ip_replacer(match):
            ip = match.group(0)
            parts = ip.split(".")
            return " point ".join(" ".join(list(p)) for p in parts)

        text = re.sub(r"\b\d+\.\d+\.\d+\.\d+\b", ip_replacer, text)

        return text

    def preprocess_text(self, text: str) -> str:
        """
        Pipeline de normalisation complète.
        Ordre IMPORTANT.
        """

        text = text.strip()

        text = self.normalize_symbols(text)
        text = self.normalize_numbers(text)
        text = self.apply_pronunciation_map(text)

        # Nettoyage espaces multiples
        text = re.sub(r"\s+", " ", text)

        return text

    def _pick_lang(self, request) -> str:
        default_lang = self.get_parameter("default_lang").value
        allow_dynamic = bool(self.get_parameter("allow_dynamic_lang").value)

        # Si votre service possède un champ langue (ex: request.lang), on l’utilise.
        # Sinon, on reste sur default_lang.
        if allow_dynamic and hasattr(request, "lang") and isinstance(getattr(request, "lang"), str):
            lang = getattr(request, "lang").strip()
            if lang:
                return lang
        return default_lang

    def out_volume_callback(self, msg: String):
        try:
            vol = int((msg.data or "").strip().replace("%", ""))
            if not 0 <= vol <= 150:
                raise ValueError("Volume out of range")
            self.volume = vol
            self._apply_volume()
        except ValueError as exc:
            self.get_logger().warn(f"Volume invalide: {exc}")

    def _apply_volume(self):
        try:
            if self._backend() != "pulse":
                raise TTSError("Pulse sink volume not applicable to ALSA")
            sink = self._resolve_sink()
            self._pulse(["set-sink-volume", sink, f"{self.volume}%"])
            self.pulseaudio_sink = sink
            self._set_metrics(volume_error="")
        except Exception as exc:
            self._set_metrics(volume_error=str(exc))
            self.get_logger().warn(f"Volume non appliqué : {exc}")

    def _on_say_request(self, request, response):
        text = self._sanitize_text(str(request.sentence))
        response.success = False
        if not text:
            response.success = not self._stop.is_set()
            return response
        item = TTSRequestItem(text, self._pick_lang(request),
                              time.monotonic() + self._timeout("request_timeout_s"))
        with self._accept_lock:
            if self._stop.is_set():
                return response
            try:
                self._q.put_nowait(item)
            except queue.Full:
                with self._metrics_lock:
                    self._metrics["rejected"] += 1
                    self._metrics["queue_full"] = True
                self.get_logger().warn("TTS queue full")
                return response
            with self._metrics_lock:
                self._metrics["accepted"] += 1
                self._metrics["queue_full"] = False
        if not self.get_parameter("block_on_call").value:
            response.success = True  # acceptance, not playback result
            return response
        if not item.done.wait(max(0.0, item.deadline - time.monotonic())):
            item.cancel.set()
            # Worker polls cancellation every 100 ms; do not wait indefinitely.
            item.done.wait(1.0)
            return response
        response.success = item.ok
        return response

    def _finish_item(self, item, ok, message):
        with self._metrics_lock:
            self._metrics["completed" if ok else "failed"] += 1
            self._metrics.update(last_failed=not ok, last_result=message)
        item.finish(ok, message)

    def _worker_loop(self):
        while not self._stop.is_set():
            try:
                item = self._q.get(timeout=0.1)
            except queue.Empty:
                continue
            try:
                self._process_item(item)
                self._finish_item(item, True, "OK")
            except Exception as exc:
                self._finish_item(item, False, str(exc))
                self.get_logger().error(f"TTS: {exc}")
            finally:
                self._q.task_done()

    def _prepare_mouth(self, wav, item):
        self._set_metrics(mouth_state="Disabled", mouth_error="", mouth_analysis_s=0.0,
                          mouth_frames=0, mouth_skipped=0, mouth_expected=0,
                          mouth_not_sent=0, mouth_end="Not needed")
        if not self.get_parameter("mouth_animation_enabled").value:
            return None
        try:
            if self._mouth_client is None or not self._mouth_client.service_is_ready():
                raise RuntimeError("animation service unavailable")
            offset = self.get_parameter("mouth_animation_offset_ms").value
            validate_offset(offset)
            config = EnvelopeConfig(
                attack_ms=self.get_parameter("mouth_animation_attack_ms").value,
                release_ms=self.get_parameter("mouth_animation_release_ms").value)
            start = time.monotonic()
            envelope = analyze_wav(wav, config, self._stop, item)
            self._set_metrics(mouth_state="Prepared", mouth_analysis_s=time.monotonic()-start)

            def request(op, session, level, cancel):
                msg = MouthAnimationFrame.Request()
                msg.operation, msg.session_id = op, session
                msg.stamp_ns, msg.level = time.monotonic_ns(), level
                call_frame(self._mouth_client, msg, cancel)

            return AnimationPlayback(
                envelope, request, self._set_metrics, offset,
                cancelled=lambda: (self._stop.is_set() or item.cancel.is_set()
                                   or time.monotonic() >= item.deadline))
        except Exception as exc:
            self._set_metrics(mouth_state="Unavailable", mouth_error=str(exc))
            return None

    def _process_item(self, item):
        self._set_metrics(synth_s=0.0, playback_s=0.0,
                          normalization_state="Not reached", peak_before=None,
                          peak_after=None, normalization_gain=None,
                          mouth_state="Not reached", mouth_error="", mouth_analysis_s=0.0,
                          mouth_frames=0, mouth_skipped=0, mouth_expected=0,
                          mouth_not_sent=0, mouth_end="Not needed")
        ensure_live(self._stop, item)
        if not self._bin_pico2wave:
            raise TTSError("pico2wave unavailable")
        backend = self._backend()

        def run(cmd, limit):
            return run_checked(cmd, limit, self._stop, item)

        with tempfile.TemporaryDirectory(prefix="pico_tts_") as tmpdir:
            text = self.preprocess_text(item.text)
            wav = os.path.join(tmpdir, "tts.wav")
            start = time.monotonic()
            try:
                run([self._bin_pico2wave, "-l", item.lang, "-w", wav, text],
                    self._timeout("synthesis_timeout_s"))
                if self._bin_sox:
                    converted = os.path.join(tmpdir, "tts_final.wav")
                    run([self._bin_sox, wav, "-r", "48000", converted],
                        self._timeout("conversion_timeout_s"))
                    wav = converted
                enabled, target, maximum = self._normalization_settings()
                if enabled:
                    normalized = os.path.join(tmpdir, "tts_normalized.wav")
                    try:
                        result = normalize_pcm16(wav, normalized, target, maximum,
                                                 self._stop, item)
                    except Exception:
                        self._set_metrics(normalization_state="Failed")
                        raise
                    self._set_metrics(normalization_state=result.state,
                                      peak_before=result.peak_before_dbfs,
                                      peak_after=result.peak_after_dbfs,
                                      normalization_gain=result.gain_db)
                    wav = normalized
                else:
                    self._set_metrics(normalization_state="Disabled", normalization_gain=0.0)
                duration = wav_duration(wav)
            finally:
                self._set_metrics(synth_s=time.monotonic() - start)
            if backend == "pulse":
                sink = self._resolve_sink(item)
                self.pulseaudio_sink = sink
                cmd = [self._bin_paplay, "--device", sink, wav]
            else:
                cmd = [self._bin_aplay, "-D", self.get_parameter("alsa_device").value or "default", wav]
            animation = self._prepare_mouth(wav, item)
            ensure_live(self._stop, item)
            start = time.monotonic()
            try:
                self._publish_tts_active(True)
                if animation is None:
                    run(cmd, duration + self._timeout("playback_margin_s"))
                else:
                    def start_visual():
                        try:
                            animation.start()
                        except Exception as exc:
                            self._set_metrics(mouth_state="Failed", mouth_error=str(exc))
                    run_checked(cmd, duration + self._timeout("playback_margin_s"),
                                self._stop, item, on_started=start_visual)
            except Exception:
                if animation is not None:
                    animation.interrupted = True
                raise
            finally:
                self._set_metrics(playback_s=time.monotonic() - start)
                # Stop scheduling immediately, then release Listen inhibition
                # independently of the bounded visual cleanup ACK.
                if animation is not None:
                    animation.stop.set()
                    if animation.thread is None:
                        self._set_metrics(mouth_state="Not started")
                try:
                    self._publish_tts_active(False)
                except Exception:
                    if not self._stop.is_set() and rclpy.ok():
                        raise
                finally:
                    if animation is not None:
                        try:
                            animation.finish()
                        except Exception as exc:
                            self._set_metrics(mouth_state="Failed", mouth_error=str(exc))

    def stop_worker(self):
        with self._accept_lock:
            self._stop.set()
            while True:
                try:
                    item = self._q.get_nowait()
                except queue.Empty:
                    break
                self._finish_item(item, False, "TTS shutting down")
                self._q.task_done()
        self._worker.join()

    def destroy_node(self):
        self.stop_worker()
        return super().destroy_node()


def main():
    rclpy.init()
    node = None
    executor = MultiThreadedExecutor(num_threads=3)
    try:
        node = PicoTTSNode()
        executor.add_node(node)
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.stop_worker()
        executor.shutdown()
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
