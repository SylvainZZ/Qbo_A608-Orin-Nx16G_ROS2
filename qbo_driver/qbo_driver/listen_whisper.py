import queue
import re
import subprocess
import threading
import time

import numpy as np
import math
import sounddevice as sd
import webrtcvad
from faster_whisper.transcribe import WhisperModel

import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from std_msgs.msg import Bool
from qbo_msgs.msg import ListenResult
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy

from qbo_driver.listen_segmentation import (
    Segmenter, TTSGate, reject_reason, diagnostic_health, valid_ratio,
)

FIXED_SR = 16000

def clamp01(x: float) -> float:
    return 0.0 if x < 0.0 else 1.0 if x > 1.0 else x

def logprob_to_conf(avg_logprob: float) -> float:
    """
    avg_logprob ~ [-2.0 .. -0.1]
    Sigmoid centrée autour de -1.0.
    -1.0 => ~0.5
    -0.5 => ~0.82
    -0.2 => ~0.93
    -1.5 => ~0.18
    """
    x = float(avg_logprob)
    k = 3.0   # pente (plus grand = plus tranché)
    x0 = -1.0 # centre
    if not math.isfinite(x):
        return 0.0
    return clamp01(1.0 / (1.0 + math.exp(max(-700.0, min(700.0, -k * (x - x0))))))

def segment_confidence(seg, debug: bool = False, logger=None) -> float:
    """
    Combine plusieurs signaux si présents.
    """
    conf = 0.6
    # base : avg_logprob
    if hasattr(seg, "avg_logprob") and seg.avg_logprob is not None:
        conf = logprob_to_conf(float(seg.avg_logprob))

    # pénalise si "no_speech_prob" est élevé (si dispo)
    if hasattr(seg, "no_speech_prob") and seg.no_speech_prob is not None:
        ns = float(seg.no_speech_prob)  # 0..1
        # pénalité douce (pas trop violente)
        conf *= (1.0 - 0.7 * clamp01(ns))

    # pénalise si compression_ratio trop haut (hallucination possible)
    if hasattr(seg, "compression_ratio") and seg.compression_ratio is not None:
        cr = float(seg.compression_ratio)
        # Whisper recommande souvent de se méfier quand cr > ~2.4
        if cr > 2.4:
            conf *= 0.5
        elif cr > 2.0:
            conf *= 0.8
    if debug and logger is not None:
        logger.debug(
            "seg avg_logprob=%s no_speech_prob=%s compression_ratio=%s => conf=%.3f"
            % (
                getattr(seg, "avg_logprob", None),
                getattr(seg, "no_speech_prob", None),
                getattr(seg, "compression_ratio", None),
                conf,
            )
        )

    return clamp01(conf)

def aggregate_confidence(confs: list[float]) -> float:
    """
    Agrégation simple : moyenne pondérée (ici moyenne).
    Tu peux aussi prendre min(confs) si tu veux être conservateur.
    """
    if not confs:
        return 0.0
    return float(sum(confs) / len(confs))

def get_default_input_info():
    """Récupère l'index et le nom du device par défaut du système."""
    d = sd.query_devices(kind="input")
    devs = sd.query_devices()
    for i, di in enumerate(devs):
        if di["name"] == d["name"] and di.get("max_input_channels", 0) > 0:
            return i, di["name"]
    return None, None

def get_alsa_default_device():
    """
    Trouve le device ALSA "default".
    Ce device est automatiquement routé par PulseAudio vers la source configurée.
    Retourne (index, nom) ou (None, None) si introuvable.
    """
    devs = sd.query_devices()
    hostapis = sd.query_hostapis()

    # Trouver l'index de l'API ALSA
    alsa_api_idx = None
    for idx, api in enumerate(hostapis):
        if api["name"].upper() == "ALSA":
            alsa_api_idx = idx
            break

    if alsa_api_idx is None:
        return None, None

    # Chercher le device "default" de l'API ALSA
    for i, d in enumerate(devs):
        if d["hostapi"] == alsa_api_idx:
            if d.get("max_input_channels", 0) > 0:
                if d["name"].lower() == "default":
                    return i, d["name"]

    return None, None

def configure_pulseaudio_source(pattern: str, logger=None, required=False):
    """
    Configure une source audio PulseAudio comme source par défaut.

    Args:
        pattern: Pattern à chercher dans le nom de la source (ex: "reSpeaker_XVF3800", "Seeed")
        logger: Logger pour les messages
        required: Si True, lève une exception si la source n'est pas trouvée

    Returns:
        Le nom complet de la source PulseAudio si succès, None sinon.

    Raises:
        RuntimeError: Si required=True et la source n'est pas trouvée
    """
    try:
        # Lister les sources
        result = subprocess.run(
            ["pactl", "list", "short", "sources"],
            capture_output=True,
            text=True,
            check=True,
            timeout=5
        )

        if logger:
            logger.info(f"🔍 Recherche d'une source contenant: '{pattern}'")

        # Chercher la source avec le pattern
        matching_source = None
        pattern_lower = pattern.lower()

        for line in result.stdout.splitlines():
            # Format: INDEX NAME MODULE FORMAT CHANNELS SAMPLE_RATE STATE
            parts = line.split()
            if len(parts) >= 2:
                source_name = parts[1]
                source_name_lower = source_name.lower()

                # Filtrer les sources qui ne sont PAS des inputs
                # Exclure les .monitor (sorties) et privilégier alsa_input
                if ".monitor" in source_name_lower:
                    continue  # Skip les monitors (outputs)

                # Chercher le pattern dans le nom (case-insensitive)
                if pattern_lower in source_name_lower:
                    matching_source = source_name
                    if logger:
                        logger.info(f"  ✓ Source trouvée: {source_name}")
                    break

        if not matching_source:
            error_msg = f"Source audio contenant '{pattern}' non trouvée dans PulseAudio"
            if logger:
                logger.error(f"❌ {error_msg}")
                logger.info("Sources disponibles:")
                for line in result.stdout.splitlines():
                    parts = line.split()
                    if len(parts) >= 2:
                        logger.info(f"  - {parts[1]}")

            if required:
                raise RuntimeError(error_msg)
            return None

        # Configurer comme source par défaut
        if logger:
            logger.info(f"⚙️  Configuration de la source par défaut...")

        subprocess.run(
            ["pactl", "set-default-source", matching_source],
            check=True,
            timeout=5,
            capture_output=True
        )

        # Vérifier
        result_info = subprocess.run(
            ["pactl", "info"],
            capture_output=True,
            text=True,
            check=True,
            timeout=5
        )

        for line in result_info.stdout.splitlines():
            if "Default Source" in line:
                current_source = line.split(":")[-1].strip()
                if current_source == matching_source:
                    if logger:
                        logger.info(f"✅ Source configurée: {matching_source}")
                    return matching_source
                else:
                    error_msg = f"Échec de configuration. Source actuelle: {current_source}"
                    if logger:
                        logger.error(f"❌ {error_msg}")
                    if required:
                        raise RuntimeError(error_msg)
                    return None

        return matching_source

    except subprocess.TimeoutExpired:
        error_msg = "Timeout lors de l'exécution de pactl"
        if logger:
            logger.error(f"❌ {error_msg}")
        if required:
            raise RuntimeError(error_msg)
        return None

    except subprocess.CalledProcessError as e:
        error_msg = f"Erreur pactl: {e}"
        if logger:
            logger.error(f"❌ {error_msg}")
        if required:
            raise RuntimeError(error_msg)
        return None

    except FileNotFoundError:
        error_msg = "pactl non disponible (PulseAudio non installé?)"
        if logger:
            logger.error(f"❌ {error_msg}")
        if required:
            raise RuntimeError(error_msg)
        return None

    except Exception as e:
        error_msg = f"Erreur inattendue: {e}"
        if logger:
            logger.error(f"❌ {error_msg}")
        if required:
            raise RuntimeError(error_msg)
        return None

class ListenNode(Node):
    def __init__(self):
        super().__init__("qbo_listen")

        # ---- Params (simplifiés) ----
        self.declare_parameter("pulseaudio_source_pattern", "reSpeaker_XVF3800")  # pattern pour trouver la source dans pactl (ex: "reSpeaker", "XVF3800", "Seeed") - laissez vide pour utiliser le device par défaut du système
        self.declare_parameter("asr_channel_index", 1)
        self.declare_parameter("audio_channels_opened", 2)  # nombre de canaux effectivement ouverts sur le device (ex: Jabra envoie du stéréo même si on veut du mono, donc on ouvre 2 canaux et on sélectionne ensuite)
        self.declare_parameter("sample_rate", FIXED_SR)  # immuable (on vérifie)
        self.declare_parameter("frame_ms", 20)  # 10 ou 20ms conseillé
        self.declare_parameter("vad_enabled", True)
        self.declare_parameter("vad_mode", 2)  # 0..3 (3 = plus agressif)
        self.declare_parameter("silence_frames_end", 20)  # silence pour clore une utterance (20*20ms=400ms)
        self.declare_parameter("hard_stop_frames", 40)  # silence OBLIGATOIRE après timeout (40*20ms=800ms)
        self.declare_parameter("pre_roll_frames", 15)  # contexte avant détection (frames)
        self.declare_parameter("min_utt_ms", 300)  # durée minimale (réduit pour phrases courtes)
        self.declare_parameter("tts_ignore_ms", 500)  # ignore window après fin TTS
        self.declare_parameter("max_utt_ms", 10000)  # timeout souple (attendra hard_stop si parole continue)
        self.declare_parameter("min_speech_ratio", 0.15)

        self.declare_parameter("system_lang", "fr")
        self.declare_parameter("whisper_model", "small")
        self.declare_parameter("whisper_device", "cuda")
        self.declare_parameter("debug_segment_metrics", False)
        self.declare_parameter("min_confidence", 0.5)  # 0.0..1.0

        sr = int(self.get_parameter("sample_rate").value)
        self.asr_channel_index = int(self.get_parameter("asr_channel_index").value)
        self.input_channels_opened = int(self.get_parameter("audio_channels_opened").value)
        self.frame_ms = int(self.get_parameter("frame_ms").value)

        if self.input_channels_opened < 1:
            self.get_logger().warning("audio_channels_opened < 1. Forçage à 1.")
            self.input_channels_opened = 1

        if self.asr_channel_index < 0 or self.asr_channel_index >= self.input_channels_opened:
            self.get_logger().warning(
                f"asr_channel_index={self.asr_channel_index} invalide pour {self.input_channels_opened} canaux. Forçage à 0."
            )
            self.asr_channel_index = 0

        if self.frame_ms not in (10, 20, 30):
            self.get_logger().warning(
                f"frame_ms={self.frame_ms} non supporté par webrtcvad (10/20/30). Forçage à 20."
            )
            self.frame_ms = 20

        if sr != FIXED_SR:
            self.get_logger().warning(
                f"sample_rate demandé={sr}, mais le traitement impose {FIXED_SR}. Forçage à {FIXED_SR}."
            )

        self.vad_enabled = bool(self.get_parameter("vad_enabled").value)
        self.vad_mode = int(self.get_parameter("vad_mode").value)
        self.silence_frames_end = int(self.get_parameter("silence_frames_end").value)
        self.hard_stop_frames = int(self.get_parameter("hard_stop_frames").value)
        self.pre_roll_frames = int(self.get_parameter("pre_roll_frames").value)
        self.min_utt_ms = int(self.get_parameter("min_utt_ms").value)
        self.tts_ignore_ms = int(self.get_parameter("tts_ignore_ms").value)
        self.max_utt_ms = int(self.get_parameter("max_utt_ms").value)
        self.min_speech_ratio = float(self.get_parameter("min_speech_ratio").value)

        self.lang = self.get_parameter("system_lang").value
        model_size = self.get_parameter("whisper_model").value
        whisper_device = self.get_parameter("whisper_device").value
        self.debug_segment_metrics = bool(self.get_parameter("debug_segment_metrics").value)
        self.min_confidence = float(self.get_parameter("min_confidence").value) # 0.0..1.0

        # ---- Blacklist des hallucinations Whisper courantes ----
        self.whisper_hallucinations = {
            "sous-titres réalisés par la communauté d'amara.org",
            "sous-titres réalisés par la communauté d'amara",
            "merci d'avoir regardé cette vidéo",
            "merci de vous être abonné",
            "n'oubliez pas de vous abonner",
            "likez et abonnez-vous",
        }

        # ---- ROS I/O ----
        self.result_pub = self.create_publisher(ListenResult, "/listen", 10)
        self.diagnostic_pub = self.create_publisher(DiagnosticArray, "/diagnostics", 10)
        qos = QoSProfile(depth=10)
        qos.reliability = ReliabilityPolicy.RELIABLE
        qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        self.create_subscription(Bool, "/tts_active", self._on_tts_active, qos)

        self.lock = threading.Lock()
        self.gate = TTSGate(self.tts_ignore_ms)
        self.segmenter = Segmenter(self.frame_ms, self.pre_roll_frames,
                                   self.silence_frames_end, self.hard_stop_frames,
                                   self.max_utt_ms)
        if (not 0 <= self.vad_mode <= 3 or not 0 <= self.min_utt_ms <= self.max_utt_ms
                or not valid_ratio(self.min_speech_ratio)
                or not valid_ratio(self.min_confidence)):
            raise ValueError("Invalid Listen configuration")
        self.stop_evt = threading.Event()
        self.state = "STARTING"
        self.last_frame = None
        self.last_loss = None
        self.sequence = 0
        self.dropped = self.inhibited = self.accepted = self.rejected = 0
        self.inference_failures = self.hard_caps = 0
        self.last_error = self.inference_error = ""
        self.last_confidence = self.last_inference_s = self.last_rtf = None
        self.last_duration_ms = None

        # ---- Recherche du device audio ----
        pulseaudio_source_pattern = self.get_parameter("pulseaudio_source_pattern").value
        self.device_index = None
        self.device_name = None
        self.pulse_source_name = None

        # Si pattern défini → configuration PulseAudio + ALSA "default"
        if pulseaudio_source_pattern:
            self.get_logger().info("🔧 Configuration PulseAudio...")

            # Configure la source PulseAudio (arrêt si échec car required=True)
            self.pulse_source_name = configure_pulseaudio_source(
                pulseaudio_source_pattern,
                logger=self.get_logger(),
                required=True  # Arrête le node si la source n'est pas trouvée
            )

            # Utiliser le device ALSA "default" qui sera automatiquement routé par PulseAudio
            self.device_index, self.device_name = get_alsa_default_device()

            if self.device_index is None:
                raise RuntimeError(
                    f"PulseAudio configuré mais device ALSA 'default' introuvable. "
                    f"Vérifiez votre configuration ALSA/PulseAudio."
                )

            self.get_logger().info(
                f"✅ Configuration réussie: '{self.device_name}' → {self.pulse_source_name}"
            )
        else:
            # Pas de pattern → utiliser le device par défaut du système
            self.device_index, self.device_name = get_default_input_info()
            if self.device_index is None:
                raise RuntimeError("Aucune source d'entree detectee par le systeme.")
            self.get_logger().info(
                f"🎤 Utilisation du device par défaut: '{self.device_name}' (index={self.device_index})"
            )

        # ---- Résumé de la configuration audio ----
        self.get_logger().info("")
        self.get_logger().info("━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━")
        self.get_logger().info(f"🎤 Device sélectionné: [{self.device_index}] {self.device_name}")
        if self.pulse_source_name:
            self.get_logger().info(f"🔊 Source PulseAudio: {self.pulse_source_name}")
        self.get_logger().info(f"📊 Canaux: {self.input_channels_opened} (ASR sur canal {self.asr_channel_index})")
        self.get_logger().info(f"🎼 Sample rate: {FIXED_SR} Hz | Frame: {self.frame_ms} ms")
        self.get_logger().info("━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━")
        self.get_logger().info("")

        # ---- Whisper ----
        self.get_logger().info("🔄 Chargement du modèle Whisper...")
        model_started = time.monotonic()
        self.voice_model = WhisperModel(
            model_size,
            device=str(whisper_device),
            compute_type="int8_float16",
        )
        self.model_load_s = time.monotonic() - model_started
        self.model_size = str(model_size)
        self.model_device = str(self.voice_model.model.device)
        self.compute_type = str(self.voice_model.model.compute_type)
        self.get_logger().info("✅ Modèle Whisper prêt.")

        # ---- Audio stream config ----
        self.blocksize = int(FIXED_SR * self.frame_ms / 1000)  # ex: 320 pour 20ms
        self.frame_bytes_expected = self.blocksize * 2  # int16 mono

        self.vad = webrtcvad.Vad(self.vad_mode)
        # Bounded FIFO: preserve speech arriving during inference, discard oldest
        # on overflow and reset segmentation on any sequence discontinuity.
        self.buffer_queue = queue.Queue(maxsize=300)
        self.audio_thread = threading.Thread(target=self._listen_loop, daemon=True)
        self.diagnostic_timer = self.create_timer(1.0, self._publish_diagnostic)
        self.audio_thread.start()

    def _publish_diagnostic(self):
        now = time.monotonic()
        with self.lock:
            age = None if self.last_frame is None else now - self.last_frame
            blocked = self.gate.blocked(now)
            level, message = diagnostic_health(
                state=self.state, worker_alive=self.audio_thread.is_alive(),
                frame_age=age, error=self.last_error,
                inference_error=self.inference_error,
                recent_loss=self.last_loss is not None and now - self.last_loss < 5,
                source_configured=bool(self.pulse_source_name))
            values = {
                "Engine": "Faster-Whisper", "Model": self.model_size,
                "Device": self.model_device, "Compute type": self.compute_type,
                "Audio source": self.pulse_source_name or self.device_name,
                "Audio stream": "Active" if age is not None and age <= 2 and
                                self.audio_thread.is_alive() and self.state != "ERROR" else "Unavailable",
                "Frame age s": age, "State": "INHIBITED" if blocked and level != 2 else self.state,
                "TTS inhibited": blocked, "Queue depth": self.buffer_queue.qsize(),
                "Dropped frames": self.dropped, "Inhibited frames": self.inhibited,
                "Accepted utterances": self.accepted, "Rejected utterances": self.rejected,
                "Inference failures": self.inference_failures, "Hard caps": self.hard_caps,
                "Last confidence": self.last_confidence,
                "Last inference s": self.last_inference_s,
                "Last real-time factor": self.last_rtf,
                "Last duration ms": self.last_duration_ms,
                "Model load s": self.model_load_s,
                "Last error": self.last_error or self.inference_error or "None",
            }
        status = DiagnosticStatus()
        status.level = bytes([level])  # ROS 2 Humble: byte, not int
        status.name = "qbo_listen"
        status.message = message
        status.hardware_id = self.get_parameter("pulseaudio_source_pattern").value or "unknown"
        status.values = [KeyValue(key=k, value="n/a" if v is None else
                                  f"{v:.3f}" if isinstance(v, float) else str(v))
                         for k, v in values.items()]
        array = DiagnosticArray()
        array.header.stamp = self.get_clock().now().to_msg()
        array.status = [status]
        if self.context.ok() and not self.stop_evt.is_set():
            self.diagnostic_pub.publish(array)

    def _on_tts_active(self, msg):
        with self.lock:
            self.gate.update(bool(msg.data), time.monotonic())
            if self.gate.blocked(time.monotonic()):
                self._discard_queue_locked(inhibited=True)

    def _discard_queue_locked(self, inhibited=False):
        while True:
            try:
                self.buffer_queue.get_nowait()
                if inhibited:
                    self.inhibited += 1
                else:
                    self.dropped += 1
            except queue.Empty:
                return

    def _audio_cb(self, indata, frames, t, status):
        now = time.monotonic()
        pcm = np.frombuffer(indata, dtype=np.int16)
        with self.lock:
            self.sequence += 1
            if (status or frames != self.blocksize
                    or pcm.size != frames * self.input_channels_opened):
                self.dropped += 1
                self.last_loss = now
                return
            self.last_frame = now
            if self.stop_evt.is_set() or self.gate.blocked(now):
                self.inhibited += 1
                return
            mono = pcm.reshape(frames, self.input_channels_opened)[:, self.asr_channel_index]
            item = (self.gate.generation, self.sequence, mono.tobytes())
            try:
                self.buffer_queue.put_nowait(item)
            except queue.Full:
                # A partially captured phrase must never bridge lost samples.
                self._discard_queue_locked()
                self.last_loss = now
                self.buffer_queue.put_nowait(item)

    def _listen_loop(self):
        previous = None
        try:
            with sd.RawInputStream(
                samplerate=FIXED_SR, blocksize=self.blocksize,
                device=self.device_index, dtype="int16",
                channels=self.input_channels_opened, latency="high",
                callback=self._audio_cb,
            ) as stream:
                with self.lock:
                    self.state = "IDLE"
                while not self.stop_evt.is_set() and self.context.ok():
                    try:
                        generation, sequence, frame = self.buffer_queue.get(timeout=0.1)
                    except queue.Empty:
                        with self.lock:
                            if self.gate.blocked(time.monotonic()):
                                self.segmenter.reset()
                                previous = None
                                self.state = "INHIBITED"
                            elif self.state == "INHIBITED":
                                self.state = "IDLE"
                        if not stream.active:
                            raise RuntimeError("Audio stream inactive")
                        continue
                    with self.lock:
                        if not self.gate.valid(generation, time.monotonic()):
                            self.segmenter.reset()
                            previous = None
                            self.inhibited += 1
                            continue
                        if previous != (generation, sequence - 1):
                            self.segmenter.reset()
                        previous = (generation, sequence)
                        voiced = self.vad.is_speech(frame, FIXED_SR) if self.vad_enabled else True
                        utterance = self.segmenter.feed(frame, voiced)
                        self.state = "RECORDING" if self.segmenter.recording else "IDLE"
                        if utterance is None:
                            continue
                        if utterance.hard_cap:
                            self.hard_caps += 1
                        reason = reject_reason(utterance, self.min_utt_ms, self.min_speech_ratio)
                        if reason:
                            self.rejected += 1
                            continue
                        self.state = "TRANSCRIBING"
                    self._transcribe(utterance, generation)
                    with self.lock:
                        self.state = "IDLE"
        except Exception as exc:
            with self.lock:
                self.state = "ERROR"
                self.last_error = f"Audio worker: {exc}"
            if self.context.ok() and not self.stop_evt.is_set():
                self.get_logger().error(self.last_error)
        finally:
            with self.lock:
                if self.state != "ERROR":
                    self.state = "STOPPED"

    def _transcribe(self, utterance, generation):
        pcm = np.frombuffer(utterance.pcm, dtype=np.int16).astype(np.float32) / 32768.0
        started = time.monotonic()
        try:
            segments, _ = self.voice_model.transcribe(
                pcm, language=self.lang, beam_size=1, vad_filter=False,
                condition_on_previous_text=False)
            texts, confs = [], []
            for segment in segments:
                text = (getattr(segment, "text", "") or "").strip()
                if text:
                    texts.append(text)
                    confs.append(segment_confidence(segment, self.debug_segment_metrics and
                                                    self.context.ok() and not self.stop_evt.is_set(),
                                                    self.get_logger()))
            text = " ".join(texts).strip()
            conf = aggregate_confidence(confs)
        except Exception as exc:
            with self.lock:
                self.inference_failures += 1
                self.inference_error = f"Whisper error: {exc}"
            if self.context.ok() and not self.stop_evt.is_set():
                self.get_logger().error(self.inference_error)
            return
        elapsed = time.monotonic() - started
        with self.lock:
            self.inference_error = ""
            self.last_inference_s = elapsed
            self.last_rtf = elapsed / (len(pcm) / FIXED_SR)
            self.last_confidence = conf
            self.last_duration_ms = utterance.duration_ms
            # A complete TTS cycle during inference invalidates the old segment,
            # even if TTS and its guard interval have already ended.
            valid = (self.gate.valid(generation, time.monotonic())
                     and not self.stop_evt.is_set() and self.context.ok())
            if (not valid or not text or len(text) < 2 or text in {".", "..", "...", "…"}
                    or text.lower().rstrip(".!?… ") in self.whisper_hallucinations
                    or not valid_ratio(conf) or conf < self.min_confidence
                    or (len(text.split()) <= 2 and conf < 0.65)):
                self.rejected += 1
                return
            self.result_pub.publish(ListenResult(sentence=text, confidence=float(conf)))
            self.accepted += 1
        if self.context.ok() and not self.stop_evt.is_set():
            self.get_logger().info(
                f"📝 ({conf:.2f}) {text} [speech_ratio={utterance.speech_ratio:.2f}, "
                f"utt_ms={utterance.duration_ms}, inference_s={elapsed:.3f}]")

    def destroy_node(self):
        self.stop_evt.set()
        self.diagnostic_timer.cancel()
        # Do not destroy ROS publishers or model while native inference is running.
        self.audio_thread.join()
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = ListenNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
