"""Exercise the node boundary without importing a real GPU or opening audio."""
import importlib.util
from pathlib import Path
import queue
import sys
import threading
import types
import unittest
from unittest.mock import Mock, patch

from qbo_driver.listen_segmentation import TTSGate, Utterance


class Message:
    def __init__(self, **kw):
        self.__dict__.update(kw)
        self.header = types.SimpleNamespace(stamp=None)


def load_node():
    fake = {
        "numpy": types.SimpleNamespace(int16=object(), float32=object()),
        "sounddevice": Mock(), "webrtcvad": Mock(),
        "faster_whisper": Mock(), "faster_whisper.transcribe": Mock(),
        "rclpy": Mock(), "rclpy.node": types.SimpleNamespace(Node=object),
        "rclpy.executors": types.SimpleNamespace(ExternalShutdownException=RuntimeError),
        "rclpy.qos": Mock(), "std_msgs": Mock(),
        "rcl_interfaces": Mock(),
        "rcl_interfaces.msg": types.SimpleNamespace(ParameterDescriptor=types.SimpleNamespace),
        "std_msgs.msg": types.SimpleNamespace(Bool=Message),
        "qbo_msgs": Mock(), "qbo_msgs.msg": types.SimpleNamespace(ListenResult=Message),
        "diagnostic_msgs": Mock(),
        "diagnostic_msgs.msg": types.SimpleNamespace(
            DiagnosticArray=Message, DiagnosticStatus=Message, KeyValue=Message),
    }
    spec = importlib.util.spec_from_file_location(
        "_listen_contract_under_test",
        Path(__file__).resolve().parents[1] / "qbo_driver" / "listen_whisper.py")
    mod = importlib.util.module_from_spec(spec)
    with patch.dict(sys.modules, fake):
        spec.loader.exec_module(mod)
    return mod


class NodeContractTests(unittest.TestCase):
    def setUp(self):
        self.mod = load_node()
        n = self.node = self.mod.ListenNode.__new__(self.mod.ListenNode)
        n.lock = threading.Lock()
        n.gate = TTSGate(500)
        n.stop_evt = threading.Event()
        n.context = types.SimpleNamespace(ok=lambda: True)
        n.result_pub = Mock()
        self.logger = Mock()
        n.get_logger = lambda: self.logger
        n.voice_model = Mock()
        n.lang = "fr"
        n.min_confidence = 0.5
        n.debug_segment_metrics = False
        n.log_transcripts = False
        n.whisper_hallucinations = set()
        n.accepted = n.rejected = n.inference_failures = 0
        n.inference_error = ""
        n.buffer_queue = queue.Queue()
        n.inhibited = 0
        n.last_frame = 1.0
        n.audio_ready = True
        n.pulse = None
        self.mod.np.frombuffer = Mock(return_value=Mock())
        p = self.mod.np.frombuffer.return_value.astype.return_value
        p.__truediv__ = Mock(return_value=[0]*320) if not hasattr(p, "__truediv__") else p.__truediv__
        p.__truediv__.return_value = [0]*320

    def transcribe(self):
        self.node._transcribe(Utterance(b"pcm", 300, 0.9, False), 0)

    def test_normal_publication(self):
        self.node.voice_model.transcribe.return_value = (iter([
            types.SimpleNamespace(text="Bonjour Qbo", avg_logprob=-0.1)]), None)
        self.transcribe()
        self.node.result_pub.publish.assert_called_once()
        self.assertEqual(self.node.result_pub.publish.call_args.args[0].sentence, "Bonjour Qbo")
        self.assertEqual(self.node.accepted, 1)
        self.logger.info.assert_called_once()
        self.assertIn("[texte non journalisé]", self.logger.info.call_args.args[0])
        self.assertNotIn("Bonjour Qbo", self.logger.info.call_args.args[0])

    def test_tts_cycle_during_inference_rejects(self):
        def segments():
            self.node.gate.update(True, 1)
            self.node.gate.update(False, 2)
            yield types.SimpleNamespace(text="Bonjour Qbo", avg_logprob=-0.1)
        self.node.voice_model.transcribe.return_value = segments(), None
        self.transcribe()
        self.node.result_pub.publish.assert_not_called()
        self.assertEqual(self.node.rejected, 1)

    def test_inference_failure_counted(self):
        self.node.voice_model.transcribe.side_effect = RuntimeError("CUDA error")
        self.transcribe()
        self.assertEqual(self.node.inference_failures, 1)
        self.node.result_pub.publish.assert_not_called()

    def test_route_lost_during_inference_rejects(self):
        from qbo_driver.listen_audio_route import AudioRouteError
        self.node._verify_capture = Mock(side_effect=[None, AudioRouteError("Microphone lost")])
        self.node.voice_model.transcribe.return_value = (iter([
            types.SimpleNamespace(text="Bonjour Qbo", avg_logprob=-0.1)]), None)
        with self.assertRaises(AudioRouteError):
            self.transcribe()
        self.node.result_pub.publish.assert_not_called()

    def test_invalidated_capture_discards_queue_and_generation(self):
        n = self.node
        n.segmenter = Mock()
        n.buffer_queue.put_nowait((0, 1, b"old"))
        n._invalidate_capture("Microphone lost")
        self.assertFalse(n.audio_ready)
        self.assertEqual(n.state, "WAITING_MIC")
        self.assertFalse(n.gate.valid(0, 10))
        self.assertTrue(n.buffer_queue.empty())
        n.segmenter.reset.assert_called_once()

    def test_capture_retries_after_loss_without_reloading_model(self):
        from qbo_driver.listen_audio_route import AudioRouteError, CaptureRoute
        n = self.node
        n.segmenter = Mock()
        n.pulse = Mock()
        n.pulse.bind.side_effect = [(CaptureRoute(7, 1, "mic"), False),
                                    (CaptureRoute(8, 5, "mic"), False)]
        n.ever_connected = False
        n.reconnects = 0
        n.last_error = ""
        n.audio_retry_s = 0
        n.blocksize = 320
        n.input_channels_opened = 2
        waits = []
        def bounded_wait(_timeout):
            waits.append(1)
            if len(waits) > 2:
                n.stop_evt.set()
            return n.stop_evt.is_set()
        n.stop_evt.wait = bounded_wait
        self.mod.get_alsa_default_device = Mock(return_value=(24, "default"))
        from unittest.mock import MagicMock
        self.mod.sd.RawInputStream = MagicMock()
        original_model = n.voice_model
        states = []
        def capture(_stream):
            states.append((n.route, n.audio_ready, n.gate.generation))
            if len(states) == 1:
                raise AudioRouteError("Microphone lost")
            n.stop_evt.set()
        n._capture_stream = capture
        n._listen_loop()
        self.assertEqual(len(states), 2)
        self.assertEqual(states[1][0].source_id, 5)
        self.assertGreater(states[1][2], states[0][2])
        self.assertEqual(n.reconnects, 1)
        self.assertIs(n.voice_model, original_model)
        self.assertEqual(n.state, "STOPPED")
        self.mod.WhisperModel.assert_not_called()

    def test_shutdown_during_inference_rejects(self):
        def segments():
            self.node.stop_evt.set()
            yield types.SimpleNamespace(text="Bonjour Qbo", avg_logprob=-0.1)
        self.node.voice_model.transcribe.return_value = segments(), None
        self.transcribe()
        self.node.result_pub.publish.assert_not_called()


if __name__ == "__main__":
    unittest.main()
