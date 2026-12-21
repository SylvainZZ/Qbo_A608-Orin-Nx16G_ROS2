import unittest
from unittest.mock import Mock
from qbo_driver.listen_audio_route import PulseCapture, AudioRouteError, CaptureRoute

MIC = {"index": 1, "name": "alsa_input.usb-reSpeaker_XVF3800"}
BOARD = {"index": 3, "name": "alsa_input.platform-sound"}
MONITOR = {"index": 2, "name": "alsa_output.usb-reSpeaker_XVF3800.monitor"}


def stream(index=7, source=1, pid="42"):
    return {"index": index, "source": source, "client": 67,
            "properties": {"application.process.id": pid}}


class PulseRouteTests(unittest.TestCase):
    def setUp(self):
        self.pulse = PulseCapture("reSpeaker_XVF3800", pid=42)
        self.sources = [MIC, BOARD, MONITOR]
        self.outputs = [stream(), stream(8, 3, "99")]
        self.pulse._list = Mock(side_effect=lambda kind: {
            "sources": self.sources, "source-outputs": self.outputs,
            "clients": [{"index": 67, "properties": {"application.process.id": "42"}}],
        }[kind])
        self.pulse._run = Mock()

    def test_selects_microphone_not_monitor(self):
        self.assertEqual(self.pulse.prepare(), MIC["name"])
        self.pulse._run.assert_called_once_with("set-default-source", MIC["name"])

    def test_actual_route_not_default(self):
        self.assertEqual(self.pulse.verify(), CaptureRoute(7, 1, MIC["name"]))
        self.outputs[0]["source"] = 3
        with self.assertRaisesRegex(AudioRouteError, "Incorrect capture source"):
            self.pulse.verify()

    def test_disconnected_microphone(self):
        self.sources = [BOARD]
        self.outputs[0]["source"] = 3
        with self.assertRaisesRegex(AudioRouteError, "microphone unavailable"):
            self.pulse.verify()
        with self.assertRaises(AudioRouteError):
            self.pulse.prepare()
        self.pulse._run.assert_not_called()

    def test_reconnected_same_name_new_index_invalidates(self):
        old = self.pulse.verify()
        self.sources = [dict(MIC, index=5), BOARD]
        self.outputs[0]["source"] = 5
        with self.assertRaisesRegex(AudioRouteError, "changed"):
            self.pulse.verify(old)
        self.assertEqual(self.pulse.verify().source_id, 5)

    def test_missing_own_stream(self):
        self.outputs = [stream(8, 1, "99")]
        with self.assertRaises(AudioRouteError):
            self.pulse.verify()

    def test_ambiguous_owned_stream(self):
        self.outputs.append(stream(9, 1))
        with self.assertRaises(AudioRouteError):
            self.pulse.verify()

    def test_pid_from_client_properties(self):
        self.outputs = [stream()]
        self.outputs[0]["properties"] = {}
        self.assertEqual(self.pulse.verify().stream_id, 7)

    def test_move_only_own_stream_then_verify(self):
        self.outputs[0]["source"] = 3
        def move(*args):
            self.outputs[0]["source"] = 1
        self.pulse._run.side_effect = move
        route, moved = self.pulse.bind()
        self.assertTrue(moved)
        self.assertEqual(route.source_id, 1)
        self.pulse._run.assert_called_once_with("move-source-output", "7", MIC["name"])
        self.assertEqual(self.outputs[1]["source"], 3)

    def test_move_not_effective_fails_closed(self):
        self.outputs[0]["source"] = 3
        with self.assertRaises(AudioRouteError):
            self.pulse.bind()

    def test_ambiguous_microphone(self):
        self.sources.append(dict(MIC, index=6, name=MIC["name"]+"_other"))
        with self.assertRaisesRegex(AudioRouteError, "ambiguous"):
            self.pulse.prepare()


if __name__ == "__main__":
    unittest.main()
