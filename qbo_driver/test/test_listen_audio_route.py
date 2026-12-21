import os
import unittest
from unittest.mock import Mock, patch
from qbo_driver.listen_audio_route import PulseCapture, AudioRouteError, CaptureRoute

MIC = {"index": 1, "name": "alsa_input.usb-reSpeaker_XVF3800"}
BOARD = {"index": 3, "name": "alsa_input.platform-sound"}
MONITOR = {"index": 2, "name": "alsa_output.usb-reSpeaker_XVF3800.monitor"}


def stream(index=7, source=1, pid="42"):
    return {"index": index, "source": source, "client": 67,
            "properties": {"application.process.id": pid}}


class PulseCommandTests(unittest.TestCase):
    def test_json_is_read_with_c_locale_only_in_child(self):
        pulse = PulseCapture("reSpeaker_XVF3800")
        with patch.dict(os.environ, {"LC_ALL": "fr_FR.UTF-8",
                                    "LC_NUMERIC": "fr_FR.UTF-8",
                                    "PULSE_SERVER": "unix:/run/user/1000/pulse/native"}):
            with patch("qbo_driver.listen_audio_route.subprocess.run") as run:
                def pactl(*args, **kwargs):
                    decimal = "-5.81" if kwargs["env"]["LC_ALL"] == "C" else "-5,81"
                    return Mock(stdout='[{"index": 1, "name": "reSpeaker_XVF3800",'
                                       '"db": ' + decimal + '}]')
                run.side_effect = pactl
                self.assertEqual(pulse._list("sources")[0]["db"], -5.81)
                args, kwargs = run.call_args
                self.assertEqual(args[0], ["pactl", "--format=json", "list", "sources"])
                self.assertEqual(kwargs["encoding"], "utf-8")
                self.assertEqual(kwargs["env"]["PULSE_SERVER"], os.environ["PULSE_SERVER"])
                self.assertEqual(os.environ["LC_ALL"], "fr_FR.UTF-8")
                self.assertEqual(os.environ["LC_NUMERIC"], "fr_FR.UTF-8")

    def test_invalid_json_has_diagnostic_detail(self):
        pulse = PulseCapture("reSpeaker_XVF3800")
        with patch("qbo_driver.listen_audio_route.subprocess.run") as run:
            run.return_value.stdout = '[{"db": -5,81}]'
            with self.assertRaisesRegex(AudioRouteError, "Invalid PulseAudio sources response: .*line 1"):
                pulse.prepare()
            self.assertEqual(run.call_count, 1)

    def test_unexpected_json_shape_rejected(self):
        pulse = PulseCapture("reSpeaker_XVF3800")
        with patch("qbo_driver.listen_audio_route.subprocess.run") as run:
            for data in ('{}', '[null]', '[1]'):
                with self.subTest(data=data):
                    run.return_value.stdout = data
                    with self.assertRaisesRegex(AudioRouteError, "expected list of objects"):
                        pulse._list("sources")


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
