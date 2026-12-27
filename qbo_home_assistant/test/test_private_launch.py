"""Regression tests: private file precedence and legacy launch arguments."""

import importlib.util
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from launch import LaunchContext


LAUNCH_FILE = Path(__file__).resolve().parents[1] / "launch" / "ha_bridge.launch.py"
SPEC = importlib.util.spec_from_file_location("ha_bridge_private_launch", LAUNCH_FILE)
MODULE = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(MODULE)


def context(**overrides):
    ctx = LaunchContext()
    ctx.launch_configurations.update({
        "params_file": "",
        "ha_ws_url": "",
        "ha_token": "",
        "reconnect_delay_s": "",
        "all_states_period_s": "",
        **overrides,
    })
    return ctx


class PrivateLaunchTests(unittest.TestCase):
    def test_default_private_yaml_not_overridden_by_empty_defaults(self):
        with tempfile.TemporaryDirectory() as tmp:
            home = Path(tmp)
            private = home / ".config/qbo_home_assistant/ha_bridge_params.yaml"
            private.parent.mkdir(parents=True)
            private.touch()
            with patch.object(MODULE.Path, "home", return_value=home), \
                 patch.object(MODULE, "Node") as node:
                MODULE._launch_setup(context())
                self.assertEqual(node.call_args.kwargs["parameters"], [str(private)])

    def test_explicit_file_and_numeric_override_keep_yaml_precedence(self):
        with tempfile.TemporaryDirectory() as tmp:
            private = Path(tmp) / "explicit.yaml"
            private.touch()
            with patch.object(MODULE, "Node") as node:
                MODULE._launch_setup(context(
                    params_file=str(private), reconnect_delay_s="2.5",
                    all_states_period_s="0.0",
                ))
                self.assertEqual(node.call_args.kwargs["parameters"], [
                    str(private),
                    {"reconnect_delay_s": 2.5, "all_states_period_s": 0.0},
                ])

    def test_missing_default_requires_configuration(self):
        with tempfile.TemporaryDirectory() as tmp:
            with patch.object(MODULE.Path, "home", return_value=Path(tmp)), \
                 patch.object(MODULE, "Node") as node:
                with self.assertRaises(RuntimeError):
                    MODULE._launch_setup(context())
                node.assert_not_called()

    def test_missing_explicit_file_is_not_silently_ignored(self):
        with tempfile.TemporaryDirectory() as tmp:
            with patch.object(MODULE, "Node") as node:
                with self.assertRaises(RuntimeError):
                    MODULE._launch_setup(context(
                        params_file=str(Path(tmp) / "missing.yaml"),
                        ha_ws_url="ws://example.invalid:8123/api/websocket",
                        ha_token="synthetic-test-value",
                    ))
                node.assert_not_called()

    def test_legacy_overrides_work_without_private_file(self):
        with tempfile.TemporaryDirectory() as tmp:
            with patch.object(MODULE.Path, "home", return_value=Path(tmp)), \
                 patch.object(MODULE, "Node") as node:
                MODULE._launch_setup(context(
                    ha_ws_url="ws://example.invalid:8123/api/websocket",
                    ha_token="synthetic-test-value",
                ))
                self.assertEqual(node.call_args.kwargs["parameters"], [{
                    "ha_ws_url": "ws://example.invalid:8123/api/websocket",
                    "ha_token": "synthetic-test-value",
                }])


if __name__ == "__main__":
    unittest.main()
