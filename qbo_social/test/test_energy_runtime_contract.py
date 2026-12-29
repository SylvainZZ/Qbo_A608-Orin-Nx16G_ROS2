"""Verify the installed entry point and real Behavior Engine wiring without ROS.

This is a portable wiring test with fake ROS endpoints, not qualification
of ROS launch or DDS. The runtime checker handles the latter on Qbo.
"""
import importlib.util
import sys
from pathlib import Path
from types import ModuleType, SimpleNamespace
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
ROOT = Path(__file__).resolve().parents[1]


def modules():
    names = ("rclpy", "rclpy.node", "rclpy.executors", "qbo_msgs", "qbo_msgs.msg",
             "launch", "launch.actions", "launch.event_handlers", "launch.events",
             "launch_ros", "launch_ros.actions")
    return {name: ModuleType(name) for name in names}


def load(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


class FakeMessage:
    def __init__(self):
        self.header = SimpleNamespace(stamp=None, frame_id="")
        self.stamp = None


class FakeNode:
    def __init__(self, name, parameter_overrides=None):
        self.name = name
        self.parameters = {"energy_behavior_only": True}
        self.subs, self.pubs, self.timers = {}, {}, []
        self.logger = SimpleNamespace(info=lambda *a: None)

    def declare_parameter(self, name, value):
        self.parameters.setdefault(name, value)

    def get_parameter(self, name):
        return SimpleNamespace(value=self.parameters[name])

    def create_subscription(self, typ, topic, cb, qos):
        self.subs[topic] = cb
        return cb

    def create_publisher(self, typ, topic, qos):
        self.pubs[topic] = []
        return SimpleNamespace(publish=self.pubs[topic].append)

    def create_timer(self, period, cb):
        self.timers.append((period, cb))
        return cb

    def get_logger(self):
        return self.logger

    def get_clock(self):
        return SimpleNamespace(now=lambda: SimpleNamespace(
            to_msg=lambda: SimpleNamespace(sec=100, nanosec=0), nanoseconds=100_000_000_000))


class RuntimeContractTest(unittest.TestCase):
    def test_launch_only_four_safe_nodes_and_shutdown_handlers(self):
        fake = modules()
        fake["launch"].LaunchDescription = list
        factory = lambda *args, **kwargs: SimpleNamespace(args=args, **kwargs)
        fake["launch_ros.actions"].Node = factory
        for mod, cls in (("launch.actions", "EmitEvent"), ("launch.actions", "ExecuteProcess"),
                         ("launch.actions", "RegisterEventHandler"),
                         ("launch.event_handlers", "OnProcessExit"), ("launch.events", "Shutdown")):
            setattr(fake[mod], cls, factory)
        with patch.dict(sys.modules, fake):
            launch = load("test_social_launch", ROOT / "launch/social.launch.py")
            entry = launch.generate_launch_description()
            self.assertEqual(len(entry), 2)
            gate = entry[0].args[0]
            self.assertEqual(entry[1].cmd[-1], "--preflight")
            self.assertEqual(len(gate.on_exit(SimpleNamespace(returncode=1), None)), 1)
            description = gate.on_exit(SimpleNamespace(returncode=0), None)
        nodes = [entry for entry in description if hasattr(entry, "executable")]
        self.assertEqual(len(nodes), 4)
        self.assertEqual({n.executable for n in nodes},
                         {"event_adapter", "world_model", "system_mode_manager", "behavior_engine"})
        options = {n.executable: n.parameters[0] for n in nodes}
        self.assertIs(options["event_adapter"]["energy_observation_only"], True)
        self.assertIs(options["world_model"]["energy_history_enabled"], True)
        self.assertEqual(options["world_model"]["energy_history_session_kind"], "daily")
        self.assertIs(options["system_mode_manager"]["energy_decision_only"], True)
        self.assertIs(options["behavior_engine"]["energy_behavior_only"], True)
        self.assertEqual(len(description) - len(nodes), 4)

    def test_real_behavior_engine_energy_wiring_and_proposal(self):
        import json
        from test_energy_policy import Replay, LOW
        fake = modules()
        fake["rclpy.node"].Node = FakeNode
        fake["rclpy.executors"].ExternalShutdownException = RuntimeError
        for name in ("SocialEvent", "WorldState", "BehaviorIntent", "DecisionTrace"):
            setattr(fake["qbo_msgs.msg"], name, FakeMessage)
        with patch.dict(sys.modules, fake):
            mod = load("test_behavior_engine_source", ROOT / "qbo_social/behavior_engine.py")
            engine = mod.SocialBehaviorEngine()
            self.assertEqual(set(engine.subs), {"/qbo_social/energy_decision"})
            self.assertEqual(set(engine.pubs), {"/qbo_social/energy_behavior",
                            "/qbo_social/energy_proposal", "/qbo_social/decision_trace"})
            self.assertEqual(len(engine.timers), 1)
            event = FakeMessage()
            event.source, event.event_type = "system_mode_manager", "ENERGY_DECISION_UPDATED"
            event.stamp = SimpleNamespace(sec=100, nanosec=0)
            event.payload_json = json.dumps(Replay().send(0, **LOW))
            with patch.object(mod.time, "monotonic", return_value=0.):
                engine._on_energy_decision(event)
                engine._publish_energy_behavior()
            proposals = engine.pubs["/qbo_social/energy_proposal"]
            self.assertEqual(len(proposals), 1)
            self.assertEqual(proposals[0].intent_type, "ENERGY_REQUEST_RECHARGE")
            self.assertFalse(json.loads(proposals[0].payload_json)["executable"])
            self.assertTrue(all(not trace.speech_allowed for trace in engine.pubs["/qbo_social/decision_trace"]))
            self.assertTrue(all(not json.loads(msg.payload_json)["action_executed"]
                                for msg in engine.pubs["/qbo_social/energy_behavior"]))


if __name__ == "__main__":
    unittest.main()
