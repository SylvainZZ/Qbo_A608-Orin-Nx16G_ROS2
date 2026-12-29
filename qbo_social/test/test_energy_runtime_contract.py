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
    names = ("rclpy", "rclpy.node", "rclpy.executors", "qbo_msgs", "qbo_msgs.msg", "qbo_msgs.srv", "std_msgs", "std_msgs.msg", "std_srvs", "std_srvs.srv",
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
        self.parameters = {"energy_behavior_only": True, "energy_bootstrap_only": True}
        self.subs, self.pubs, self.timers = {}, {}, []
        self.logger = SimpleNamespace(info=lambda *a: None)
        self.calls, self.clients = [], []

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

    def get_subscriptions_info_by_topic(self, topic):
        return [SimpleNamespace(node_name="qbo_social_action_executor", node_namespace="/")]

    def get_node_names_and_namespaces(self):
        return [("qbo_bringup_manager", "/")]

    def create_client(self, typ, topic):
        self.clients.append(topic)
        def call(req):
            self.calls.append(req)
            return SimpleNamespace(done=lambda: True, result=lambda: SimpleNamespace(success=True, profile_state=2, message="running"))
        return SimpleNamespace(service_is_ready=lambda: True, call_async=call)

    def get_logger(self):
        return self.logger

    def get_clock(self):
        return SimpleNamespace(now=lambda: SimpleNamespace(
            to_msg=lambda: SimpleNamespace(sec=100, nanosec=0), nanoseconds=100_000_000_000))

class FakeVoiceNode(FakeNode):
    def __init__(self, name, parameter_overrides=None):
        super().__init__(name, parameter_overrides)
        self.parameters["energy_announcements_enabled"] = True

    def create_service(self, typ, topic, cb):
        return cb

    def get_publishers_info_by_topic(self, topic):
        return [SimpleNamespace(node_name="qbo_social_behavior_engine", node_namespace="/")]

    def get_node_names_and_namespaces(self):
        return [("qbo_bringup_manager", "/"), ("qbo_tts_pico", "/")]


class RuntimeContractTest(unittest.TestCase):
    def test_launch_only_five_restricted_nodes_and_shutdown_handlers(self):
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
        self.assertEqual(len(nodes), 5)
        self.assertEqual({n.executable for n in nodes},
                         {"event_adapter", "world_model", "system_mode_manager", "behavior_engine", "action_executor"})
        options = {n.executable: n.parameters[0] for n in nodes}
        self.assertIs(options["event_adapter"]["energy_observation_only"], True)
        self.assertIs(options["world_model"]["energy_history_enabled"], True)
        self.assertEqual(options["world_model"]["energy_history_session_kind"], "daily")
        self.assertIs(options["system_mode_manager"]["energy_decision_only"], True)
        self.assertIs(options["behavior_engine"]["energy_behavior_only"], True)
        self.assertIs(options["action_executor"]["energy_bootstrap_only"], True)
        self.assertIs(options["action_executor"]["energy_announcements_enabled"], True)
        self.assertIs(options["behavior_engine"]["energy_announcements_enabled"], True)
        for name in ("event_adapter", "behavior_engine", "action_executor"):
            self.assertIs(options[name]["energy_dialogue_enabled"], True)
        self.assertIs(options["behavior_engine"]["dialogue_memory_enabled"], True)
        self.assertEqual(options["behavior_engine"]["dialogue_memory_retention_days"], 90)
        self.assertEqual(len(description) - len(nodes), 5)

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
                            "/qbo_social/energy_proposal", "/qbo_social/decision_trace", "/qbo_social/bootstrap_intent"})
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

    def test_one_live_behavior_bootstrap_proposal_per_authorization(self):
        import json
        from test_energy_policy import Replay
        fake = modules()
        fake["rclpy.node"].Node = FakeNode
        fake["rclpy.executors"].ExternalShutdownException = RuntimeError
        for name in ("SocialEvent", "WorldState", "BehaviorIntent", "DecisionTrace"):
            setattr(fake["qbo_msgs.msg"], name, FakeMessage)
        with patch.dict(sys.modules, fake):
            mod = load("test_behavior_bootstrap", ROOT / "qbo_social/behavior_engine.py")
            engine = mod.SocialBehaviorEngine()
            decision = Replay().send(0, profile={
                "active_profiles_count": "0", "active_profiles": "none",
                "tracked_profiles": "none", "error_profiles": "none",
                "minimal_bootstrap_state": "ARMED", "minimal_bootstrap_id": "a"*32})
            event = FakeMessage()
            event.source, event.event_type = "system_mode_manager", "ENERGY_DECISION_UPDATED"
            event.stamp = SimpleNamespace(sec=100, nanosec=0)
            event.payload_json = json.dumps(decision)
            with patch.object(mod.time, "monotonic", return_value=0.):
                engine._on_energy_decision(event)
                engine._publish_energy_behavior()
                engine._publish_energy_behavior()
            messages = engine.pubs["/qbo_social/bootstrap_intent"]
            self.assertEqual(len(messages), 1)
            self.assertEqual(json.loads(messages[0].payload_json), {"profile": "MINIMAL", "arm_id": "a"*32})

    def test_d6_bootstrap_wiring_qualified_once_and_no_generic_actions(self):
        import json
        from test_energy_policy import Replay, LOW
        fake = modules()
        fake["rclpy.node"].Node = FakeVoiceNode
        fake["rclpy.executors"].ExternalShutdownException = RuntimeError
        for name in ("SocialEvent", "WorldState", "BehaviorIntent", "DecisionTrace"):
            setattr(fake["qbo_msgs.msg"], name, FakeMessage)
        fake["qbo_msgs.srv"].ManageProfile = SimpleNamespace(Request=SimpleNamespace)
        fake["qbo_msgs.srv"].Text2Speach = SimpleNamespace(Request=SimpleNamespace)
        fake["std_msgs.msg"].Header = SimpleNamespace
        fake["std_srvs.srv"].Trigger = SimpleNamespace
        with patch.dict(sys.modules, fake):
            be = load("test_behavior_d6_bootstrap", ROOT / "qbo_social/behavior_engine.py")
            ex_mod = load("test_executor_d6_bootstrap", ROOT / "qbo_social/action_executor.py")
            engine, executor = be.SocialBehaviorEngine(), ex_mod.SocialActionExecutor()
            for profile, prefix, active, token in (
                ("VOICE_INPUT", "input", "MINIMAL, VOICE_OUTPUT", "c"*32),
                ("CONVERSATION_ENGINE", "conversation", "MINIMAL, VOICE_OUTPUT, VOICE_INPUT", "d"*32)
            ):
                p = {"active_profiles": active, "tracked_profiles": active,
                     "active_profiles_count": str(len(active.split(","))),
                     prefix+"_bootstrap_state": "ARMED", prefix+"_bootstrap_id": token,
                     prefix+"_bootstrap_ready": "True"}
                engine._consider_dialogue_bootstrap(Replay().send(0, profile=p, **LOW))
                before = len(engine.pubs["/qbo_social/bootstrap_intent"])
                healthy = Replay().stable(profile=p)
                engine._consider_dialogue_bootstrap(healthy)
                engine._consider_dialogue_bootstrap(healthy)
                self.assertEqual(len(engine.pubs["/qbo_social/bootstrap_intent"]), before+1)
                msg = engine.pubs["/qbo_social/bootstrap_intent"][-1]
                self.assertEqual(json.loads(msg.payload_json)["profile"], profile)
                executor._on_bootstrap(msg)
                executor._poll_bootstrap()
                executor._on_bootstrap(msg)
            self.assertEqual([r.profile_name for r in executor.calls], ["VOICE_INPUT", "CONVERSATION_ENGINE"])
            self.assertEqual([r.action for r in executor.calls],
                             ["BOOTSTRAP_PROFILE:"+"c"*32, "BOOTSTRAP_PROFILE:"+"d"*32])
            self.assertNotIn("/qbo_social/intent", executor.subs)
            self.assertNotIn("/qbo_social/intent_raw", engine.pubs)

    def test_real_executor_has_one_client_and_no_generic_actions(self):
        import json
        fake = modules()
        fake["rclpy.node"].Node = FakeNode
        fake["rclpy.executors"].ExternalShutdownException = RuntimeError
        fake["qbo_msgs.msg"].BehaviorIntent = fake["qbo_msgs.msg"].SocialEvent = FakeMessage
        fake["qbo_msgs.srv"].ManageProfile = SimpleNamespace(Request=SimpleNamespace)
        fake["std_msgs.msg"].Header = SimpleNamespace
        with patch.dict(sys.modules, fake):
            mod = load("test_executor_bootstrap", ROOT / "qbo_social/action_executor.py")
            ex = mod.SocialActionExecutor()
            self.assertEqual(ex.clients, ["/qbo_bringup/manage_profile"])
            self.assertEqual(set(ex.subs), {"/qbo_social/bootstrap_intent"})
            self.assertEqual(set(ex.pubs), {"/qbo_social/bootstrap_result"})
            intent = FakeMessage()
            intent.intent_type = "BOOTSTRAP_MINIMAL"
            intent.stamp = SimpleNamespace(sec=100, nanosec=0)
            intent.payload_json = json.dumps({"profile": "NAVIGATION", "arm_id": "a"*32})
            ex._on_bootstrap(intent)
            self.assertEqual(ex.calls, [])
            intent.payload_json = json.dumps({"profile": "MINIMAL", "arm_id": "a"*32})
            ex._on_bootstrap(intent)
            ex._poll_bootstrap()
            ex._on_bootstrap(intent)
            self.assertEqual(len(ex.calls), 1)
            self.assertEqual(ex.calls[0].action, "BOOTSTRAP_MINIMAL:" + "a"*32)
            results = [json.loads(e.payload_json) for e in ex.pubs["/qbo_social/bootstrap_result"]]
            self.assertEqual([r["result"] for r in results], ["REQUESTED", "LAUNCH_CONFIRMED"])
            self.assertIsNone(results[-1]["hardware_ready"])

    def test_real_low_to_fixed_speech_and_confirmation(self):
        import json
        from test_energy_policy import Replay, LOW
        fake = modules()
        fake["rclpy.node"].Node = FakeVoiceNode
        fake["rclpy.executors"].ExternalShutdownException = RuntimeError
        for name in ("SocialEvent", "WorldState", "BehaviorIntent", "DecisionTrace"):
            setattr(fake["qbo_msgs.msg"], name, FakeMessage)
        fake["qbo_msgs.srv"].ManageProfile = SimpleNamespace(Request=SimpleNamespace)
        fake["qbo_msgs.srv"].Text2Speach = SimpleNamespace(Request=SimpleNamespace)
        fake["std_msgs.msg"].Header = SimpleNamespace
        fake["std_srvs.srv"].Trigger = SimpleNamespace
        with patch.dict(sys.modules, fake):
            be = load("test_behavior_speech_source", ROOT / "qbo_social/behavior_engine.py")
            ex_mod = load("test_executor_speech_source", ROOT / "qbo_social/action_executor.py")
            engine, executor = be.SocialBehaviorEngine(), ex_mod.SocialActionExecutor()
            executor._speech_ledger = SimpleNamespace(claim=lambda kind: True)
            self.assertEqual(set(executor.clients), {"/qbo_bringup/manage_profile", "/qbo_driver/say_to_TTS"})
            self.assertEqual(set(executor.subs), {"/qbo_social/bootstrap_intent",
                            "/qbo_social/energy_decision", "/qbo_social/energy_announcement_intent"})
            event = FakeMessage()
            event.source, event.event_type = "system_mode_manager", "ENERGY_DECISION_UPDATED"
            event.stamp = SimpleNamespace(sec=100, nanosec=0)
            event.payload_json = json.dumps(Replay().send(0, **LOW, profile={
                "active_profiles_count": "2", "active_profiles": "MINIMAL, VOICE_OUTPUT",
                "tracked_profiles": "MINIMAL, VOICE_OUTPUT"}))
            with patch.object(be.time, "monotonic", return_value=0.):
                engine._on_energy_decision(event)
                executor._on_speech_decision(event)
                intents = engine.pubs["/qbo_social/energy_announcement_intent"]
                self.assertEqual(len(intents), 1)
                executor._on_speech(intents[0])
                executor._poll_speech()
                executor._poll_speech()
                engine._publish_energy_behavior()
            self.assertEqual(len(engine.pubs["/qbo_social/energy_announcement_intent"]), 1)
            self.assertEqual(len(executor.calls), 1)
            self.assertIn("chargeur", executor.calls[0].sentence)
            results = [json.loads(e.payload_json) for e in executor.pubs["/qbo_social/energy_announcement_result"]]
            self.assertEqual([r["result"] for r in results], ["REQUESTED", "TTS_CONFIRMED"])
            self.assertIsNone(results[-1]["audible_confirmed"])

    def test_voice_bootstrap_wiring_is_restricted_and_once(self):
        import json
        from test_energy_policy import Replay
        fake = modules()
        fake["rclpy.node"].Node = FakeVoiceNode
        fake["rclpy.executors"].ExternalShutdownException = RuntimeError
        for name in ("SocialEvent", "WorldState", "BehaviorIntent", "DecisionTrace"):
            setattr(fake["qbo_msgs.msg"], name, FakeMessage)
        fake["qbo_msgs.srv"].ManageProfile = SimpleNamespace(Request=SimpleNamespace)
        fake["qbo_msgs.srv"].Text2Speach = SimpleNamespace(Request=SimpleNamespace)
        fake["std_msgs.msg"].Header = SimpleNamespace
        fake["std_srvs.srv"].Trigger = SimpleNamespace
        with patch.dict(sys.modules, fake):
            be = load("test_behavior_voice_bootstrap", ROOT / "qbo_social/behavior_engine.py")
            ex_mod = load("test_executor_voice_bootstrap", ROOT / "qbo_social/action_executor.py")
            engine, executor = be.SocialBehaviorEngine(), ex_mod.SocialActionExecutor()
            event = FakeMessage()
            event.source, event.event_type = "system_mode_manager", "ENERGY_DECISION_UPDATED"
            event.stamp = SimpleNamespace(sec=100, nanosec=0)
            event.payload_json = json.dumps(Replay().send(0, profile={
                "voice_bootstrap_state": "ARMED", "voice_bootstrap_id": "b"*32}))
            with patch.object(be.time, "monotonic", return_value=0.):
                engine._on_energy_decision(event)
                engine._consider_voice_bootstrap(json.loads(event.payload_json))
                boot = engine.pubs["/qbo_social/bootstrap_intent"]
                self.assertEqual(len(boot), 1)
                self.assertEqual(boot[0].intent_type, "BOOTSTRAP_PROFILE")
                executor._on_bootstrap(boot[0])
                executor._poll_bootstrap()
                executor._on_bootstrap(boot[0])
            self.assertEqual(len(executor.calls), 1)
            self.assertEqual(executor.calls[0].profile_name, "VOICE_OUTPUT")
            self.assertEqual(executor.calls[0].action, "BOOTSTRAP_PROFILE:" + "b"*32)

    def test_pending_recharge_canceled_when_charge_declared_before_dispatch(self):
        import json
        from test_energy_policy import Replay, LOW, CHARGE_CC
        fake = modules()
        fake["rclpy.node"].Node = FakeVoiceNode
        fake["rclpy.executors"].ExternalShutdownException = RuntimeError
        for name in ("SocialEvent", "WorldState", "BehaviorIntent", "DecisionTrace"):
            setattr(fake["qbo_msgs.msg"], name, FakeMessage)
        fake["qbo_msgs.srv"].ManageProfile = SimpleNamespace(Request=SimpleNamespace)
        fake["qbo_msgs.srv"].Text2Speach = SimpleNamespace(Request=SimpleNamespace)
        fake["std_msgs.msg"].Header = SimpleNamespace
        fake["std_srvs.srv"].Trigger = SimpleNamespace
        with patch.dict(sys.modules, fake):
            be = load("test_behavior_canceled_speech", ROOT / "qbo_social/behavior_engine.py")
            ex_mod = load("test_executor_canceled_speech", ROOT / "qbo_social/action_executor.py")
            engine, executor = be.SocialBehaviorEngine(), ex_mod.SocialActionExecutor()
            executor._speech_ledger = SimpleNamespace(claim=lambda kind: True)
            event = FakeMessage()
            event.source, event.event_type = "system_mode_manager", "ENERGY_DECISION_UPDATED"
            event.stamp = SimpleNamespace(sec=100, nanosec=0)
            r = Replay()
            profile = {"active_profiles_count": "2", "active_profiles": "MINIMAL, VOICE_OUTPUT",
                       "tracked_profiles": "MINIMAL, VOICE_OUTPUT"}
            event.payload_json = json.dumps(r.send(0, **LOW, profile=profile))
            with patch.object(be.time, "monotonic", return_value=0.):
                engine._on_energy_decision(event)
                executor._on_speech_decision(event)
                executor._on_speech(engine.pubs["/qbo_social/energy_announcement_intent"][0])
            event.stamp = SimpleNamespace(sec=101, nanosec=0)
            event.payload_json = json.dumps(r.send(1, battery={**CHARGE_CC, "Voltage":"12.10"},
                battery_level=1, message="Battery Controller: Low battery", profile=profile))
            with patch.object(be.time, "monotonic", return_value=1.):
                executor._on_speech_decision(event)
                executor._poll_speech()
            self.assertEqual(executor.calls, [])
            results = executor.pubs["/qbo_social/energy_announcement_result"]
            self.assertEqual(json.loads(results[-1].payload_json)["result"], "CANCELED")

    def test_explicit_test_service_cannot_consume_real_alert(self):
        import json
        from test_energy_policy import Replay, LOW
        fake = modules()
        fake["rclpy.node"].Node = FakeVoiceNode
        fake["rclpy.executors"].ExternalShutdownException = RuntimeError
        for name in ("SocialEvent", "WorldState", "BehaviorIntent", "DecisionTrace"):
            setattr(fake["qbo_msgs.msg"], name, FakeMessage)
        fake["std_srvs.srv"].Trigger = SimpleNamespace
        with patch.dict(sys.modules, fake):
            be = load("test_behavior_test_service", ROOT / "qbo_social/behavior_engine.py")
            engine = be.SocialBehaviorEngine()
            row = Replay().stable(profile={"active_profiles_count":"2", "active_profiles":"MINIMAL, VOICE_OUTPUT",
                                           "tracked_profiles":"MINIMAL, VOICE_OUTPUT"})
            self.assertTrue(engine.energy_behavior.accept(row, 100_000_000_000, 0., 100_000_000_000))
            with patch.object(be.time, "monotonic", return_value=0.):
                self.assertFalse(engine._test_announcement(None, SimpleNamespace()).success)
                engine.parameters["energy_announcement_test_enabled"] = True
                self.assertTrue(engine._test_announcement(None, SimpleNamespace()).success)
                self.assertFalse(engine._test_announcement(None, SimpleNamespace()).success)
            self.assertEqual(len(engine.pubs["/qbo_social/energy_announcement_intent"]), 1)
            self.assertEqual(engine.pubs["/qbo_social/energy_announcement_intent"][0].intent_type, "ENERGY_ANNOUNCE_TEST")

if __name__ == "__main__":
    unittest.main()
