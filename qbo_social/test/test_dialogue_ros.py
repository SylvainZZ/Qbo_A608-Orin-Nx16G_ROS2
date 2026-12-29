"""Portable fake-DDS wiring tests; not a substitute for real microphone/TTS."""
import json
from pathlib import Path
from types import ModuleType, SimpleNamespace
import unittest
from unittest.mock import patch

from test_energy_runtime_contract import modules, load, FakeMessage
from test_dialogue_session import decision
from test_energy_policy import LOW, EMPTY
from qbo_social.dialogue_session import PROFILES, HEARING_QUESTION

ROOT = Path(__file__).resolve().parents[1]


class Bus:
    def __init__(self):
        self.now = 10.0
        self.ns = 0
        self.pubs, self.subs, self.services = {}, {}, {}
        self.queue = []
        self.calls = []
        self.history = []

    def node(self, name):
        return Node(self, name)

    def pump(self):
        while self.queue:
            topic, msg = self.queue.pop(0)
            for _, callback in list(self.subs.get(topic, [])):
                callback(msg)


class Node:
    def __init__(self, bus, name):
        self.bus, self.name = bus, name
        self.params = {}

    def create_publisher(self, typ, topic, qos):
        self.bus.pubs.setdefault(topic, []).append(self.name)
        def publish(msg):
            self.bus.queue.append((topic, msg))
            self.bus.history.append((topic, msg))
        return SimpleNamespace(publish=publish)

    def create_subscription(self, typ, topic, cb, qos):
        self.bus.subs.setdefault(topic, []).append((self.name, cb))
        return cb

    def create_service(self, typ, topic, cb):
        self.bus.services[topic] = cb
        return cb

    def create_timer(self, duration, cb):
        return cb

    def declare_parameter(self, name, value):
        self.params[name] = value

    def get_parameter(self, name):
        return SimpleNamespace(value=self.params[name])

    def get_publishers_info_by_topic(self, topic):
        return [SimpleNamespace(node_name=n, node_namespace="/") for n in self.bus.pubs.get(topic, [])]

    def get_subscriptions_info_by_topic(self, topic):
        return [SimpleNamespace(node_name=n, node_namespace="/") for n, _ in self.bus.subs.get(topic, [])]

    def get_node_names_and_namespaces(self):
        return [(n, "/") for n in ("qbo_aiml", "qbo_tts_pico")]

    def get_clock(self):
        def now():
            self.bus.ns += 1
            stamp = int((100 + self.bus.now) * 1e9) + self.bus.ns
            msg = SimpleNamespace(sec=stamp//10**9, nanosec=stamp%10**9)
            return SimpleNamespace(nanoseconds=stamp, to_msg=lambda: msg)
        return SimpleNamespace(now=now)

    def create_client(self, typ, topic):
        def call(req):
            self.bus.calls.append((topic, req))
            label = "READ_REQUEST" if req.question_kind == "USER_QUERY" else "ACCEPT"
            result = SimpleNamespace(version=1, success=True, exchange_id=req.exchange_id,
                                     turn_id=req.turn_id, reply_to=req.reply_to,
                                     reply_class=label, intent_id="energy.status" if label == "READ_REQUEST" else "",
                                     reason="FAKE", response_text="", defer_seconds=-1)
            return SimpleNamespace(done=lambda: True, result=lambda: result)
        return SimpleNamespace(service_is_ready=lambda: True, call_async=call)


class RosWiringTest(unittest.TestCase):
    def setUp(self):
        fake = modules()
        fake["rclpy.qos"] = ModuleType("rclpy.qos")
        fake["rclpy.qos"].QoSProfile = lambda **kw: kw
        fake["rclpy.qos"].ReliabilityPolicy = SimpleNamespace(RELIABLE=1)
        fake["rclpy.qos"].DurabilityPolicy = SimpleNamespace(TRANSIENT_LOCAL=1)
        for name in ("BehaviorIntent", "SocialEvent", "ListenResult"):
            setattr(fake["qbo_msgs.msg"], name, FakeMessage)
        fake["std_msgs.msg"].Bool = FakeMessage
        fake["std_srvs.srv"].Trigger = SimpleNamespace(Request=SimpleNamespace)
        fake["qbo_msgs.srv"].DialogueTurn = SimpleNamespace(Request=SimpleNamespace)
        self.patching = patch.dict("sys.modules", fake)
        self.patching.start()
        self.addCleanup(self.patching.stop)
        self.m = load("dialogue_ros_fake", ROOT/"qbo_social/dialogue_ros.py")
        self.bus = Bus()
        self.clock = patch.object(self.m.time, "monotonic", lambda: self.bus.now)
        self.clock.start()
        self.addCleanup(self.clock.stop)
        self.bn = self.bus.node(self.m.BEHAVIOR)
        self.en = self.bus.node(self.m.EXECUTOR)
        self.an = self.bus.node(self.m.ADAPTER)
        self.voice = self.bus.node("qbo_tts_pico").create_publisher(None, "/tts_active", 1)
        self.asr = self.bus.node("qbo_listen").create_publisher(None, "/listen", 1)
        self.ann = self.en.create_publisher(None, self.m.ANNOUNCEMENT, 1)
        self.set_decision(decision())
        self.en._speech_next = self.en._speech_inflight = None
        def tts(text):
            self.bus.calls.append(("TTS", text))
            return SimpleNamespace(done=lambda: True, result=lambda: SimpleNamespace(success=True))
        self.en.tts_client = SimpleNamespace(request_speech=tts)
        self.adapter = self.m.DialogueInput(self.an)
        self.behavior = self.m.DialogueBehavior(self.bn)
        self.executor = self.m.DialogueExecutor(self.en)
        self.voice.publish(SimpleNamespace(data=False))
        self.bus.pump()
        self.advance(1)

    def set_decision(self, row):
        self.bn.energy_behavior = SimpleNamespace(row=row, received=self.bus.now, transit=0)
        self.en._speech_decision, self.en._speech_received, self.en._speech_transit = row, self.bus.now, 0

    def advance(self, seconds):
        self.bus.now += seconds
        self.set_decision(self.bn.energy_behavior.row)
        self.behavior.tick()
        self.bus.pump()

    def say(self, text):
        self.asr.publish(SimpleNamespace(sentence=text, confidence=.9))
        self.bus.pump()

    def poll(self):
        self.executor.poll()
        self.bus.pump()

    def test_real_chain_mocked_transport(self):
        self.say("paroles ambiantes")
        self.assertFalse(self.bus.calls)
        self.assertFalse(any(t == self.m.INPUT for t, _ in self.bus.history))
        self.say("Qbo, quel est ton état énergétique ?")
        self.assertEqual(self.behavior.session.phase, "INTERPRETING")
        self.assertEqual(self.bus.calls[0][0], "/aiml/dialogue_turn")
        self.poll()
        self.assertEqual(self.behavior.session.phase, "SPEAKING")
        self.assertEqual(self.bus.calls[1][0], "TTS")
        self.assertIn("batterie", self.bus.calls[1][1])
        self.poll()
        self.advance(1)
        self.assertEqual(self.behavior.session.phase, "WAITING")
        for topic, msg in self.bus.history:
            if topic == self.m.STATE:
                self.assertNotIn("text", json.loads(msg.payload_json))
        self.advance(21)
        self.assertEqual(self.behavior.session.phase, "IDLE")

    def test_tts_and_guard_inhibit_input(self):
        self.voice.publish(SimpleNamespace(data=True))
        self.bus.pump()
        self.say("Qbo test")
        self.voice.publish(SimpleNamespace(data=False))
        self.bus.pump()
        self.say("Qbo test")
        self.assertFalse(self.bus.calls)
        self.advance(1)
        self.say("Qbo test")
        self.assertEqual(len(self.bus.calls), 1)

    def test_stale_window_and_duplicate_asr_drop(self):
        self.bus.now += 2
        self.say("Qbo test")
        self.assertFalse(self.bus.calls)
        self.advance(.1)
        self.bus.pubs["/listen"].append("other")
        self.say("Qbo test")
        self.assertFalse(self.bus.calls)

    def test_explicit_hearing_and_context_without_wake(self):
        response = self.behavior.on_test(None, SimpleNamespace())
        self.assertFalse(response.success)
        self.bn.params["dialogue_test_enabled"] = True
        response = self.behavior.on_test(None, SimpleNamespace())
        self.assertTrue(response.success)
        self.bus.pump()
        self.assertEqual(self.bus.calls[0], ("TTS", HEARING_QUESTION))
        self.poll()
        self.advance(1)
        self.say("Oui")
        self.assertEqual(self.bus.calls[1][1].question_kind, "HEARING_TEST")
        self.poll()
        self.poll()
        self.assertEqual(self.behavior.session.outcome, "COMPLETED")
        self.assertEqual(self.behavior.session.last_class, "ACCEPT")

    def test_energy_preempts_and_no_speak_on_critical(self):
        self.say("Qbo test")
        self.set_decision(decision(**EMPTY))
        self.behavior.tick()
        self.poll()
        self.assertEqual(self.behavior.session.phase, "IDLE")
        self.assertEqual(len(self.bus.calls), 1)
        self.assertFalse(self.executor.speaking())

    def test_d5_only_correlated_recharge_confirmation_opens_window(self):
        self.set_decision(decision(**LOW))
        self.behavior.energy_announced("a"*32, "RECHARGE")
        def result(ident, status):
            self.m.publish_event(self.en, self.ann, "action_executor", "ENERGY_ANNOUNCEMENT_RESULT",
                                 {"announcement_id": ident, "kind": "RECHARGE", "result": status})
            self.bus.pump()
        result("b"*32, "TTS_CONFIRMED")
        self.assertEqual(self.behavior.session.phase, "IDLE")
        result("a"*32, "REQUESTED")
        self.assertEqual(self.behavior.session.phase, "IDLE")
        result("a"*32, "TTS_CONFIRMED")
        self.advance(1)
        self.assertEqual(self.behavior.session.phase, "WAITING")
        self.say("Oui")
        self.assertEqual(self.bus.calls[0][1].reply_to, "a"*32)
        self.assertEqual(self.bus.calls[0][1].question_kind, "RECHARGE_REQUEST")

    def test_energy_executor_rejects_dialogue_during_d5(self):
        self.en._speech_next = ("a"*32, "RECHARGE", 1, 100)
        self.say("Qbo test")
        self.assertFalse(self.bus.calls)
        self.assertEqual(self.behavior.session.outcome, "OPERATION_FAILED_INTERPRET")

    def test_manual_stop_closes_exchange(self):
        self.say("Qbo")
        row = decision()
        row["observed"]["active_profiles"].remove("CONVERSATION_ENGINE")
        self.set_decision(row)
        self.behavior.tick()
        self.bus.pump()
        self.say("bonjour")
        self.assertFalse(self.bus.calls)
        self.assertEqual(self.behavior.session.outcome, "ENERGY_OR_PROFILE_UNAVAILABLE")


if __name__ == "__main__":
    unittest.main()
