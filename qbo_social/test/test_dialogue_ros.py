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
        self.recharge_answer = ("ACCEPT", -1)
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
            delay = -1
            if req.question_kind == "RECHARGE_REQUEST":
                label, delay = self.bus.recharge_answer
            result = SimpleNamespace(version=1, success=True, exchange_id=req.exchange_id,
                                     turn_id=req.turn_id, reply_to=req.reply_to,
                                     reply_class=label, intent_id="energy.status" if label == "READ_REQUEST" else "",
                                     reason="FAKE", response_text="", defer_seconds=delay)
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
        self.bn.energy_behavior = SimpleNamespace(row=row, received=self.bus.now, transit=0, stamp=100)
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

    def test_recharge_delay_actual_behavior_scheduler_and_critical_priority(self):
        from types import MethodType
        from qbo_social.energy_speech import speech_kind
        from test_energy_policy import CHARGE_CC
        import sys
        # The real Behavior Engine admission method uses the real dialogue
        # boundary and the same intent publisher. All endpoints are faked.
        fake = sys.modules
        fake["rclpy.node"].Node = object
        fake["rclpy.executors"].ExternalShutdownException = RuntimeError
        fake["qbo_msgs.msg"].WorldState = fake["qbo_msgs.msg"].DecisionTrace = FakeMessage
        module = load("recharge_behavior_fake", ROOT/"qbo_social/behavior_engine.py")
        engine = SimpleNamespace(dialogue=self.behavior, _announcement_pending=None,
                    _unique_executor=lambda _: True, get_clock=self.bn.get_clock,
                    get_logger=lambda: SimpleNamespace(info=lambda *_: None),
                    announcement_pub=self.bn.create_publisher(None, "/qbo_social/energy_announcement_intent", 10))
        engine._emit_announcement = MethodType(module.SocialBehaviorEngine._emit_announcement, engine)
        engine._consider = MethodType(module.SocialBehaviorEngine._consider_energy_announcement, engine)
        def consider(row=None, proposal=None):
            if row is not None:
                self.set_decision(row)
            engine.energy_behavior = self.bn.energy_behavior
            engine._consider({"decision_fresh": True}, proposal)
            self.bus.pump()
        def intents():
            return [json.loads(msg.payload_json) for topic,msg in self.bus.history
                    if topic == "/qbo_social/energy_announcement_intent"]
        def confirm(ident):
            self.m.publish_event(self.en, self.ann, "action_executor", "ENERGY_ANNOUNCEMENT_RESULT",
                                 {"announcement_id": ident, "kind": "RECHARGE", "result": "TTS_CONFIRMED"})
            self.bus.pump()
        consider(decision(**LOW))
        self.assertEqual(len(intents()), 1)
        confirm(intents()[0]["announcement_id"])
        self.advance(1)
        self.bus.recharge_answer = ("DEFER", 300)
        self.say("Dans cinq minutes")
        self.poll()
        self.poll()
        self.assertEqual(self.behavior.recharge.state(self.bus.now)["requested_delay_s"], 300)
        self.advance(299)
        consider()
        self.assertEqual(len(intents()), 1)
        self.advance(1)
        consider()
        self.assertEqual(len(intents()), 2)
        consider()
        self.assertEqual(len(intents()), 2)
        confirm(intents()[1]["announcement_id"])
        self.advance(1)
        self.say("Dans cinq minutes")
        self.poll()
        self.poll()
        # A critical decision escalates while the second delay is running.
        consider(decision(**EMPTY), {"intent_type": "ENERGY_OPERATOR_ATTENTION"})
        self.assertEqual(intents()[-1]["kind"], "BATTERY_CRITICAL")
        self.assertEqual(len(intents()), 3)
        consider(decision(battery=CHARGE_CC))
        self.advance(1000)
        consider()
        self.assertEqual(len(intents()), 3)
        self.assertEqual(self.behavior.recharge.state(self.bus.now)["last_outcome"],
                         "EXTERNAL_SUPPLY_DECLARED")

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

    def with_memory(self):
        import tempfile
        from qbo_social.dialogue_memory import DialogueMemoryWriter
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.db = Path(self.temp.name) / "dialogue.sqlite3"
        self.behavior.memory = DialogueMemoryWriter(self.db)
        self.addCleanup(self.behavior.close)
        self.bn.energy_behavior.stamp = 100
        self.bn.energy_behavior.row.update(world_stamp_ns=90, observation_stamp_ns=80,
                                          energy_history_session_id="e"*32)

    def test_journal_real_chain_and_quiet_privacy(self):
        from qbo_social.dialogue_memory import exchange_events, recent_exchanges
        from qbo_social.dialogue_session_check import qualified_exchange
        self.with_memory()
        self.say("unaddressed private ambient text")
        self.say("Cubéo, quel est ton état énergétique ?")
        ident = self.behavior.session.exchange_id
        self.poll()
        self.poll()
        self.advance(1)
        self.advance(21)
        w = self.behavior.memory
        self.assertTrue(w.close())
        self.assertEqual(w.status()["dropped"], 0, w.status())
        rows = exchange_events(self.db, ident)
        self.assertTrue(qualified_exchange(rows, w.run_id, "USER_QUERY"), rows)
        self.assertEqual(len(recent_exchanges(self.db)), 1)
        private = exchange_events(self.db, ident, show_text=True)
        self.assertNotIn("ambient", str(private))
        self.assertEqual([r["text"] for r in private if r["event_type"] == "HUMAN_RECOGNIZED"],
                         ["Cubéo, quel est ton état énergétique ?"])
        self.assertEqual([r["text"] for r in private if r["event_type"] == "AIML_INTENT"],
                         ["quel est ton état énergétique ?"])

    def test_journal_hearing_question_and_answer(self):
        from qbo_social.dialogue_memory import exchange_events
        from qbo_social.dialogue_session_check import qualified_exchange
        self.with_memory()
        self.bn.params["dialogue_test_enabled"] = True
        res = self.behavior.on_test(None, SimpleNamespace())
        self.bus.pump()
        self.poll()
        self.advance(1)
        self.say("Oui")
        self.poll()
        self.poll()
        w = self.behavior.memory
        self.assertTrue(w.close())
        self.assertEqual(w.status()["dropped"], 0)
        rows = exchange_events(self.db, res.message)
        self.assertTrue(qualified_exchange(rows, w.run_id, "HEARING_TEST"), rows)

    def test_journal_d5_recharge_same_exchange_and_no_false_charge(self):
        from qbo_social.dialogue_memory import exchange_events, recent_exchanges
        self.with_memory()
        self.set_decision(decision(**LOW))
        self.bn.energy_behavior.stamp = 100
        ident = "a"*32
        self.behavior.energy_announced(ident, "RECHARGE")
        self.m.publish_event(self.en, self.ann, "action_executor", "ENERGY_ANNOUNCEMENT_RESULT",
                             {"announcement_id": ident, "kind": "RECHARGE", "result": "REQUESTED"})
        self.bus.pump()
        self.m.publish_event(self.en, self.ann, "action_executor", "ENERGY_ANNOUNCEMENT_RESULT",
                             {"announcement_id": ident, "kind": "RECHARGE", "result": "TTS_CONFIRMED"})
        self.bus.pump()
        self.advance(1)
        exchange = self.behavior.session.exchange_id
        self.say("Oui")
        self.poll()
        self.poll()
        w = self.behavior.memory
        self.assertTrue(w.close())
        self.assertEqual(w.status()["dropped"], 0)
        exchanges = recent_exchanges(self.db)
        self.assertEqual({r["kind"] for r in exchanges}, {"RECHARGE_REQUEST", "RECHARGE_FOLLOWUP"})
        followup = next(r for r in exchanges if r["kind"] == "RECHARGE_FOLLOWUP")
        tracking = exchange_events(self.db, followup["exchange_id"])
        self.assertTrue(any(r["result"] == "WAITING_FOR_CONNECTION" for r in tracking))
        self.assertTrue(any(r["context"]["recharge_followup"]["episode_id"] == followup["exchange_id"]
                            for r in tracking if r["event_type"] == "FOLLOWUP_STATE"))
        rows = exchange_events(self.db, exchange)
        self.assertEqual([r["event_type"] for r in rows].count("OPEN"), 1)
        speech = next(r for r in rows if r["event_type"] == "SPEECH_INTENT")
        human = next(r for r in rows if r["event_type"] == "HUMAN_RECOGNIZED")
        self.assertEqual(speech["turn_id"], ident)
        self.assertEqual(human["reply_to"], ident)
        self.assertTrue(all(r["action_executed"] == 0 and r["audible_confirmed"] is None for r in rows))

    def test_real_probe_metadata_from_mocked_defer_and_charge(self):
        self._probe_metadata_for_delay(300, "Dans cinq minutes")

    def test_real_probe_metadata_one_minute(self):
        self._probe_metadata_for_delay(60, "Dans une minute")

    def _probe_metadata_for_delay(self, delay, text):
        from qbo_social.dialogue_memory import exchange_events
        from test_energy_policy import CHARGE_CC
        probe = load("probe_recharge_d6_5_fake", ROOT/"scripts/probe_recharge_d6_5.py")
        self.set_decision(decision(**LOW))
        self.with_memory()
        self.behavior.energy_announced("a"*32, "RECHARGE")
        episode = self.behavior.recharge.episode_id
        for status in ("REQUESTED", "TTS_CONFIRMED"):
            self.m.publish_event(self.en, self.ann, "action_executor", "ENERGY_ANNOUNCEMENT_RESULT",
                                 {"announcement_id": "a"*32, "kind": "RECHARGE", "result": status})
            self.bus.pump()
        self.advance(1)
        exchange = self.behavior.session.exchange_id
        self.bus.recharge_answer = ("DEFER", delay)
        self.say(text)
        self.poll()
        self.poll()
        self.advance(5)
        self.set_decision(decision(battery=CHARGE_CC))
        self.behavior.tick()
        self.bus.pump()
        w = self.behavior.memory
        self.assertTrue(w.close())
        self.assertEqual(w.status()["dropped"], 0)
        rows = exchange_events(self.db, exchange)
        epi = exchange_events(self.db, episode)
        self.assertTrue(probe.durable_exchange(rows, epi, w.run_id, "a"*32, exchange, episode, delay),
                        [(r["event_type"], r["result"]) for r in rows + epi])
        self.assertFalse(probe.durable_exchange(rows, epi, w.run_id, "b"*32, exchange, episode, delay))
        self.assertFalse(probe.durable_exchange(rows, epi, w.run_id, "a"*32, exchange, episode,
                                                60 if delay == 300 else 300))
        self.assertIsNone(probe.safety_issue(decision(**LOW)))
        self.assertTrue(probe.safety_issue(decision(**EMPTY)))

    def test_journal_memory_failure_never_blocks_dialogue(self):
        self.with_memory()
        self.behavior.memory.close()
        self.say("Qbo, quelle est ta tension ?")
        self.poll()
        self.poll()
        self.advance(1)
        self.assertEqual(self.behavior.session.phase, "WAITING")
        self.assertGreater(self.behavior.memory_status()["dropped"], 0)

    def test_journal_late_tts_result_not_applied_after_stop(self):
        from qbo_social.dialogue_memory import exchange_events
        self.with_memory()
        self.say("Qbo, quelle est ta tension ?")
        ident = self.behavior.session.exchange_id
        self.poll() # AIML result delivered; speech already issued
        row = decision()
        row["observed"]["active_profiles"].remove("VOICE_INPUT")
        self.set_decision(row)
        self.behavior.tick()
        self.poll()
        self.assertTrue(self.behavior.memory.close())
        rows = exchange_events(self.db, ident)
        r = next(r for r in rows if r["event_type"] == "SPEECH_RESULT")
        self.assertEqual(r["result"], "CONFIRMED")
        self.assertEqual(r["applied"], 0)
        self.assertEqual(self.behavior.session.phase, "IDLE")


if __name__ == "__main__":
    unittest.main()
