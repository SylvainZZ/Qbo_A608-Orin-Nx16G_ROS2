"""D6.3 restricted ROS boundary. No generic intent, profile or HA endpoint."""
from collections import deque
from dataclasses import asdict
import json
import time
import uuid
from types import SimpleNamespace

from qbo_msgs.msg import BehaviorIntent, ListenResult, SocialEvent
from std_msgs.msg import Bool
from std_srvs.srv import Trigger
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy

from qbo_social.clients.dialogue_client import DialogueClient, Turn, ID, CLASSES, validate_reply
from qbo_social.dialogue_session import (
    DialogueSession, admitted_text, clean_text, operational, ready, GUARD_S, WINDOW_S,
)
from qbo_social.energy_speech import speech_kind, test_ready, PHRASES
from qbo_social.dialogue_memory import DialogueMemoryWriter, DEFAULT_DB, energy_context
from qbo_social.recharge_followup import RechargeFollowup

STATE = "/qbo_social/dialogue_state"
INPUT = "/qbo_social/dialogue_input"
INTENT = "/qbo_social/dialogue_intent"
RESULT = "/qbo_social/dialogue_result"
ANNOUNCEMENT = "/qbo_social/energy_announcement_result"
BEHAVIOR = "qbo_social_behavior_engine"
ADAPTER = "qbo_social_event_adapter"
EXECUTOR = "qbo_social_action_executor"


def unique(node, topic, name, *, subscriber=False):
    try:
        endpoints = (node.get_subscriptions_info_by_topic(topic) if subscriber
                     else node.get_publishers_info_by_topic(topic))
        # Observers may additionally subscribe to a restricted channel.
        if subscriber:
            return sum((p.node_name, p.node_namespace) == (name, "/") for p in endpoints) == 1
        return [(p.node_name, p.node_namespace) for p in endpoints] == [(name, "/")]
    except Exception:
        return False


def unique_node(node, name):
    return [(n, ns) for n, ns in node.get_node_names_and_namespaces() if n == name] == [(name, "/")]


def fresh_stamp(node, msg, max_age=3.0):
    stamp = msg.stamp.sec * 1_000_000_000 + msg.stamp.nanosec
    age = (node.get_clock().now().nanoseconds - stamp) / 1e9
    return stamp if stamp > 0 and -0.5 <= age < max_age else 0


def read_event(node, msg, topic, name, source, kind, max_age=3.0):
    try:
        if (msg.source != source or msg.event_type != kind
                or not fresh_stamp(node, msg, max_age) or not unique(node, topic, name)):
            return None
        row = json.loads(msg.payload_json)
        return row if isinstance(row, dict) else None
    except (TypeError, ValueError, AttributeError, OverflowError):
        return None


def publish_event(node, pub, source, kind, row):
    msg = SocialEvent()
    msg.header.stamp = msg.stamp = node.get_clock().now().to_msg()
    msg.header.frame_id = "qbo_social"
    msg.source, msg.event_type = source, kind
    msg.payload_json = json.dumps(row, ensure_ascii=False, allow_nan=False)
    pub.publish(msg)


class DialogueInput:
    """Discard unaddressed ASR results before publishing any SBE event.

    /listen carries no capture timestamp. A received, qualified utterance is
    not a verified identity or proof of when a person started talking.
    """
    def __init__(self, node):
        self.node = node
        self.pub = node.create_publisher(SocialEvent, INPUT, 10)
        self.window = None
        self.window_stamp = 0
        self.window_until = 0.0
        self.last_state_s = -100.0
        self.tts = None
        self.tts_off_s = 0.0
        # The Pico publisher is RELIABLE / TRANSIENT_LOCAL (initial false).
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.state_sub = node.create_subscription(SocialEvent, STATE, self.on_state, 10)
        self.tts_sub = node.create_subscription(Bool, "/tts_active", self.on_tts, qos)
        self.listen_sub = node.create_subscription(ListenResult, "/listen", self.on_listen, 10)

    def on_tts(self, msg):
        self.tts = msg.data
        if not msg.data:
            self.tts_off_s = time.monotonic()

    def on_state(self, msg):
        row = read_event(self.node, msg, STATE, BEHAVIOR, "behavior_engine", "DIALOGUE_STATE", 1.5)
        if row is None:
            return
        stamp = fresh_stamp(self.node, msg, 1.5)
        if stamp <= self.window_stamp:
            return
        self.window_stamp = stamp
        now = time.monotonic()
        self.last_state_s = now
        self.window = None
        self.window_until = 0.0
        remaining = row.get("window_remaining_s")
        ident = row.get("exchange_id")
        if (row.get("phase") == "WAITING" and isinstance(ident, str) and ID.fullmatch(ident)
                and type(remaining) in (float, int) and 0 < remaining <= WINDOW_S):
            transit = max(0.0, (self.node.get_clock().now().nanoseconds - stamp) / 1e9)
            self.window = ("WAITING", ident)
            self.window_until = now + max(0.0, remaining - transit)
        elif row.get("phase") == "IDLE" and row.get("accept_wake") is True:
            self.window = ("IDLE", "")
            self.window_until = now + 1.5

    def on_listen(self, msg):
        now = time.monotonic()
        if (self.window is None or now >= self.window_until or now - self.last_state_s >= 1.5
                or self.tts is not False or now - self.tts_off_s < GUARD_S
                or not unique(self.node, "/tts_active", "qbo_tts_pico")
                or not unique(self.node, "/listen", "qbo_listen")
                or not unique(self.node, STATE, BEHAVIOR)):
            return
        phase, ident = self.window
        if not admitted_text(msg.sentence, msg.confidence, phase):
            return
        publish_event(self.node, self.pub, "event_adapter", "DIALOGUE_INPUT",
                      {"window_id": ident, "text": msg.sentence, "confidence": msg.confidence})


class DialogueBehavior:
    def __init__(self, node):
        self.node = node
        self.session = DialogueSession()
        self.recharge = RechargeFollowup()
        self._recharge_record = None
        self._recharge_signature = None
        self.state_pub = node.create_publisher(SocialEvent, STATE, 10)
        self.intent_pub = node.create_publisher(BehaviorIntent, INTENT, 10)
        self.input_sub = node.create_subscription(SocialEvent, INPUT, self.on_input, 10)
        self.result_sub = node.create_subscription(SocialEvent, RESULT, self.on_result, 10)
        self.energy_sub = node.create_subscription(SocialEvent, ANNOUNCEMENT, self.on_energy_result, 10)
        node.declare_parameter("dialogue_test_enabled", False)
        self.test_srv = node.create_service(Trigger, "/qbo_social/test_dialogue", self.on_test)
        self.timer = node.create_timer(0.25, self.tick)
        self.input_stamp = 0
        self.energy_pending = None
        self.last_test = -1000.0
        self.memory = None
        self._memory_error = None
        self._memory_dropped = 0
        self._memory_session = None
        self._memory_phase = None
        self._memory_open = {}
        self._memory_operations = {}
        self._memory_alarms = {}
        node.declare_parameter("dialogue_memory_enabled", False)
        node.declare_parameter("dialogue_memory_db", DEFAULT_DB)
        node.declare_parameter("dialogue_memory_retention_days", 90)
        if node.get_parameter("dialogue_memory_enabled").value:
            try:
                self.memory = DialogueMemoryWriter(
                    node.get_parameter("dialogue_memory_db").value,
                    node.get_parameter("dialogue_memory_retention_days").value)
            except Exception as exc:
                self._memory_error = type(exc).__name__

    def memory_status(self):
        if self.memory is not None:
            status = self.memory.status()
            if self._memory_error is not None:
                status["error"] = self._memory_error
                status["dropped"] += self._memory_dropped
            return status
        return {"state": "FAILED" if self._memory_error else "DISABLED", "error": self._memory_error}

    def remember(self, ident, kind, event_type, **fields):
        if self.memory is None:
            return
        try:
            row = self.decision()
            context = energy_context(row, getattr(self.node.energy_behavior, "stamp", None))
            if self.recharge.episode_id or kind == "RECHARGE_FOLLOWUP":
                context["recharge_followup"] = self.recharge.state(time.monotonic())
            self.memory.submit(ident, kind, event_type, context=context, **fields)
        except Exception as exc:
            # Memory is observational: an error cannot inhibit D5 or dialogue.
            self._memory_error = type(exc).__name__
            self._memory_dropped += 1

    def memory_open(self, ident, kind):
        if self.memory is not None and ident not in self._memory_open:
            self._memory_open[ident] = kind
            self.remember(ident, kind, "OPEN")

    def memory_close(self, ident, reason):
        kind = self._memory_open.pop(ident, None)
        if kind is not None:
            self.remember(ident, kind, "CLOSE", result=reason)

    def sync_memory(self):
        if self.memory is None:
            return
        s = self.session
        previous = self._memory_session
        if previous is not None and (s.exchange_id != previous or s.phase == "IDLE"):
            self.memory_close(previous, s.outcome if s.exchange_id == previous else "REPLACED")
            self._memory_session, self._memory_phase = None, None
        if s.phase != "IDLE":
            self.memory_open(s.exchange_id, s.kind)
            if s.phase == "WAITING" and (self._memory_session != s.exchange_id or self._memory_phase != "WAITING"):
                self.remember(s.exchange_id, s.kind, "WINDOW_OPEN", turn_id=s.turn_id or None)
            self._memory_session, self._memory_phase = s.exchange_id, s.phase

    def sync_recharge(self, now):
        state = self.recharge.state(now)
        episode = state["episode_id"]
        # Never write periodic countdowns: only changed state/reason/attempt/reply.
        signature = tuple(state[k] for k in ("episode_id", "state", "reason",
                          "attempts", "reply_class", "requested_delay_s", "scheduled_delay_s",
                          "pending_announcement_id", "reply_exchange_id"))
        if self._recharge_record is not None and episode != self._recharge_record:
            self.memory_close(self._recharge_record, state["last_outcome"] or "REPLACED")
        if episode is not None and signature != self._recharge_signature:
            self.memory_open(episode, "RECHARGE_FOLLOWUP")
            self.remember(episode, "RECHARGE_FOLLOWUP", "FOLLOWUP_STATE", result=state["reason"])
        self._recharge_record, self._recharge_signature = episode, signature
        return state

    def update_recharge(self, row, now):
        self.recharge.observe(row, now)
        return self.sync_recharge(now)

    def close(self):
        if self.memory is None:
            return
        for ident in list(self._memory_open):
            self.memory_close(ident, "SERVICE_STOPPED")
        self.memory.close(timeout=5.0)

    def decision(self):
        behavior = self.node.energy_behavior
        if behavior.row is not None and behavior.transit + time.monotonic() - behavior.received < 3.0:
            return behavior.row
        return None

    def tick(self):
        now = time.monotonic()
        row = self.decision()
        recharge = self.update_recharge(row, now)
        if self.energy_pending and now >= self.energy_pending[2]:
            self.energy_pending = None
        if self.session.phase != "IDLE" and (not operational(row) or self.energy_pending):
            self.session.close("ENERGY_OR_PROFILE_UNAVAILABLE")
        self.session.tick(now)
        self.sync_memory()
        for key, operation in list(self._memory_operations.items()):
            if now >= operation[2]:
                del self._memory_operations[key]
        for ident, alarm in list(self._memory_alarms.items()):
            if now >= alarm[2]:
                self.memory_close(alarm[0], "ANNOUNCEMENT_RESULT_TIMEOUT")
                del self._memory_alarms[ident]
        state = self.session.state(now, ready(row) and self.energy_pending is None
                                   and unique(self.node, INTENT, EXECUTOR, subscriber=True))
        state["memory"] = self.memory_status()
        state["recharge_followup"] = recharge
        publish_event(self.node, self.state_pub, "behavior_engine", "DIALOGUE_STATE", state)

    def dispatch(self, command, *, parent_turn=None):
        if command is None:
            self.tick()
            return
        if not unique(self.node, INTENT, EXECUTOR, subscriber=True):
            self.session.close("EXECUTOR_UNAVAILABLE")
            self.tick()
            return
        msg = BehaviorIntent()
        msg.header.stamp = msg.stamp = self.node.get_clock().now().to_msg()
        msg.header.frame_id = "qbo_social"
        msg.intent_type = "DIALOGUE_" + command["action"]
        msg.priority = 0.4
        msg.reason = command["question_kind"]
        msg.payload_json = json.dumps(command, ensure_ascii=False, allow_nan=False)
        self.intent_pub.publish(msg)
        self.sync_memory()
        if self.memory is not None:
            ident, turn, kind, action = (command[k] for k in ("exchange_id", "turn_id", "question_kind", "action"))
            reply = command.get("reply_to") or parent_turn
            self._memory_operations[(ident, turn, action)] = (kind, reply, time.monotonic() + 180)
            self.remember(ident, kind, "AIML_INTENT" if action == "INTERPRET" else "SPEECH_INTENT",
                          turn_id=turn, reply_to=reply, event_stamp_ns=fresh_stamp(self.node, msg),
                          text=command["text"])
        self.tick()

    def on_input(self, msg):
        row = read_event(self.node, msg, INPUT, ADAPTER, "event_adapter", "DIALOGUE_INPUT")
        decision = self.decision()
        if (row is None or set(row) != {"window_id", "text", "confidence"}
                or self.energy_pending or not operational(decision)):
            return
        if self.session.phase == "IDLE" and not ready(decision):
            return
        stamp = fresh_stamp(self.node, msg)
        if stamp <= self.input_stamp:
            return
        self.input_stamp = stamp
        self.tick()
        previous = self.session.exchange_id
        command = self.session.utterance(row["text"], row["confidence"], row["window_id"], time.monotonic())
        if command is not None:
            self.sync_memory()
            self.remember(command["exchange_id"], command["question_kind"], "HUMAN_RECOGNIZED",
                          turn_id=command["turn_id"], reply_to=command["reply_to"] or None,
                          text=row["text"], confidence=row["confidence"], event_stamp_ns=stamp)
        elif self.session.exchange_id != previous and self.session.phase == "WAITING":
            self.memory_open(self.session.exchange_id, self.session.kind)
            self.remember(self.session.exchange_id, self.session.kind, "WAKE_ACCEPTED",
                          text=row["text"], confidence=row["confidence"], event_stamp_ns=stamp)
        self.dispatch(command)

    def on_result(self, msg):
        row = read_event(self.node, msg, RESULT, EXECUTOR, "action_executor", "DIALOGUE_RESULT")
        if row is None:
            return
        action, ident, turn_id = (row.get(k) for k in ("action", "exchange_id", "turn_id"))
        if (action not in ("INTERPRET", "SPEAK") or not isinstance(ident, str)
                or not ID.fullmatch(ident) or not isinstance(turn_id, str) or not ID.fullmatch(turn_id)):
            return
        now = time.monotonic()
        session, decision = self.session, self.decision()
        current = session.matches(ident, turn_id, action, now)
        operation = self._memory_operations.pop((ident, turn_id, action), None)
        if not current and operation is None:
            self.tick()
            return
        kind, reply = (session.kind, session.reply_to or None) if operation is None else operation[:2]
        status = row.get("status")
        if status not in ("CONFIRMED", "REFUSED", "FAILED", "INDETERMINATE"):
            status = "INVALID_RESULT"
        result = None
        if action == "INTERPRET" and status == "CONFIRMED":
            try:
                fields = row["linguistic"]
                turn = Turn(ident, turn_id, reply or "", kind, "")
                result = validate_reply(turn, SimpleNamespace(
                    version=1, success=True, exchange_id=ident, turn_id=turn_id,
                    reply_to=row["reply_to"], reply_class=fields["reply_class"],
                    intent_id=fields["intent_id"], reason=fields["reason"],
                    response_text=fields["response_text"], defer_seconds=fields["defer_seconds"]))
            except (TypeError, ValueError, KeyError, AttributeError):
                status = "INVALID_RESULT"
        applied = bool(current and not self.energy_pending and operational(decision) and status == "CONFIRMED")
        if operation is not None:
            metadata = {}
            if result is not None:
                metadata = dict(reply_class=result.reply_class, intent_id=result.intent_id,
                                aiml_reason=result.reason,
                                requested_delay_s=result.defer_seconds if result.defer_seconds > 0 else None)
            self.remember(ident, kind, "AIML_RESULT" if action == "INTERPRET" else "SPEECH_RESULT",
                          turn_id=turn_id, reply_to=reply, result=status, applied=applied,
                          event_stamp_ns=fresh_stamp(self.node, msg), **metadata)
        if not current:
            self.tick()
            return
        if self.energy_pending or not operational(decision):
            session.close("ENERGY_OR_PROFILE_UNAVAILABLE")
        elif status != "CONFIRMED":
            session.close("INVALID_LINGUISTIC_RESULT" if status == "INVALID_RESULT"
                          else "OPERATION_FAILED_" + action)
        elif action == "SPEAK":
            session.spoken(now)
        else:
            if session.kind == "RECHARGE_REQUEST":
                self.recharge.human_reply(ident, result, now)
                self.sync_recharge(now)
            self.dispatch(session.interpreted(result, decision, now), parent_turn=turn_id)
            return
        self.tick()

    def energy_announced(self, ident, kind):
        # D5 independently issues its fixed warning even if dialogue is down.
        self.session.close("ENERGY_ANNOUNCEMENT")
        self.sync_memory()
        now = time.monotonic()
        if kind == "RECHARGE":
            self.recharge.observe(self.decision(), now)
            self.recharge.announced(ident, now)
            self.sync_recharge(now)
        deadline = now + 165.0
        self.energy_pending = (ident, kind, deadline)
        if self.memory is not None and kind in PHRASES:
            exchange = uuid.uuid4().hex
            memory_kind = "RECHARGE_REQUEST" if kind == "RECHARGE" else "ENERGY_TEST" if kind == "TEST" else kind
            self._memory_alarms[ident] = (exchange, memory_kind, deadline)
            self.memory_open(exchange, memory_kind)
            self.remember(exchange, memory_kind, "SPEECH_INTENT", turn_id=ident, text=PHRASES[kind])
        self.tick()

    def on_energy_result(self, msg):
        row = read_event(self.node, msg, ANNOUNCEMENT, EXECUTOR, "action_executor",
                         "ENERGY_ANNOUNCEMENT_RESULT")
        if row is None:
            return
        ident, kind, status = (row.get(k) for k in ("announcement_id", "kind", "result"))
        if (not isinstance(ident, str) or not isinstance(kind, str) or kind not in PHRASES
                or status not in ("REQUESTED", "TTS_CONFIRMED", "TTS_FAILED", "INDETERMINATE",
                                  "EXPIRED", "CANCELED", "SUPPRESSED", "REFUSED")):
            return
        current = self.energy_pending is not None and (ident, kind) == self.energy_pending[:2]
        alarm = self._memory_alarms.get(ident)
        expected_kind = "RECHARGE_REQUEST" if kind == "RECHARGE" else "ENERGY_TEST" if kind == "TEST" else kind
        if alarm is not None and alarm[1] != expected_kind:
            alarm = None
        if status == "REQUESTED":
            if alarm is not None and len(alarm) == 3:
                self.remember(alarm[0], alarm[1], "SPEECH_REQUESTED", turn_id=ident,
                              result=status, event_stamp_ns=fresh_stamp(self.node, msg))
                self._memory_alarms[ident] = (*alarm, True)
            return
        if not current and alarm is None:
            return
        decision = self.decision()
        opens = bool(current and kind == "RECHARGE" and status == "TTS_CONFIRMED"
                     and operational(decision) and (speech_kind(decision) == "RECHARGE"
                         or decision["observed"].get("source") in ("EXTERNAL_CHARGE_DECLARED", "EXTERNAL_FULL_DECLARED")))
        if alarm is not None:
            self._memory_alarms.pop(ident, None)
            self.remember(alarm[0], alarm[1], "SPEECH_RESULT", turn_id=ident, result=status,
                          applied=opens, event_stamp_ns=fresh_stamp(self.node, msg))
            if not opens:
                self.memory_close(alarm[0], "ANNOUNCEMENT_" + status)
        if current:
            self.energy_pending = None
            now = time.monotonic()
            if opens:
                self.session.start_recharge(ident, now, exchange_id=alarm[0] if alarm else None)
            if kind == "RECHARGE":
                self.recharge.observe(decision, now)
                self.recharge.terminal(ident, status, now, self.session.exchange_id if opens else None)
                self.sync_recharge(now)
        self.tick()

    def on_test(self, request, response):
        now = time.monotonic()
        row = self.decision()
        if (not self.node.get_parameter("dialogue_test_enabled").value
                or self.session.phase != "IDLE" or self.energy_pending
                or not ready(row) or not test_ready(row)
                or not unique(self.node, INTENT, EXECUTOR, subscriber=True)
                or now - self.last_test < 60):
            response.success = False
            response.message = "Test disabled, busy, cooldown or profiles/energy not ready"
            return response
        self.last_test = now
        command = self.session.start_hearing(now)
        response.success, response.message = True, self.session.exchange_id
        self.dispatch(command)
        return response


class DialogueExecutor:
    """Exactly one outstanding restricted operation; D5 owns priority."""
    def __init__(self, node):
        self.node = node
        self.client = DialogueClient(node)
        self.pub = node.create_publisher(SocialEvent, RESULT, 10)
        self.sub = node.create_subscription(BehaviorIntent, INTENT, self.on_intent, 10)
        self.timer = node.create_timer(0.2, self.poll)
        self.pending = None
        self.seen = deque(maxlen=256)
        self.last_stamp = 0

    def speaking(self):
        return self.pending is not None and self.pending[0]["action"] == "SPEAK"

    def decision(self):
        node = self.node
        if node._speech_decision is not None and node._speech_transit + time.monotonic() - node._speech_received < 3:
            return node._speech_decision
        return None

    def send_result(self, row, status, linguistic=None):
        data = {k: row[k] for k in ("action", "exchange_id", "turn_id")}
        data.update(status=status, audible_confirmed=None, action_executed=False)
        if linguistic is not None:
            data["linguistic"] = asdict(linguistic)
            data["reply_to"] = row["reply_to"]
        publish_event(self.node, self.pub, "action_executor", "DIALOGUE_RESULT", data)

    def on_intent(self, msg):
        try:
            row = json.loads(msg.payload_json)
            action = row["action"]
            stamp = fresh_stamp(self.node, msg)
            required = {"action", "exchange_id", "turn_id", "question_kind", "text"}
            if action == "INTERPRET":
                required.add("reply_to")
            if (action not in ("INTERPRET", "SPEAK") or set(row) != required
                    or msg.intent_type != "DIALOGUE_" + action or stamp <= self.last_stamp
                    or not unique(self.node, INTENT, BEHAVIOR)
                    or row["question_kind"] not in CLASSES
                    or not all(isinstance(row[k], str) and ID.fullmatch(row[k]) for k in ("exchange_id", "turn_id"))
                    or row["exchange_id"] == row["turn_id"] or not clean_text(row["text"])
                    or row["turn_id"] in self.seen):
                return
            if action == "INTERPRET":
                reply = row["reply_to"]
                if (not isinstance(reply, str) or (reply and not ID.fullmatch(reply))
                        or reply in (row["turn_id"], row["exchange_id"])
                        or (row["question_kind"] != "USER_QUERY" and not reply)):
                    return
            elif len(row["text"]) > 240:
                return
            self.last_stamp = stamp
            self.seen.append(row["turn_id"])
            node = self.node
            if (self.pending is not None or node._speech_next is not None or node._speech_inflight is not None
                    or not operational(self.decision())):
                self.send_result(row, "REFUSED")
                return
            if action == "INTERPRET":
                if not unique_node(node, "qbo_aiml"):
                    self.send_result(row, "REFUSED")
                    return
                turn = Turn(row["exchange_id"], row["turn_id"], row["reply_to"], row["question_kind"], row["text"])
                future = self.client.send(turn)
                turn = Turn(turn.exchange_id, turn.turn_id, turn.reply_to, turn.question_kind, "")
                deadline = time.monotonic() + 12.0
            else:
                if not unique_node(node, "qbo_tts_pico"):
                    self.send_result(row, "REFUSED")
                    return
                turn = None
                future = node.tts_client.request_speech(row["text"])
                deadline = time.monotonic() + 30.0
                if future is None:
                    self.send_result(row, "REFUSED")
                    return
            # Keep correlation only; no transcript in the outstanding record.
            meta = {k: v for k, v in row.items() if k != "text"}
            self.pending = (meta, turn, future, deadline)
        except (ValueError, TypeError, KeyError, AttributeError, OverflowError, RuntimeError):
            # Validated requests will expire at the behavior's deadline; never retry.
            return

    def poll(self):
        if self.pending is None:
            return
        row, turn, future, deadline = self.pending
        if not future.done() and time.monotonic() < deadline:
            return
        self.pending = None
        if not future.done():
            try:
                client = self.client.client if row["action"] == "INTERPRET" else self.node.tts_client.service
                client.remove_pending_request(future)
            except Exception:
                pass
            self.send_result(row, "INDETERMINATE")
            return
        try:
            result = future.result()
            if row["action"] == "INTERPRET":
                self.send_result(row, "CONFIRMED", validate_reply(turn, result))
            else:
                self.send_result(row, "CONFIRMED" if result.success is True else "FAILED")
        except Exception:
            self.send_result(row, "FAILED")
