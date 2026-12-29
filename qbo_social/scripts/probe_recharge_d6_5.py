#!/usr/bin/env python3
"""D6.5 real/passive: observe natural low battery, DEFER and charge declaration.

No test parameter, synthetic event, publisher or client. Never prolong a low
battery to observe a deadline. Exit 2 means incomplete, not a battery failure.
"""
import argparse
from datetime import datetime, timezone
import json
import time

from qbo_social.clients.dialogue_client import ID
from qbo_social.dialogue_memory import DEFAULT_DB, exchange_events
from qbo_social.dialogue_session_check import memory_ready
from qbo_social.energy_behavior import valid_decision
from qbo_social.energy_speech import speech_kind

PROFILES = {"MINIMAL", "VOICE_OUTPUT", "VOICE_INPUT", "CONVERSATION_ENGINE"}
EXTERNAL = {"EXTERNAL_CHARGE_DECLARED", "EXTERNAL_FULL_DECLARED"}
DECISION = "/qbo_social/energy_decision"
STATE = "/qbo_social/dialogue_state"
ANNOUNCEMENT = "/qbo_social/energy_announcement_result"


def valid_id(value):
    return isinstance(value, str) and bool(ID.fullmatch(value))


def declared_supply(row):
    return (valid_decision(row) and not row["confirmation_pending"]
            and row["mode"] in ("CHARGING", "EXTERNAL_POWER", "LOW_BATTERY")
            and row["observed"].get("source") in EXTERNAL
            and not any(row.get(k) for k in ("missing", "contradictions", "critical")))


def safety_issue(row):
    if not valid_decision(row):
        return "Invalid energy decision"
    if (row["mode"] == "CRITICAL" or row["candidate_mode"] == "CRITICAL" or row.get("critical")):
        return "Critical decision: inspect Qbo immediately; do not continue the test"
    if row.get("missing") or row.get("contradictions") or row["mode"] == "INSUFFICIENT_INFORMATION":
        return "Unavailable or contradictory energy information"
    if (row["mode"] == "ENERGY_SAVING" or row["candidate_mode"] == "ENERGY_SAVING"
            or any(w != "BATTERY_CONTROLLER_LOW" for w in row.get("warnings", []))):
        return "Energy-saving / thermal warning during qualification"
    profiles = row["observed"].get("active_profiles")
    if not isinstance(profiles, list) or set(profiles) != PROFILES:
        return "Unexpected active profiles"
    return None


def durable_exchange(rows, episode_rows, run_id, announcement, exchange, episode):
    """Check links in read-only metadata; never select/display transcript text."""
    if not rows or not episode_rows or not all(
            r["run_id"] == run_id and r["action_executed"] == 0
            and r["audible_confirmed"] is None for r in rows + episode_rows):
        return False

    def select(data, kind, event):
        return [r for r in data if r["kind"] == kind and r["event_type"] == event]

    if not all(r["exchange_id"] == exchange and r["kind"] == "RECHARGE_REQUEST" for r in rows):
        return False
    if not all(r["exchange_id"] == episode and r["kind"] == "RECHARGE_FOLLOWUP" for r in episode_rows):
        return False
    human = select(rows, "RECHARGE_REQUEST", "HUMAN_RECOGNIZED")
    aiml = select(rows, "RECHARGE_REQUEST", "AIML_INTENT")
    results = select(rows, "RECHARGE_REQUEST", "AIML_RESULT")
    speech = select(rows, "RECHARGE_REQUEST", "SPEECH_INTENT")
    tts = select(rows, "RECHARGE_REQUEST", "SPEECH_RESULT")
    if not (len(human) == len(aiml) == len(results) == 1 and len(speech) == len(tts) == 2):
        return False
    h, a, r = human[0], aiml[0], results[0]
    if not (h["has_text"] and a["has_text"] and h["reply_to"] == announcement
            and h["turn_id"] == a["turn_id"] == r["turn_id"]
            and h["event_id"] < a["event_id"] < r["event_id"]
            and r["reply_class"] == "DEFER" and r["requested_delay_s"] == 300
            and r["result"] == "CONFIRMED" and r["applied"] == 1
            and speech[0]["turn_id"] == announcement and speech[1]["reply_to"] == h["turn_id"]
            and all(p["has_text"] and p["turn_id"] == t["turn_id"] and p["event_id"] < t["event_id"]
                    and t["result"] in ("CONFIRMED", "TTS_CONFIRMED") and t["applied"] == 1
                    for p,t in zip(speech, tts))):
        return False
    closure = select(rows, "RECHARGE_REQUEST", "CLOSE")
    epi_close = select(episode_rows, "RECHARGE_FOLLOWUP", "CLOSE")
    if not (len(closure) == len(epi_close) == 1 and closure[0]["result"] == "COMPLETED"
            and epi_close[0]["result"] == "EXTERNAL_SUPPLY_DECLARED"):
        return False
    schedules = select(episode_rows, "RECHARGE_FOLLOWUP", "FOLLOWUP_STATE")
    return any(s["result"] == "WAITING_REQUESTED_DELAY"
               and s["context"].get("recharge_followup", {}).get("episode_id") == episode
               and s["context"].get("recharge_followup", {}).get("last_reply_exchange_id") == exchange
               and s["context"].get("recharge_followup", {}).get("requested_delay_s") == 300
               for s in schedules) and all(
        e["context"].get("decision_fresh") is True
        and e["context"].get("energy_history_session_id")
        and e["context"].get("decision_stamp_ns")
        and e["context"].get("world_stamp_ns")
        and e["context"].get("observation_stamp_ns") for e in human + speech)


class Incomplete(RuntimeError):
    pass


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seconds", type=int, default=900, help="Maximum observed normal use, not a discharge target")
    parser.add_argument("--db", default=DEFAULT_DB)
    args = parser.parse_args()
    if not 60 <= args.seconds <= 1800:
        parser.error("--seconds must be 60..1800")
    import rclpy
    from rclpy.executors import SingleThreadedExecutor, ExternalShutdownException
    from qbo_msgs.msg import SocialEvent
    from qbo_social.dialogue_ros import read_event

    rclpy.init(args=[])
    node = rclpy.create_node("qbo_recharge_d6_5_probe")
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    latest = {}
    received = {}
    announcements = {}
    trace = None
    last_progress = -1e10
    watching = False

    def subscribe(topic, name, source, kind):
        def callback(msg):
            row = read_event(node, msg, topic, name, source, kind)
            if row is None:
                return
            if topic == ANNOUNCEMENT and watching:
                ident = row.get("announcement_id")
                if valid_id(ident):
                    announcements.setdefault(ident, []).append(row)
                    print(datetime.now(timezone.utc).isoformat(), "ANNOUNCEMENT",
                          ident, row.get("kind"), row.get("result"), flush=True)
            latest[topic], received[topic] = row, time.monotonic()
        return node.create_subscription(SocialEvent, topic, callback, 10)

    subs = [
        subscribe(DECISION, "qbo_system_mode_manager", "system_mode_manager", "ENERGY_DECISION_UPDATED"),
        subscribe(STATE, "qbo_social_behavior_engine", "behavior_engine", "DIALOGUE_STATE"),
        subscribe(ANNOUNCEMENT, "qbo_social_action_executor", "action_executor", "ENERGY_ANNOUNCEMENT_RESULT"),
    ]
    def check(label, yes):
        print(label + ": " + ("PASS" if yes else "FAIL"), flush=True)
        if not yes:
            raise RuntimeError(label)

    def spin():
        nonlocal trace, last_progress
        executor.spin_once(timeout_sec=.2)
        if any(node.count_publishers(t) for t in ("/qbo_social/intent", "/qbo_social/intent_raw")):
            raise RuntimeError("Generic executable intent publisher detected")
        if not watching:
            return
        now = time.monotonic()
        if any(now - received.get(t, 0) >= 3 for t in (DECISION, STATE)):
            raise RuntimeError("Energy/dialogue heartbeat lost")
        d, s = latest[DECISION], latest[STATE]
        issue = safety_issue(d)
        if issue:
            raise RuntimeError(issue)
        m = s.get("memory", {})
        if (m.get("state") != "RUNNING" or m.get("run_id") != run_id or m.get("dropped") != 0
                or m.get("error") is not None):
            raise RuntimeError("Dialogue memory unavailable or run changed")
        f = s.get("recharge_followup", {})
        if (s.get("action_executed") is not False or f.get("action_executed") is not False
                or f.get("charge_current_measured") is not False):
            raise RuntimeError("Invalid passive follow-up contract")
        sig = (d["mode"], d["observed"].get("source"), f.get("episode_id"), f.get("state"), f.get("reason"),
               f.get("attempts"), s.get("phase"), s.get("last_class"))
        if sig != trace or now-last_progress >= 30:
            trace, last_progress = sig, now
            print(datetime.now(timezone.utc).isoformat(), "LIVE",
                  json.dumps({"mode": d["mode"], "source": d["observed"].get("source"),
                              "battery_v": d["observed"].get("battery_voltage_v"),
                              "episode": f.get("episode_id"), "state": f.get("state"),
                              "reason": f.get("reason"), "attempts": f.get("attempts"),
                              "remaining_s": f.get("remaining_s"), "phase": s.get("phase"),
                              "reply_class": f.get("reply_class")}, ensure_ascii=False), flush=True)

    def wait(predicate, deadline, label):
        while rclpy.ok() and time.monotonic() < deadline:
            spin()
            if all(t in latest and time.monotonic()-received[t] < 2 for t in (DECISION, STATE)):
                hit = predicate(latest[DECISION], latest[STATE])
                if hit:
                    return hit
        raise Incomplete(label + ": observation ended before evidence")

    print("===== QBO D6.5 — REAL/PASSIVE, NATURAL USE =====", flush=True)
    print("UTC:", datetime.now(timezone.utc).isoformat(), flush=True)
    print("No new profile, synthetic event, action or transcript subscription. Keep the charger handy.", flush=True)
    code, cause = 1, None
    try:
        initial = wait(lambda d,s: s if declared_supply(d) and not safety_issue(d)
                       and d["mode"] in ("CHARGING", "EXTERNAL_POWER") and not d.get("warnings")
                       and s.get("phase") == "IDLE" and s.get("accept_wake") is True
                       and memory_ready(s) and s.get("recharge_followup", {}).get("state") == "IDLE"
                       and s["recharge_followup"].get("episode_id") is None else None,
                       time.monotonic()+30, "Initial charge declaration, idle and healthy")
        run_id = initial["memory"]["run_id"]
        watching = True
        check("Initial charge declaration, idle and healthy memory", True)
        deadline = time.monotonic()+args.seconds
        print("Tu peux passer sur batterie pour une utilisation normale, sous surveillance. "
              "Ne prolonge pas l'essai pour atteindre un seuil.", flush=True)
        wait(lambda d,s: d if d["observed"].get("source") == "BATTERY" else None,
             deadline, "Battery operation")
        check("Real battery operation observed", True)

        wait(lambda d,s: d if speech_kind(d) == "RECHARGE" else None,
             deadline, "Natural low-battery decision")
        print("Batterie faible réelle. Garde le chargeur à portée. Ne poursuis que si l'état le permet.", flush=True)
        question = wait(lambda d,s: s if speech_kind(d) == "RECHARGE"
                        and s.get("question_kind") == "RECHARGE_REQUEST"
                        and s.get("phase") == "WAITING" and s.get("speech_confirmed") is True
                        and valid_id(s.get("exchange_id"))
                        and valid_id(s.get("recharge_followup", {}).get("episode_id"))
                        and valid_id(s["recharge_followup"].get("last_announcement_id"))
                        and s["recharge_followup"].get("reply_exchange_id") == s["exchange_id"]
                        and any(x.get("result") == "TTS_CONFIRMED" for x in
                                announcements.get(s["recharge_followup"]["last_announcement_id"], []))
                        else None, min(deadline,time.monotonic()+35), "Natural low-battery question")
        f = question["recharge_followup"]
        episode, exchange, ann = f["episode_id"], question["exchange_id"], f["last_announcement_id"]
        check("One low-battery announcement requested and TTS confirmed",
              f.get("attempts") == 1
              and [x.get("result") for x in announcements.get(ann, [])] == ["REQUESTED", "TTS_CONFIRMED"]
              and all(x.get("kind") == "RECHARGE" and x.get("audible_confirmed") is None
                      for x in announcements[ann]))
        print("Si tu as entendu la demande et que tout reste normal hors alerte batterie faible, "
              "réponds maintenant, sans dire Qbo : « Dans cinq minutes. » "
              "Sinon rebranche si approprié et arrête (Ctrl+C).", flush=True)

        def deferred(d,s):
            f = s.get("recharge_followup", {})
            if f.get("episode_id") is None:
                raise Incomplete("Episode ended before DEFER evidence (do not repeat or discharge for test)")
            if f.get("episode_id") != episode or f.get("attempts") != 1:
                raise RuntimeError("Episode changed or repeated before reply")
            if f.get("reason") == "WAITING_REQUESTED_DELAY":
                if f.get("requested_delay_s") != 300 or f.get("last_reply_exchange_id") != exchange:
                    raise RuntimeError("Different requested delay or exchange")
                return f
            return None

        deferred_state = wait(deferred, min(deadline,time.monotonic()+30), "Qualified DEFER")
        starting = deferred_state.get("remaining_s")
        check("Correlated DEFER 300 s; schedule started", type(starting) is int and 295 <= starting <= 300)
        print("Délai reconnu. Rebranche Qbo dès que possible après son accusé de réception "
              "(immédiatement si nécessaire). Ne pas attendre les cinq minutes.", flush=True)
        # Observe early countdown and cancellation together; no requirement to
        # keep a low battery connected for a prescribed period.
        saw_decrease = False
        acknowledged = False

        def closed(d,s):
            nonlocal saw_decrease, acknowledged
            f = s.get("recharge_followup", {})
            if s.get("exchange_id") == exchange and s.get("phase") == "IDLE" and s.get("outcome") == "COMPLETED":
                acknowledged = s.get("speech_confirmed") is True
            if f.get("episode_id") == episode:
                remaining = f.get("remaining_s")
                saw_decrease |= (type(remaining) is int and 0 <= remaining < starting
                                 and f.get("reason") == "WAITING_REQUESTED_DELAY")
                if f.get("attempts") != 1:
                    raise RuntimeError("Unexpected reminder within observed delay")
            if f.get("episode_id") is None and f.get("last_outcome") not in (None, "EXTERNAL_SUPPLY_DECLARED"):
                raise Incomplete("Episode returned to normal before external supply cancellation")
            return s if f.get("episode_id") is None and f.get("last_outcome") == "EXTERNAL_SUPPLY_DECLARED" and declared_supply(d) and acknowledged and s.get("phase") == "IDLE" and memory_ready(s) else None

        final = wait(closed, min(deadline,time.monotonic()+60), "Charge declaration, dialogue and memory drained")
        check("Acknowledgement TTS and external supply declaration cancel the episode", True)
        check("No repeated recharge announcement in observed interval",
              sum(x.get("kind") == "RECHARGE" and x.get("result") == "REQUESTED"
                  for xs in announcements.values() for x in xs) == 1)
        rows = exchange_events(args.db, exchange)
        epi_rows = exchange_events(args.db, episode)
        check("Durable correlated dialogue, delay and cancellation", durable_exchange(rows, epi_rows, run_id, ann, exchange, episode))
        print("Episode:", episode, "Exchange:", exchange, "events:", len(epi_rows), len(rows),
              "written:", final["memory"]["written"], flush=True)
        if not saw_decrease:
            raise Incomplete("Charge declared before countdown decrease could be observed; memory and cancellation PASS")
        check("Countdown decrease observed without waiting for expiry", True)
        code = 0
    except (KeyboardInterrupt, ExternalShutdownException):
        cause, code = "Operator interruption", 2
    except Incomplete as exc:
        cause, code = str(exc), 2
    except Exception as exc:
        cause = str(exc) if isinstance(exc, RuntimeError) else type(exc).__name__
    finally:
        print("===== RESULT =====")
        print("PASS" if code == 0 else "INCOMPLETE" if code == 2 else "FAIL")
        if cause:
            print("First cause:", cause)
        print("If still on low battery, reconnect the usual charger if appropriate; do not extend the test. "
              "Confirm audible playback yourself. No current, residual runtime or physical inhibition inferred. "
              "Deadline expiry and critical escalation are simulation-only. Never prolong low battery for this probe.", flush=True)
        executor.remove_node(node)
        node.destroy_node()
        executor.shutdown()
        if rclpy.ok():
            rclpy.shutdown()
    return code


if __name__ == "__main__":
    raise SystemExit(main())
