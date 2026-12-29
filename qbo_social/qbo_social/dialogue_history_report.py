"""Private, read-only report. Text is withheld unless explicitly requested."""
import argparse
from datetime import datetime, timezone
from qbo_social.dialogue_memory import DEFAULT_DB, recent_exchanges, exchange_events


def iso(ns):
    return datetime.fromtimestamp(ns / 1e9, timezone.utc).isoformat()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--db", default=DEFAULT_DB)
    parser.add_argument("--limit", type=int, default=10)
    parser.add_argument("--exchange")
    parser.add_argument("--show-text", action="store_true", help="Display private recognized/requested text locally")
    args = parser.parse_args()
    if args.show_text and not args.exchange:
        parser.error("--show-text requires an explicit --exchange ID")
    print("===== QBO DIALOGUE HISTORY (READ ONLY) =====")
    try:
        if args.exchange:
            rows = exchange_events(args.db, args.exchange, show_text=args.show_text)
            if not rows:
                print("Exchange not found")
                return 1
            print("Exchange:", args.exchange, "kind:", rows[0]["kind"], "run:", rows[0]["run_id"])
            for row in rows:
                context = row["context"]
                print(iso(row["recorded_utc_ns"]), row["event_type"],
                      "turn=" + str(row["turn_id"]), "reply_to=" + str(row["reply_to"]),
                      row["reply_class"] or "", row["result"] or "",
                      "delay_s=" + str(row["requested_delay_s"]),
                      "applied=" + str(row["applied"]))
                if context.get("decision_fresh"):
                    print("  Context:", context.get("mode"), context.get("source"),
                          "battery V:", context.get("battery_voltage_v"),
                          "Jetson W:", context.get("jetson_vdd_in_w"),
                          "decision:", context.get("decision_stamp_ns"),
                          "observation:", context.get("observation_stamp_ns"),
                          "energy session:", context.get("energy_history_session_id"))
                else:
                    print("  Context: unavailable (not restored from disk)")
                followup = context.get("recharge_followup")
                if isinstance(followup, dict):
                    print("  Recharge:", followup.get("episode_id"), followup.get("state"),
                          followup.get("reason"), "attempts:", followup.get("attempts"),
                          "requested_s:", followup.get("requested_delay_s"),
                          "scheduled_s:", followup.get("scheduled_delay_s"),
                          "remaining_s:", followup.get("remaining_s"))
                if row["confidence"] is not None:
                    print("  ASR confidence:", format(row["confidence"], ".3f"))
                if row["event_type"] == "AIML_RESULT":
                    print("  AIML intent:", row["intent_id"] or "-", "reason:", row["aiml_reason"] or "-")
                if row["has_text"]:
                    label = "AIML input (not speech)" if row["event_type"] == "AIML_INTENT" else "Text"
                    print("  " + label + ":", row["text"] if args.show_text else "[private]")
            print("No physical audibility or electrical action inferred.")
        else:
            rows = recent_exchanges(args.db, args.limit)
            for row in rows:
                print(iso(row["first_utc_ns"]), row["exchange_id"], row["kind"],
                      "events:", row["events"], "outcome:", row["outcome"] or "NO_CLOSURE_RECORDED",
                      "run:", row["run_id"], row["run_state"],
                      "open_record:", bool(row["opened"]))
            print("Exchanges:", len(rows), "(text withheld)")
        return 0
    except Exception as exc:
        print("FAIL:", type(exc).__name__)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
