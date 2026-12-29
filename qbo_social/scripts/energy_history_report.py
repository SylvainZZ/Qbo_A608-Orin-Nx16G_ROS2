#!/usr/bin/env python3
"""Read-only local report of Qbo energy history sessions."""
import argparse
from datetime import datetime, timezone
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from qbo_social.energy_history import DEFAULT_DB, recent_session_ids, session_summary


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--db", default=DEFAULT_DB)
    parser.add_argument("--limit", type=int, default=10)
    args = parser.parse_args()
    try:
        ids = recent_session_ids(args.db, args.limit)
        print("===== QBO ENERGY HISTORY (READ ONLY) =====")
        for session_id in ids:
            row = session_summary(args.db, session_id)
            if row is None:
                continue
            start = datetime.fromtimestamp(row["started_utc_ns"] / 1e9, timezone.utc)
            print(f"\n{start.isoformat()} / {row['kind']} / {session_id}")
            print("  Session:", "closed" if row["ended_utc_ns"] is not None else "open/interrupted")
            print("  Profile combinations:", row["observed_profile_sets"])
            print("  Samples:", row["samples"], "valid Jetson samples:", row["valid_jetson_samples"])
            print("  Reasons:", row["reasons"], "stale/null:", row["stale_null_samples"])
            mean = row["jetson_sample_mean_w"]
            if mean is None:
                print("  Jetson power: unavailable")
            else:
                print(f"  Jetson power W min/sample mean/max: {row['jetson_min_w']:.2f} / "
                      f"{mean:.2f} / {row['jetson_max_w']:.2f}")
        print("\nSample means are not time-weighted; no robot total power, Wh or runtime inferred.")
        return 0
    except Exception as exc:
        print(f"FAIL: {exc}")
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
