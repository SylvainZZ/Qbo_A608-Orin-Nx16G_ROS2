"""Measure service round trips without CLI startup overhead (no actions issued)."""
import argparse
import json
import time

CASES = (
    ("identity", "conversation", "Qui es-tu ?", "{}"),
    ("paraphrase", "conversation", "Quel prénom portes-tu ?", "{}"),
    ("technical", "conversation", "Quelle est la tension actuelle de la batterie ?", "{}"),
    ("unknown", "conversation", "Quelle est la capitale du Japon ?", "{}"),
    ("diagnostic", "diagnostic", "", '{"key":"Qboard_3|battery_ctrl: Battery Status","severity":"warn","message":"Battery Controller: Low battery"}'),
    ("unknown_diagnostic", "diagnostic", "", '{"key":"Unknown|Unknown","severity":"error","message":"Unknown"}'),
)

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--repeats", type=int, default=5, choices=range(1,21))
    args = parser.parse_args()
    import rclpy
    from qbo_msgs.srv import GenerateText
    rclpy.init()
    node = rclpy.create_node("aiml_runtime_probe")
    rows = []
    try:
        client = node.create_client(GenerateText, "/aiml/generate_text")
        if not client.wait_for_service(timeout_sec=10.0):
            raise RuntimeError("AIML service unavailable")
        for _ in range(args.repeats):
            for label, kind, text, context in CASES:
                req = GenerateText.Request(type=kind,text=text,context_json=context)
                start = time.perf_counter()
                future = client.call_async(req)
                rclpy.spin_until_future_complete(node,future,timeout_sec=10.0)
                if not future.done():
                    raise RuntimeError("AIML request timeout")
                res = future.result()
                rows.append(dict(case=label, elapsed_s=time.perf_counter()-start,
                                 success=res.success,response=res.response_text))
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    summary = {}
    for label, *_ in CASES:
        values = sorted(r["elapsed_s"] for r in rows if r["case"]==label)
        summary[label] = dict(mean_s=sum(values)/len(values), max_s=values[-1])
    print(json.dumps(dict(summary=summary, cases=rows),ensure_ascii=False,indent=2))

if __name__ == "__main__":
    main()
