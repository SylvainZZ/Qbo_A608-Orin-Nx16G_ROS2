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

# Known validated replies, independent of the runtime under test.
PRIMARY = "Je m'appelle Qbo. Je suis un petit robot mobile conçu pour interagir avec les humains."
ALTERNATE = "Moi, c'est Qbo, un robot compagnon qui aime les échanges."
EXPECTED = {
    "technical": (True, "Je ne dispose pas actuellement de la tension de ma batterie."),
    "unknown": (True, "Je ne sais pas répondre à cette question."),
    "diagnostic": (True, "Mon contrôleur de batterie me signale que ma batterie est faible."),
    "unknown_diagnostic": (False, ""),
}


def validate_rows(rows, policy, repeats):
    if policy not in ("fixed","cycle"):
        raise ValueError("Invalid expected policy")
    expected = []
    for _ in range(repeats):
        for label, *_ in CASES:
            if label in ("identity","paraphrase"):
                answer = ALTERNATE if policy=="cycle" and label=="paraphrase" else PRIMARY
                expected.append((label,True,answer))
            else:
                expected.append((label,*EXPECTED[label]))
    return [(r["case"],r["success"],r["response"]) for r in rows] == expected


def read_policy(node, rclpy):
    from rcl_interfaces.srv import GetParameters
    client = node.create_client(GetParameters,"/qbo_aiml/get_parameters")
    if not client.wait_for_service(timeout_sec=10.0):
        raise RuntimeError("AIML parameter service unavailable")
    future = client.call_async(GetParameters.Request(names=["engine_mode","v2_response_policy"]))
    rclpy.spin_until_future_complete(node,future,timeout_sec=10.0)
    if not future.done() or future.result() is None:
        raise RuntimeError("AIML parameter service timeout")
    values = future.result().values
    if len(values)!=2 or values[0].string_value!="v2":
        raise RuntimeError("Expected AIML V2")
    return values[1].string_value


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--repeats", type=int, default=5, choices=range(1,21))
    parser.add_argument("--expect-policy", choices=("fixed","cycle"),
                        help="Require a fresh V2 node and validate policy and all replies")
    args = parser.parse_args()
    import rclpy
    from qbo_msgs.srv import GenerateText
    rclpy.init()
    node = rclpy.create_node("aiml_runtime_probe")
    rows = []
    try:
        actual_policy = read_policy(node,rclpy) if args.expect_policy else None
        if args.expect_policy and actual_policy != args.expect_policy:
            raise RuntimeError(f"Expected {args.expect_policy}, observed {actual_policy}")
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
    report = dict(summary=summary,cases=rows)
    if args.expect_policy:
        report.update(response_policy=actual_policy, safety_gate=validate_rows(rows,actual_policy,args.repeats))
    print(json.dumps(report,ensure_ascii=False,indent=2))
    if args.expect_policy and not report["safety_gate"]:
        raise SystemExit(1)

if __name__ == "__main__":
    main()
