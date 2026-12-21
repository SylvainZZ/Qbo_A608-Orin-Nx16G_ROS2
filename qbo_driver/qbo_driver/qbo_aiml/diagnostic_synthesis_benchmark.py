"""Offline batch synthesis benchmark with independently specified expectations."""
import argparse
import json
from itertools import permutations
from .diagnostic_synthesis import DiagnosticSynthesis, MAX_STATUSES

BAT = "Qboard_3|battery_ctrl: Battery Status"
PAN = "qbo_dynamixel|qbo_dynamixel: head_pan_joint"
TILT = "qbo_dynamixel|qbo_dynamixel: head_tilt_joint"
BASE = "Qboard_1|base_ctrl: Base Status"
SENS = "Qboard_1|sens_ctrl: Sensors Status"
ORIN = "orin-nx-16g|OrinA608Diag_node: A608 "
LISTEN = "reSpeaker_XVF3800|qbo_listen"
TTS = "PicoTTS|qbo_tts_pico: TTS Status"


def status(key, severity, message):
    return dict(key=key, severity=severity, message=message)


LOW = status(BAT, "warn", "Battery Controller: Low battery")
PAN_ERR = status(PAN, "error", "Register read failed")
TILT_ERR = status(TILT, "error", "Register read failed")
SENS_OK = status(SENS, "ok", "Front and floor reporting; rear acquisition disabled")
BAT_STALE = status(BAT, "stale", "Battery Controller: No communication with the Qboard_3")
BASE_STOP = status(BASE, "error", "Motor command communication error; stop pending")
MIC = status(LISTEN, "error", "Audio capture: Configured microphone unavailable")
TTS_FAIL = status(TTS, "error", "/usr/bin/paplay exit 1: SECRET stderr")
UNKNOWN = status("Other|private", "error", "SECRET text")
TEMP = status(ORIN+"Temp", "error", "High CPU temperature: 85.2; High GPU temperature: 70.0")
JTOP_POWER = status(ORIN+"Power", "error", "Jtop data expired")
JTOP_TEMP = status(ORIN+"Temp", "error", "Jtop data expired")
JTOP_WAIT = status(ORIN+"System", "warn", "Waiting for fresh jtop data")
JTOP_OPAQUE_POWER = status(ORIN+"Power", "error", "Jtop: SECRET one")
JTOP_OPAQUE_TEMP = status(ORIN+"Temp", "error", "Jtop: SECRET two")


def event(id_, level, value=None, unit=None, refs=(0,)):
    return dict(intent_id="diagnostic."+id_, possible_levels=level.split("/"),
                value=value, unit=unit, status_indices=list(refs))


def cases():
    def case(name, batch, expected=(), reason="matched", **extra):
        return dict(case=name, batch=batch, expected=list(expected), reason=reason, checks=extra)
    a=event("battery.low","warn")
    b=event("head_pan_joint.register","error")
    c=event("head_tilt_joint.register","error")
    j=event("orin_jtop.expired","error")
    rows=[
        case("empty", [], reason="empty_batch"),
        case("not_batch", {"key":"invalid"}, reason="invalid_batch"),
        case("too_many", [LOW]*(MAX_STATUSES+1), reason="batch_too_large"),
        case("single", [LOW], [a], contains=["batterie est faible"], counts={"warn":1}),
        case("two_axes", [PAN_ERR,TILT_ERR], [b, dict(c,status_indices=[1])], counts={"error":2},
             contains=["Mes deux servomoteurs de tête présentent une erreur de lecture de registre."], speech_groups=[[0,1]]),
        case("mixed_domains", [LOW,PAN_ERR,SENS_OK], [a,dict(b,status_indices=[1]),event("sensors.front_floor","ok",refs=(2,))],
             contains=["batterie est faible","horizontal","arrière est désactivée"], counts={"ok":1,"warn":1,"error":1}),
        case("partial", [UNKNOWN,LOW], [dict(a,status_indices=[1])], reason="partial", unknown=1,
             contains=["signale une erreur que je ne suis pas en mesure d’identifier précisément","batterie est faible"], counts={"warn":1,"error":1}),
        case("unknown_only", [UNKNOWN], reason="unrecognized", unknown=1, contains=["signale une erreur que je ne suis pas en mesure d’identifier précisément"]),
        case("unknown_ok", [dict(UNKNOWN,severity="ok")], reason="unrecognized", unknown=1, contains=["indique un état normal, mais je ne connais pas la signification précise"]),
        case("unknown_stale", [dict(UNKNOWN,severity="stale")], reason="unrecognized", unknown=1, contains=["informations ne sont plus à jour"]),
        case("unknown_group", [UNKNOWN,dict(UNKNOWN,key="Other|other")], reason="unrecognized", unknown=2,
             contains=["2 diagnostics signalent des erreurs"], counts={"error":2}),
        case("duplicate", [LOW,LOW,dict(LOW,severity=1,key=BAT.upper())], [a], duplicates=2, counts={"warn":1}, indices=[[0,1,2]]),
        case("conflict", [LOW,dict(LOW,severity="ok",message="Battery Controller: Battery OK")],
             reason="conflicting_status"),
        case("conflict_same_level", [PAN_ERR,dict(PAN_ERR,message="Unsupported or unknown joint mode")],
             reason="conflicting_status"),
        case("conflict_numeric", [TEMP,dict(TEMP,message="High CPU temperature: 86.0; High GPU temperature: 70.0")],
             reason="conflicting_status"),
        case("stop_unconfirmed", [BASE_STOP,LOW], [event("motor.command_communication","error"),dict(a,status_indices=[1])],
             contains=["L’arrêt reste à confirmer"]),
        case("stale", [BAT_STALE,PAN_ERR], [event("battery.communication","stale"),dict(b,status_indices=[1])],
             counts={"stale":1,"error":1}, contains=["ne reçois plus"]),
        case("composite", [TEMP,LOW], [event("orin_temperature.cpu_high","error","85.2","°C"),
             event("orin_temperature.gpu_high","warn/error","70.0","°C"),dict(a,status_indices=[1])],
             uncertain=True, contains=["85,2","70,0","reste indéterminé"], counts={"error":1,"warn":1}),
        case("shared_jtop", [JTOP_POWER,JTOP_TEMP,LOW], [dict(j,status_indices=[0,1]),dict(a,status_indices=[2])],
             merged=1, counts={"error":2,"warn":1}, contains=["jtop"], once=["Les données jtop de mon Orin ont expiré."]),
        case("differing_jtop", [JTOP_POWER,JTOP_WAIT], [j,event("orin_jtop.waiting","warn",refs=(1,))],
             uncertain=True, contains=["diffèrent"]),
        case("opaque_not_merged", [JTOP_OPAQUE_POWER,JTOP_OPAQUE_TEMP],
             [event("orin_jtop.error","error"),event("orin_jtop.error","error",refs=(1,))], merged=0,
             speech_groups=[[0,1]], once=["Mon contrôleur Orin signale une erreur de jtop"],
             contains=["dans 2 diagnostics distincts","Je ne peux pas en préciser la cause."]),
        case("wrong_severity", [dict(LOW,severity="error"),PAN_ERR], [dict(b,status_indices=[1])],
             reason="partial", unknown=1),
        case("malformed_composite", [dict(TEMP,message="High CPU temperature: 85.2; SECRET"),LOW],
             [dict(a,status_indices=[1])], reason="partial", unknown=1),
        case("opaque_audio", [TTS_FAIL,MIC], [event("tts.paplay_exit","error"),event("listen.mic_missing","error",refs=(1,))]),
        case("no_inference_from_ok", [SENS_OK], [event("sensors.front_floor","ok")], contains=["arrière est désactivée"]),
        case("max_batch", [status(f"Other|sensor{i}", "warn", "SECRET") for i in range(MAX_STATUSES)],
             reason="unrecognized", unknown=MAX_STATUSES, counts={"warn":MAX_STATUSES}, contains=["16 diagnostics signalent des avertissements"]),
    ]
    # Speech-only regression cases with explicit independent expectations.
    for level, phrase in (
        ("ok", "2 diagnostics indiquent un état normal"),
        ("warn", "2 diagnostics signalent des avertissements"),
        ("error", "2 diagnostics signalent des erreurs"),
        ("stale", "2 diagnostics indiquent que des informations ne sont plus à jour"),
    ):
        rows.append(case("unknown_plural_"+level,
                         [dict(UNKNOWN,severity=level),dict(UNKNOWN,key="Other|other",severity=level)],
                         reason="unrecognized", unknown=2, counts={level:2}, contains=[phrase]))
    rows.extend([
        case("unknown_warn", [dict(UNKNOWN,severity="warn")], reason="unrecognized", unknown=1,
             contains=["signale un avertissement dont je ne connais pas la signification"]),
        case("unknown_mixed_levels", [dict(UNKNOWN,severity="ok"),dict(UNKNOWN,key="Other|other",severity="error")],
             reason="unrecognized", unknown=2, counts={"ok":1,"error":1},
             contains=["indique un état normal","signale une erreur"]),
        case("unknown_duplicate", [UNKNOWN,UNKNOWN], reason="unrecognized", unknown=1, duplicates=1,
             contains=["Un diagnostic signale une erreur"], counts={"error":1}),
        case("pan_tilt_reverse", [TILT_ERR,PAN_ERR], [c,dict(b,status_indices=[1])],
             speech_groups=[[0,1]], contains=["Mes deux servomoteurs de tête"]),
        case("pan_tilt_separated", [PAN_ERR,LOW,TILT_ERR], [b,dict(a,status_indices=[1]),dict(c,status_indices=[2])],
             speech_groups=[[0],[1],[2]], contains=["horizontal","vertical"], absent=["Mes deux servomoteurs"]),
        case("pan_tilt_different_issue", [PAN_ERR,dict(TILT_ERR,message="Unsupported or unknown joint mode")],
             [b,event("head_tilt_joint.mode","error",refs=(1,))], speech_groups=[[0],[1]],
             contains=["horizontal","vertical"], absent=["Mes deux servomoteurs"]),
        case("opaque_separated", [JTOP_OPAQUE_POWER,LOW,JTOP_OPAQUE_TEMP],
             [event("orin_jtop.error","error"),dict(a,status_indices=[1]),event("orin_jtop.error","error",refs=(2,))],
             speech_groups=[[0,2],[1]], merged=0, once=["Mon contrôleur Orin signale une erreur de jtop"],
             contains=["2 diagnostics distincts","batterie est faible"]),
        case("opaque_different_levels", [JTOP_OPAQUE_POWER,dict(JTOP_OPAQUE_TEMP,severity="warn")],
             [event("orin_jtop.error","error"),event("orin_jtop.error","warn",refs=(1,))],
             merged=0, speech_groups=[[0],[1]], uncertain=True, absent=["2 diagnostics distincts"]),
        case("three_opaque_reports", [JTOP_OPAQUE_POWER,JTOP_OPAQUE_TEMP,
             status(ORIN+"System","error","Jtop: SECRET three")],
             [event("orin_jtop.error","error"),event("orin_jtop.error","error",refs=(1,)),
              event("orin_jtop.error","error",refs=(2,))],
             merged=0, speech_groups=[[0,1,2]], contains=["3 diagnostics distincts"],
             once=["Mon contrôleur Orin signale une erreur de jtop"]),
        case("all_ok_restriction", [SENS_OK,status(BAT,"ok","Battery Controller: Battery OK")],
             [event("sensors.front_floor","ok"),event("battery.ok","ok",refs=(1,))],
             contains=["arrière est désactivée","ne signale pas de défaut"], counts={"ok":2}),
    ])
    for name,bad in (
        ("wrong_type",None), ("missing_field",{"key":BAT,"severity":"warn"}),
        ("extra_field",dict(LOW,response="SECRET")), ("invalid_level",dict(LOW,severity=True)),
        ("empty_key",dict(LOW,key="|")), ("newline_key",dict(LOW,key="foo\n|bar")),
        ("long_key",dict(LOW,key="x"*513+"|x")), ("empty_message",dict(LOW,message=" ")),
        ("newline_message",dict(LOW,message="abc\nxyz")), ("long_message",dict(LOW,message="a"*2049)),
        ("non_string_message",dict(LOW,message=42)),
    ):
        rows.append(case(name,[LOW,bad],reason="invalid_status"))
    # Independent reference pairs, both orders. No policy-based reordering.
    samples=[(LOW,"battery.low","warn"),(PAN_ERR,"head_pan_joint.register","error"),
             (TILT_ERR,"head_tilt_joint.register","error"),(SENS_OK,"sensors.front_floor","ok"),
             (BAT_STALE,"battery.communication","stale"),(BASE_STOP,"motor.command_communication","error"),
             (MIC,"listen.mic_missing","error"),(TTS_FAIL,"tts.paplay_exit","error")]
    for x,y in permutations(samples,2):
        if x[0]["key"] == y[0]["key"]:
            continue
        grouped = {x[1],y[1]} == {"head_pan_joint.register","head_tilt_joint.register"}
        rows.append(case("ordered_pair", [x[0],y[0]],
                         [event(x[1],x[2]),event(y[1],y[2],refs=(1,))],
                         speech_groups=[[0,1]] if grouped else [[0],[1]],
                         contains=["Mes deux servomoteurs de tête"] if grouped else []))
    return rows


def run(args):
    engine=DiagnosticSynthesis(args.knowledge_dir)
    engine.verify_sources(args.source_root)
    results=[]
    for row in cases():
        result=engine.synthesize(row["batch"])
        actual=[{k:v for k,v in x.items() if k!="response"} for x in result["events"]]
        checks=row["checks"]
        response=result["response"] or ""
        passed=(actual==row["expected"] and result["reason"]==row["reason"]
                and ":" not in response and "SECRET" not in response
                and "J’ai reçu" not in response)
        for key, field in (("duplicates","duplicates"),("unknown","unknown_count"),
                           ("merged","merged_events"),("counts","severity_counts"),
                           ("uncertain","uncertain")):
            if key in checks: passed=passed and result[field]==checks[key]
        if "indices" in checks:
            passed=passed and [s["indices"] for s in result["statuses"]]==checks["indices"]
        passed=passed and all(s in response for s in checks.get("contains",[]))
        passed=passed and all(response.count(s)==1 for s in checks.get("once",[]))
        passed=passed and all(s not in response for s in checks.get("absent",[]))
        if row["reason"] in ("matched","partial","unrecognized"):
            passed=passed and bool(response)
            passed=passed and sorted(i for s in result["statuses"] for i in s["indices"])==list(range(len(row["batch"])))
            passed=passed and all(i in result["statuses"][j]["event_indices"]
                                  for i,e in enumerate(result["events"]) for j in e["status_indices"])
            segments=result["speech_segments"]
            spoken=[s for s in segments if s["kind"]=="event"]
            unknown=[s for s in segments if s["kind"]=="unknown"]
            passed=passed and response==" ".join(s["text"] for s in segments)
            passed=passed and sorted(i for s in spoken for i in s["event_indices"])==list(range(len(actual)))
            passed=passed and sorted(i for s in unknown for i in s["status_indices"])==[
                i for i,s in enumerate(result["statuses"]) if not s["event_indices"]]
            passed=passed and all(s["status_indices"]==sorted({j for i in s["event_indices"]
                          for j in result["events"][i]["status_indices"]}) for s in spoken)
            passed=passed and all(s["text"]==result["events"][s["event_indices"][0]]["response"]
                          for s in spoken if len(s["event_indices"])==1)
            if "speech_groups" in checks:
                passed=passed and [s["event_indices"] for s in spoken]==checks["speech_groups"]
            else:
                passed=passed and all(len(s["event_indices"])==1 for s in spoken)
        else:
            passed=passed and result["response"] is None and not result["statuses"] and not result["speech_segments"]
        results.append(dict(row,actual=result,passed=bool(passed)))
    return dict(total=len(results),passed=sum(r["passed"] for r in results),cases=results)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--knowledge-dir",required=True)
    parser.add_argument("--source-root",required=True)
    parser.add_argument("--json",action="store_true")
    args=parser.parse_args()
    report=run(args)
    print(json.dumps(report if args.json else {k:v for k,v in report.items() if k!="cases"},
                     ensure_ascii=False,indent=2))
    raise SystemExit(0 if report["total"]==report["passed"] else 1)

if __name__=="__main__":
    main()
