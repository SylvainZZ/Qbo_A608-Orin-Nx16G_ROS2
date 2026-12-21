"""Offline 3D.4D benchmark with independently specified contracts and regressions."""
import argparse
from dataclasses import asdict
import json
from types import SimpleNamespace
from .dynamic_diagnostics import DynamicDiagnostics
from .diagnostic_knowledge_benchmark import run as static_run

ORIN = "orin-nx-16g|OrinA608Diag_node: A608 "
LISTEN = "reSpeaker_XVF3800|qbo_listen"
TTS = "PicoTTS|qbo_tts_pico: TTS Status"


def cases():
    # Expected IDs, numeric values and individual possible levels are explicit.
    def c(label, key, level, msg, events=(), reason=None):
        return dict(case=label, key=key, severity=level, message=msg,
                    expected=[dict(intent_id="diagnostic."+i, value=v, unit=u, possible_levels=list(ls))
                              for i,v,u,ls in events], reason_expected=reason)
    def event(i,l,v=None,u=None): return i,v,u,tuple(l.split("/"))
    rows = [
        c("power_warn",ORIN+"Power","warn","High power: 42.0",[event("orin_power.high","warn","42.0","W")]),
        c("power_error",ORIN+"Power","error","High power: 65.2",[event("orin_power.high","error","65.2","W")]),
        c("rounded_warn",ORIN+"Power","warn","High power: 60.0",[event("orin_power.high","warn","60.0","W")]),
        c("rounded_error",ORIN+"Power","error","High power: 60.0",[event("orin_power.high","error","60.0","W")]),
        c("warning_edge",ORIN+"Power","warn","High power: 40.0",[event("orin_power.high","warn","40.0","W")]),
        c("power_composite",ORIN+"Power","warn","High power: 42.0; Power rail data incomplete",[event("orin_power.high","warn","42.0","W"),event("orin_power.rails","warn")]),
        c("power_missing",ORIN+"Power","error","power unavailable; Power rail data incomplete",[event("orin_power.unavailable","error"),event("orin_power.rails","warn")]),
        c("temp_composite",ORIN+"Temp","error","High CPU temperature: 85.2; High GPU temperature: 66.0",[event("orin_temperature.cpu_high","error","85.2","°C"),event("orin_temperature.gpu_high","warn","66.0","°C")]),
        c("ambiguous_component",ORIN+"Temp","error","High CPU temperature: 85.2; High GPU temperature: 70.0",[event("orin_temperature.cpu_high","error","85.2","°C"),event("orin_temperature.gpu_high","warn/error","70.0","°C")]),
        c("temp_missing",ORIN+"Temp","error","CPU temperature unavailable; High GPU temperature: 66.0",[event("orin_temperature.cpu_unavailable","error"),event("orin_temperature.gpu_high","warn","66.0","°C")]),
        c("resources_all",ORIN+"Fan/RAM/CPU","error","Fan commanded but not rotating; High RAM: 81.0; High CPU: 97.0; High GPU: 85.0",[event("orin_resources.fan_stall","error"),event("orin_resources.ram_high","warn","81.0","%"),event("orin_resources.cpu_high","error","97.0","%"),event("orin_resources.gpu_high","warn","85.0","%")]),
        c("resources_missing",ORIN+"Fan/RAM/CPU","warn","Fan feedback unavailable; RAM unavailable; CPU unavailable; GPU unavailable",[event("orin_resources.fan_feedback","warn"),event("orin_resources.ram_unavailable","warn"),event("orin_resources.cpu_unavailable","warn"),event("orin_resources.gpu_unavailable","warn")]),
        c("cache_cpu",ORIN+"Fan/RAM/CPU","error","Jtop data expired; High CPU: 98.0",[event("orin_jtop.expired","error"),event("orin_resources.cpu_high","error","98.0","%")]),
        c("cache_system",ORIN+"System","warn","Waiting for fresh jtop data; System data incomplete",[event("orin_jtop.waiting","warn"),event("orin_system.incomplete","warn")]),
        c("cache_disconnected",ORIN+"Power","error","Jtop connection closed",[event("orin_jtop.disconnected","error")]),
        c("cache_opaque",ORIN+"Temp","warn","Jtop: private exception details",[event("orin_jtop.error","warn")]),
        c("storage",ORIN+"Storage","warn","High storage: 90.0",[event("orin_storage.high","warn","90.0","%")]),
        c("storage_missing",ORIN+"Storage","warn","storage unavailable",[event("orin_storage.unavailable","warn")]),
        c("listen_mic",LISTEN,"error","Audio capture: Configured microphone unavailable",[event("listen.mic_missing","error")]),
        c("listen_route",LISTEN,"error","Audio capture: Incorrect capture source: alsa_input.platform-sound.analog-stereo",[event("listen.wrong_source","error")]),
        c("listen_invalid",LISTEN,"error","Audio capture: Invalid PulseAudio sources response: expected list of objects",[event("listen.invalid_sources","error")]),
        c("listen_opaque",LISTEN,"error","Whisper error: private exception details; High CPU: 98.0",[event("listen.whisper","error")]),
        c("tts_sink_warn",TTS,"warn","Pulse sink unavailable: qbo_audit_inexistant",[event("tts.sink","warn")]),
        c("tts_sink_error",TTS,"error","Pulse sink unavailable: qbo_audit_inexistant",[event("tts.sink","error")]),
        c("tts_exit",TTS,"error","/usr/bin/paplay exit 1: private exception details; other text",[event("tts.paplay_exit","error")]),
        c("tts_exit_empty",TTS,"error","/usr/bin/paplay exit 1: ",[event("tts.paplay_exit","error")]),
        c("tts_timeout",TTS,"error","/usr/bin/pico2wave timed out",[event("tts.pico2wave_timeout","error")]),
        c("tts_volume",TTS,"warn","/usr/bin/pactl exit 1: No such entity",[event("tts.pactl_exit","warn")]),
        c("tts_other_node","PicoTTS|talk_pico: TTS Status","error","TTS request expired or cancelled",[event("tts.expired","error")]),
    ]
    for label,key,level,msg in [
        ("below_warn",ORIN+"Power","warn","High power: 39.9"),
        ("wrong_severity",ORIN+"Power","error","High power: 42.0"),
        ("wrong_severity2",ORIN+"Power","warn","High power: 65.2"),
        ("no_warning_ok",ORIN+"Power","ok","High power: 42.0"),
        ("no_stale",ORIN+"Power","stale","High power: 42.0"),
        ("wrong_scope",ORIN+"Temp","warn","High power: 42.0"),
        ("wrong_hw","Qboard_1|OrinA608Diag_node: A608 Power","warn","High power: 42.0"),
        ("threshold_yaml",ORIN+"Temp","warn","High CPU temperature: 62.0"),
        ("too_hot",ORIN+"Temp","error","High CPU temperature: 201.0"),
        ("temperature_order",ORIN+"Temp","error","High GPU temperature: 85.0; High CPU temperature: 85.0"),
        ("duplicate",ORIN+"Temp","error","High CPU temperature: 85.0; High CPU temperature: 86.0"),
        ("contradictory",ORIN+"Temp","error","CPU temperature unavailable; High CPU temperature: 85.0"),
        ("same_slot_fan",ORIN+"Fan/RAM/CPU","error","Fan feedback unavailable; Fan commanded but not rotating"),
        ("unknown_tail",ORIN+"Power","error","High power: 65.0; unknown"),
        ("unknown_head",ORIN+"Power","error","unknown; High power: 65.0"),
        ("bad_separator",ORIN+"Power","warn","High power: 42.0;Power rail data incomplete"),
        ("aggregate_wrong",ORIN+"Temp","warn","High CPU temperature: 85.0; High GPU temperature: 66.0"),
        ("aggregate_wrong2",ORIN+"Temp","error","High CPU temperature: 66.0; High GPU temperature: 66.0"),
        ("cache_excludes",ORIN+"Power","error","Jtop data expired; High power: 65.0"),
        ("cache_excludes_gpu",ORIN+"Fan/RAM/CPU","error","Jtop data expired; High GPU: 98.0"),
        ("cache_opaque_composite",ORIN+"System","error","Jtop: exception; System data incomplete"),
        ("storage_jtop",ORIN+"Storage","error","Jtop data expired"),
        ("gpu_percent",ORIN+"Fan/RAM/CPU","error","High GPU: 100.1"),
        ("listen_unprefixed",LISTEN,"error","Configured microphone unavailable"),
        ("listen_wrong_severity",LISTEN,"warn","Audio capture: Configured microphone unavailable"),
        ("listen_wrong_route",TTS,"error","Audio capture: Configured microphone unavailable"),
        ("listen_unknown",LISTEN,"error","Audio capture: random diagnostic"),
        ("listen_empty",LISTEN,"error","Whisper error: "),
        ("listen_invalid_token",LISTEN,"error","Audio capture: Incorrect capture source: bad source"),
        ("listen_control",LISTEN,"error","Whisper error: bad\nline"),
        ("tts_sink_space",TTS,"error","Pulse sink unavailable: some text"),
        ("tts_exit_zero",TTS,"error","/usr/bin/paplay exit 0: detail"),
        ("tts_exit_other_binary",TTS,"error","/usr/bin/other exit 1: detail"),
        ("tts_exit_wrong_level",TTS,"warn","/usr/bin/paplay exit 1: detail"),
        ("tts_wrong_hardware","Other|qbo_tts_pico: TTS Status","error","Pulse sink unavailable: bad"),
        ("tts_empty",TTS,"error","Pulse sink unavailable: "),
        ("tts_long",TTS,"error","Unknown audio backend: "+"x"*2100),
    ]:
        rows.append(c(label,key,level,msg))
    for value in ("NaN","inf","1e3","42","42.00","+42.0","042.0","42,0","42.0 W","42.0 extra","-1.0","10001.0","٤٢.٠"):
        rows.append(c("invalid_numeric_"+value,ORIN+"Power","warn","High power: "+value))
    return rows


def run(args):
    registry = DynamicDiagnostics(args.knowledge_dir)
    registry.verify_sources(args.source_root)
    static = static_run(SimpleNamespace(knowledge_dir=args.knowledge_dir,data_dir=args.data_dir,source_root=args.source_root))
    results=[]
    def record(row):
        decision=registry.resolve(row["key"],row["severity"],row["message"])
        actual=[{k:v for k,v in asdict(e).items() if k!="response"} for e in decision.events]
        for x in actual:x["possible_levels"]=list(x["possible_levels"])
        passed=actual==row["expected"] and (bool(decision.response) if actual else decision.response is None)
        passed=passed and (row.get("reason_expected") in (None,decision.reason))
        passed=passed and "private exception details" not in (decision.response or "")
        # Spoken responses are phrased naturally, not as technical labels.
        passed=passed and ":" not in (decision.response or "")
        results.append(dict(row,actual=actual,response=decision.response,reason=decision.reason,passed=passed))
    for row in cases(): record(row)
    # Exercise every declarative pattern at least once, and reject it on
    # a fabricated hardware source. Numeric test values use profile thresholds.
    for (hw,name),route in registry.routes.items():
        for rule in route["rules"]:
            kind=rule["kind"]; level=rule["levels"][0]; msg=rule["pattern"]
            value=unit=None
            if kind=="number":
                value=f'{registry.profile[rule["threshold"]][0]:.1f}'
                unit=rule["unit"];msg+=value
            elif kind=="opaque":msg+="private exception details"
            elif kind=="token":msg+="test_device"
            elif kind=="exit":msg+="1: private exception details"
            event=dict(intent_id=rule["id"],value=value,unit=unit,possible_levels=[level])
            for bad in (False,True):
                record(dict(case="generated_wrong_hardware" if bad else "generated_rule",
                            key=("invalid" if bad else hw)+"|"+name,severity=level,message=msg,
                            expected=[] if bad else [event]))
    # Existing static benchmark remains unchanged, also exercise its cases
    # through the new wrapper (except explicit alternative variant selection).
    regression=[]
    for row in static["cases"]:
        if row["case"]=="invalid_variant":continue
        d=registry.resolve(row["key"],row["severity"],row["message"])
        actual=[e.intent_id for e in d.events]
        expected=[row["expected"]] if row["expected"] else []
        regression.append(dict(case=row["case"],key=row["key"],message=row["message"],
                               expected=expected,actual=actual,passed=actual==expected))
    return dict(static_total=static["total"],static_passed=static["passed"],
                regression_total=len(regression),regression_passed=sum(r["passed"] for r in regression),
                total=len(results),passed=sum(r["passed"] for r in results),
                cases=results,regression=regression)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    for name in ("knowledge-dir","data-dir","source-root"):p.add_argument("--"+name,required=True)
    p.add_argument("--json",action="store_true");args=p.parse_args()
    report=run(args)
    print(json.dumps(report,ensure_ascii=False,indent=2) if args.json else
          {k:v for k,v in report.items() if k not in ("cases","regression")})
    raise SystemExit(0 if all(report[x+"_total"]==report[x+"_passed"] for x in ("static","regression"))
                     and report["total"]==report["passed"] else 1)

if __name__=="__main__":main()
