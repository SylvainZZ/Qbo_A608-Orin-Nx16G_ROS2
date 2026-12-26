#!/usr/bin/env python3
"""Phase 3C.4.1: on-robot Talk/Listen coexistence probe (no profile control)."""
import argparse
import json
import statistics
import time

import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from qbo_msgs.msg import ListenResult, SoundDirection
from qbo_msgs.srv import Text2Speach
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from std_msgs.msg import Bool

LISTEN = "qbo_listen"
TALK = "qbo_tts_pico: TTS Status"
USB = "qbo_respeaker: USB"
MANAGER = "qbo_bringup/manager"
EXPECTED = {"MINIMAL", "VOICE_INPUT", "VOICE_OUTPUT"}
BASELINE = "Le jardin est calme ce matin."
CASES = (
    ("self_echo", "Le perroquet bleu regarde la lune. Ceci est un essai de "
     "lecture du robot. Pendant toute cette phrase, personne ne doit parler.",
     "La fenêtre est ouverte ce matin."),
    ("overlap", "Je parle maintenant. Le soleil brille au dessus des montagnes. "
     "Cette deuxième phrase permet de vérifier que le robot ne s'écoute pas "
     "pendant qu'il parle.", "Les étoiles brillent dans le ciel."),
)


class Probe(Node):
    def __init__(self, log_stream, node_name="qbo_phase3c41_probe",
                 expected_profiles=None, extra_diagnostics=()):
        super().__init__(node_name)
        self.expected_profiles = EXPECTED if expected_profiles is None else set(expected_profiles)
        self.diag_names = (LISTEN, TALK, USB, MANAGER, *extra_diagnostics)
        self.log_stream = log_stream
        self.start = time.monotonic()
        self.latest = {}
        self.diags = []
        self.edges = []
        self.heard = []
        self.doa = []
        self.active = None
        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Bool, "/tts_active", self.on_tts, qos)
        self.create_subscription(ListenResult, "/listen", self.on_listen, 10)
        self.create_subscription(DiagnosticArray, "/diagnostics", self.on_diag, 100)
        self.create_subscription(SoundDirection, "/qbo_respeaker/doa", self.on_doa, 20)
        self.client = self.create_client(Text2Speach, "/qbo_driver/say_to_TTS")

    def now(self):
        return time.monotonic() - self.start

    def log(self, event, **values):
        line = json.dumps({"event": event, "elapsed_s": round(self.now(), 6),
                           "unix_s": time.time(), **values}, ensure_ascii=False)
        print(line, file=self.log_stream, flush=True)
        if event != "diagnostic":
            print(line, flush=True)

    def on_tts(self, msg):
        self.active = bool(msg.data)
        self.edges.append((self.now(), self.active))
        self.log("tts_active", active=self.active)

    def on_listen(self, msg):
        t = self.now()
        self.heard.append((t, msg.sentence, float(msg.confidence)))
        self.log("listen", sentence=msg.sentence, confidence=float(msg.confidence))

    def on_diag(self, msg):
        for status in msg.status:
            if status.name not in self.diag_names:
                continue
            level = status.level[0] if isinstance(status.level, bytes) else int(status.level)
            v = {item.key: item.value for item in status.values}
            row = (self.now(), status.name, level, v)
            self.latest[status.name] = row
            self.diags.append(row)
            self.log("diagnostic", name=status.name, level=level, message=status.message,
                     stamp_s=msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9, values=v)

    def on_doa(self, msg):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9
        self.doa.append((self.now(), stamp, bool(msg.connected), bool(msg.mute_known),
                         bool(msg.muted), bool(msg.vad)))

    def until(self, condition, seconds, what):
        end = self.now() + seconds
        while rclpy.ok() and self.now() < end:
            if condition():
                return
            rclpy.spin_once(self, timeout_sec=0.1)
        if not condition():
            raise RuntimeError(f"Timeout/interruption: {what}")

    def observe(self, seconds):
        end = self.now() + seconds
        self.until(lambda: self.now() >= end, seconds + 1, "observation")

    def values(self, name):
        return self.latest.get(name, (0, name, 2, {}))[3]

    def ready(self):
        for name in (LISTEN, TALK, USB, MANAGER):
            if name not in self.latest or self.now() - self.latest[name][0] > 4:
                return False
            if self.latest[name][2] != 0:
                return False
        listen, talk = self.values(LISTEN), self.values(TALK)
        profiles = {p.strip() for p in self.values(MANAGER).get("active_profiles", "").split(",")}
        usb = self.values(USB)
        return (profiles == self.expected_profiles and self.active is False
                and self.count_publishers("/tts_active") == 1
                and self.count_publishers("/listen") == 1
                and self.client.service_is_ready()
                and listen.get("Route verified") == "True"
                and listen.get("Audio stream") == "Active"
                and listen.get("TTS inhibited") == "False"
                and talk.get("Mouth animation enabled") == "True"
                and usb.get("state") == "ready" and usb.get("muted") == "False"
                and usb.get("mute_known") == "True" and len(self.doa) >= 5)

    def human(self, label, sentence):
        self.log("human_prompt", label=label, sentence=sentence, window_s=12)
        print(f"\nPARLE MAINTENANT (une seule fois) : {sentence}\nPuis reste silencieux.", flush=True)
        t = self.now()
        self.observe(12)
        results = [s for ts, s, _ in self.heard if t <= ts <= self.now()]
        self.log("human_result", label=label, results=results)
        return bool(results)

    def cycle(self, name, sentence, after):
        self.observe(3)
        print("\n" + ("RESTE SILENCIEUX pendant toute la lecture."
                      if name == "self_echo" else
                      "Pendant les PREMIERES secondes de parole de Qbo, dis UNE FOIS : "
                      "Les nuages sont blancs. Puis silence jusqu'au prochain signal."),
              flush=True)
        self.observe(3)
        before = dict(self.values(LISTEN))
        t = self.now()
        edge_index = len(self.edges)
        req = Text2Speach.Request(sentence=sentence)
        self.log("tts_request", label=name, sentence=sentence)
        future = self.client.call_async(req)
        self.until(lambda: any(active for _, active in self.edges[edge_index:]),
                   25, "tts_active True")
        on = next(ts for ts, active in self.edges[edge_index:] if active)
        self.until(lambda: any(ts >= on and not active
                               for ts, active in self.edges[edge_index:]),
                   100, "tts_active False")
        off = next(ts for ts, active in self.edges[edge_index:] if ts >= on and not active)
        self.until(future.done, 10, "TTS response")
        response = future.result()
        self.log("tts_response", label=name, success=bool(response.success),
                 active_s=round(off - on, 6))
        # Diagnostic cadence is ~1 Hz: observe guard release but do not claim
        # measurement of its exact 500 ms duration.
        self.observe(3)
        end = self.now()
        blocked_msgs = [s for ts, s, _ in self.heard if t <= ts <= end]
        rows = [v for ts, name_, _, v in self.diags if on <= ts <= off and name_ == LISTEN]
        final = dict(self.values(LISTEN))
        n_inhibited = int(final["Inhibited frames"]) - int(before["Inhibited frames"])
        checks = {
            "tts_success": bool(response.success),
            "observed_inhibition": any(v.get("TTS inhibited") == "True" for v in rows),
            "no_listen_result_in_silent_window": not blocked_msgs,
            "inhibited_frames_increased": n_inhibited > 0,
            "capture_remained_active": bool(rows) and all(
                v.get("Audio stream") == "Active" and v.get("Route verified") == "True"
                and v.get("Capture stream ID") == before.get("Capture stream ID")
                for v in rows + [final]),
            "gate_released": final.get("TTS inhibited") == "False",
            "no_new_inference_failure": final.get("Inference failures") == before.get("Inference failures"),
            "no_audio_reconnect": final.get("Audio reconnects") == before.get("Audio reconnects"),
        }
        window_doa = [r[1] for r in self.doa if on <= r[0] <= off]
        window_gaps = [b - a for a, b in zip(window_doa, window_doa[1:])]
        checks["doa_during_playback"] = len(window_doa) > 1
        self.log("cycle_result", label=name, checks=checks, blocked_results=blocked_msgs,
                 inhibited_frames_delta=n_inhibited, doa_count=len(window_doa),
                 doa_hz=(len(window_gaps) / (window_doa[-1] - window_doa[0]))
                 if window_gaps and window_doa[-1] > window_doa[0] else None,
                 doa_max_gap_s=max(window_gaps) if window_gaps else None)
        if self.active is not False:
            raise RuntimeError("TTS still active; stop the profiles before retrying")
        checks["human_after_tts"] = self.human(name + "_after", after)
        return checks

    def run(self):
        self.until(self.ready, 45, "three profiles and all ready diagnostics")
        self.log("ready", profiles=sorted(EXPECTED))
        before_usb = dict(self.values(USB))
        before_listen = dict(self.values(LISTEN))
        self.observe(3)
        checks = {"human_before_tts": self.human("baseline", BASELINE)}
        for name, sentence, after in CASES:
            checks.update({f"{name}.{k}": v for k, v in self.cycle(name, sentence, after).items()})
        self.observe(3)
        stamps = [r[1] for r in self.doa]
        intervals = [b - a for a, b in zip(stamps, stamps[1:])]
        usb = self.values(USB)
        listen = self.values(LISTEN)
        checks["respeaker_no_reconnect"] = usb.get("connections") == before_usb.get("connections") and usb.get("reconnections") == before_usb.get("reconnections") and usb.get("failures") == before_usb.get("failures")
        checks["doa_connected_unmuted"] = bool(stamps) and all(r[2] and r[3] and not r[4] for r in self.doa)
        checks["doa_monotone"] = bool(intervals) and all(dt > 0 for dt in intervals)
        checks["capture_same_stream"] = listen.get("Capture stream ID") == before_listen.get("Capture stream ID") and listen.get("Capture source ID") == before_listen.get("Capture source ID")
        checks["no_new_dropped_frames"] = listen.get("Dropped frames") == before_listen.get("Dropped frames")
        self.log("summary", checks=checks, doa_count=len(stamps),
                 doa_hz=(len(intervals) / (stamps[-1] - stamps[0])) if intervals and stamps[-1] > stamps[0] else None,
                 doa_median_gap_s=statistics.median(intervals) if intervals else None,
                 doa_max_gap_s=max(intervals) if intervals else None,
                 doa_vad_count=sum(r[5] for r in self.doa),
                 note="Human transcription content and diagnostic continuity need log review.")
        return 0 if all(checks.values()) else 1


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--on-robot", action="store_true",
                        help="Confirm Qbo is on its support and the audio test is authorized.")
    parser.add_argument("--log-file", required=True, help="New JSON-lines log file.")
    args = parser.parse_args()
    if not args.on_robot:
        parser.error("Confirm the physical setup with --on-robot. No profile is started by this script.")
    with open(args.log_file, "x", encoding="utf-8") as log_stream:
        rclpy.init()
        probe = None
        try:
            probe = Probe(log_stream)
            return probe.run()
        except (Exception, KeyboardInterrupt) as exc:
            if probe:
                probe.log("aborted", error=str(exc))
            print("Test interrompu : conserver les logs et arrêter les profils manuellement.", flush=True)
            return 2
        finally:
            if probe:
                probe.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
