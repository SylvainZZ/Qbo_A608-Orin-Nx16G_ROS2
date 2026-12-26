#!/usr/bin/env python3
"""Phases 3C.4.2/3: bounded on-robot voice exchanges, optionally with VISION, without SBE."""
import argparse
import statistics

import rclpy
from qbo_msgs.srv import GenerateText, Text2Speach

from audit_phase3c41 import Probe, LISTEN, TALK, USB

AIML = "qbo_aiml: AIML Status"
TRACKER = "face_tracker"
RECOGNITION = "qbo_face_recognition: Face Recognition Status"
BATTERY = "battery_ctrl: Battery Status"
PROFILES = {"MINIMAL", "VOICE_OUTPUT", "VOICE_INPUT", "CONVERSATION_ENGINE"}
QUESTIONS = ("Qui es-tu ?", "Tu viens d'où ?", "Quelle est ta maison ?")


class ConversationProbe(Probe):
    def __init__(self, log_stream, vision=False):
        self.vision = vision
        profiles = PROFILES | {"VISION"} if vision else PROFILES
        extra = (AIML, TRACKER, RECOGNITION, BATTERY) if vision else (AIML,)
        super().__init__(log_stream, node_name="qbo_phase3c43_probe" if vision else "qbo_phase3c42_probe",
                         expected_profiles=profiles, extra_diagnostics=extra)
        self.power_guard = False
        self.aiml = self.create_client(GenerateText, "/aiml/generate_text")

    def ready(self):
        row = self.latest.get(AIML)
        v = self.values(AIML)
        audio_ready = (super().ready() and row is not None
                and self.now() - row[0] <= 4 and row[2] == 0
                and v.get("Mode") == "v2" and v.get("Ready") == "True"
                and v.get("State") == "READY" and v.get("Bank passages") == "688"
                and self.aiml.service_is_ready())
        return audio_ready and (not self.vision or self.vision_ready())

    def power_ok(self):
        v = self.values(BATTERY)
        return (BATTERY in self.latest and self.now() - self.latest[BATTERY][0] <= 4
                and self.latest[BATTERY][2] == 0
                and v.get("Power PC") == "True" and v.get("Power Qboard") == "True"
                and v.get("External Power") == "True")

    def vision_ready(self):
        tracker, recognition = self.values(TRACKER), self.values(RECOGNITION)
        return (all(n in self.latest and self.now() - self.latest[n][0] <= 4
                    and self.latest[n][2] == 0 for n in (TRACKER, RECOGNITION))
                and tracker.get("tracker_active") == "true"
                and tracker.get("video_stream") == "OK"
                and recognition.get("SFace model loaded") == "Yes"
                and recognition.get("Private storage ready") == "Yes"
                and recognition.get("Database present") == "Yes"
                and recognition.get("Enrollment active") == "No"
                and self.count_publishers("/camera_left/image_raw") == 1
                and self.count_publishers("/qbo_face_tracking/face_observation") == 1
                and "qbo_face_following" not in self.get_node_names()
                and self.power_ok())

    def on_diag(self, msg):
        super().on_diag(msg)
        if self.power_guard and not self.power_ok():
            raise RuntimeError("Battery/power diagnostic unsafe or stale; stop the profiles safely")

    def vision_snapshot(self):
        return {name: dict(self.values(name)) for name in (TRACKER, RECOGNITION)}

    def vision_checks(self, before, since):
        current = self.vision_snapshot()
        def delta(name, key):
            try:
                return int(current[name][key]) - int(before[name][key])
            except (KeyError, ValueError):
                return None

        def grew(name, key):
            value = delta(name, key)
            return value is not None and value > 0

        checks = {
            "vision_and_power_ready": self.vision_ready(),
            "vision_frames_accepted": grew(TRACKER, "frames_accepted"),
            "vision_images_received": grew(RECOGNITION, "Images received"),
            "vision_observations_received": grew(RECOGNITION, "Observations received"),
            "vision_inference_exercised": grew(RECOGNITION, "Inference attempts"),
            "vision_usable_embeddings": grew(RECOGNITION, "Usable embeddings"),
            "vision_no_inference_error": delta(RECOGNITION, "Inference errors") == 0,
            "vision_no_stream_timeout": delta(TRACKER, "stream_timeouts") == 0,
            "vision_no_input_timeout": delta(RECOGNITION, "Input timeouts") == 0,
            "vision_diagnostics_ok": all(level == 0 for t, name, level, _ in self.diags
                                         if t >= since and name in (TRACKER, RECOGNITION, BATTERY)),
        }
        self.log("vision_result", checks=checks,
                 frames_delta=delta(TRACKER, "frames_accepted"),
                 inference_delta=delta(RECOGNITION, "Inference attempts"),
                 embeddings_delta=delta(RECOGNITION, "Usable embeddings"),
                 identity_state=current[RECOGNITION].get("Identity state"))
        return checks

    def hear_question(self, number, expected):
        for attempt in (1, 2):
            self.log("question_prompt", number=number, attempt=attempt,
                     expected=expected, window_s=15)
            print(f"\nPARLE MAINTENANT : {expected}\nPuis reste silencieux jusqu'au prochain signal.",
                  flush=True)
            t = self.now()
            end = t + 15
            while rclpy.ok() and self.now() < end:
                rclpy.spin_once(self, timeout_sec=0.1)
                heard = [(ts, sentence, confidence) for ts, sentence, confidence in self.heard
                         if t <= ts <= end and sentence.strip()]
                if heard:
                    ts, sentence, confidence = heard[0]
                    self.log("question_received", number=number, attempt=attempt,
                             expected=expected, actual=sentence, confidence=confidence,
                             prompt_to_result_s=round(ts - t, 6))
                    return sentence
            self.log("question_missing", number=number, attempt=attempt)
            if attempt == 1:
                print("Aucune transcription reçue. On réessaie une fois.", flush=True)
                self.observe(2)
        return None

    def answer(self, number, sentence):
        req = GenerateText.Request(type="conversation", text=sentence, context_json="")
        start = self.now()
        self.log("aiml_request", number=number, text=sentence, type="conversation")
        future = self.aiml.call_async(req)
        self.until(future.done, 30, "AIML response")
        response = future.result()
        text = response.response_text
        self.log("aiml_response", number=number, success=bool(response.success),
                 text=text, roundtrip_s=round(self.now() - start, 6))
        if not response.success or not text.strip() or len(text) > 600:
            raise RuntimeError("AIML response missing, unsuccessful or too long for test")
        return text

    def speak_answer(self, number, text):
        before = dict(self.values(LISTEN))
        t = self.now()
        edge_index = len(self.edges)
        self.log("tts_request", number=number, sentence=text)
        future = self.client.call_async(Text2Speach.Request(sentence=text))
        self.until(lambda: any(active for _, active in self.edges[edge_index:]),
                   25, "tts_active True")
        on = next(ts for ts, active in self.edges[edge_index:] if active)
        self.until(lambda: any(ts >= on and not active
                               for ts, active in self.edges[edge_index:]),
                   100, "tts_active False")
        off = next(ts for ts, active in self.edges[edge_index:] if ts >= on and not active)
        self.until(future.done, 10, "TTS response")
        response = future.result()
        self.log("tts_response", number=number, success=bool(response.success),
                 active_s=round(off - on, 6))
        # Diagnostic cadence is ~1 Hz, not a 500 ms gate measurement.
        self.observe(3)
        end = self.now()
        final = dict(self.values(LISTEN))
        rows = [v for ts, name, _, v in self.diags if on <= ts <= off and name == LISTEN]
        blocked = [s for ts, s, _ in self.heard if t <= ts <= end]
        doa = [r[1] for r in self.doa if on <= r[0] <= off]
        gaps = [b - a for a, b in zip(doa, doa[1:])]
        inhibited = int(final["Inhibited frames"]) - int(before["Inhibited frames"])
        checks = {
            "tts_success": bool(response.success),
            "observed_inhibition": any(v.get("TTS inhibited") == "True" for v in rows),
            "no_listen_result_in_silent_window": not blocked,
            "inhibited_frames_increased": inhibited > 0,
            "capture_remained_active": bool(rows) and all(
                v.get("Route verified") == "True" and v.get("Audio stream") == "Active"
                and v.get("Capture stream ID") == before.get("Capture stream ID")
                and v.get("Capture source ID") == before.get("Capture source ID")
                for v in rows + [final]),
            "gate_released": final.get("TTS inhibited") == "False",
            "no_new_inference_failure": final.get("Inference failures") == before.get("Inference failures"),
            "no_audio_reconnect": final.get("Audio reconnects") == before.get("Audio reconnects"),
            "doa_during_playback": len(doa) > 1,
        }
        self.log("turn_result", number=number, checks=checks, blocked_results=blocked,
                 inhibited_frames_delta=inhibited, doa_count=len(doa),
                 doa_hz=len(gaps) / (doa[-1] - doa[0]) if gaps and doa[-1] > doa[0] else None,
                 doa_max_gap_s=max(gaps) if gaps else None)
        if self.active is not False:
            raise RuntimeError("TTS still active; stop the profiles before retrying")
        return checks

    def run(self):
        self.until(self.ready, 120, "expected profiles, AIML V2, audio and optional vision/power ready")
        self.log("ready", profiles=sorted(self.expected_profiles))
        self.power_guard = self.vision
        if self.vision:
            self.log("vision_baseline", values=self.vision_snapshot())
            print("Reste face à la caméra, à hauteur du visage, pendant les trois échanges. "
                  "Aucun follower ni mouvement demandé. Ne débranche pas l'alimentation.", flush=True)
        before_usb = dict(self.values(USB))
        before_listen = dict(self.values(LISTEN))
        before_talk = dict(self.values(TALK))
        before_aiml = dict(self.values(AIML))
        self.observe(3)
        checks = {}
        completed = 0
        for number, expected in enumerate(QUESTIONS, 1):
            vision_start = self.now()
            vision_before = self.vision_snapshot() if self.vision else None
            question = self.hear_question(number, expected)
            checks[f"turn{number}.question_received"] = question is not None
            if question is None:
                break  # no stimulus: incomplete, never manufacture a question
            # Forward the actual transcript unchanged, not the expected test phrase.
            response = self.answer(number, question)
            turn_checks = self.speak_answer(number, response)
            if self.vision:
                turn_checks.update(self.vision_checks(vision_before, vision_start))
            checks.update({f"turn{number}.{k}": v for k, v in turn_checks.items()})
            if turn_checks["tts_success"]:
                completed += 1
            if not all(turn_checks.values()):
                break  # first anomalous turn: keep logs, stop rather than compound it
        self.observe(3)
        usb, listen, talk, aiml = (self.values(n) for n in (USB, LISTEN, TALK, AIML))
        stamps = [r[1] for r in self.doa]
        intervals = [b - a for a, b in zip(stamps, stamps[1:])]
        checks["all_three_turns_completed"] = completed == len(QUESTIONS)
        checks["respeaker_no_reconnect"] = all(usb.get(k) == before_usb.get(k)
                                                for k in ("connections", "reconnections", "failures"))
        checks["doa_connected_unmuted"] = bool(stamps) and all(r[2] and r[3] and not r[4] for r in self.doa)
        checks["doa_monotone"] = bool(intervals) and all(dt > 0 for dt in intervals)
        checks["capture_same_stream"] = all(listen.get(k) == before_listen.get(k)
                                            for k in ("Capture stream ID", "Capture source ID"))
        checks["no_new_dropped_frames"] = listen.get("Dropped frames") == before_listen.get("Dropped frames")
        checks["no_new_aiml_internal_errors"] = aiml.get("internal_errors") == before_aiml.get("internal_errors")
        checks["no_new_tts_failures"] = talk.get("Failed") == before_talk.get("Failed")
        checks["aiml_requests"] = int(aiml.get("requests", "-1")) - int(before_aiml.get("requests", "-1")) == len(QUESTIONS)
        checks["tts_completions"] = int(talk.get("Completed", "-1")) - int(before_talk.get("Completed", "-1")) == len(QUESTIONS)
        self.log("summary", checks=checks, completed_turns=completed, doa_count=len(stamps),
                 doa_hz=len(intervals) / (stamps[-1] - stamps[0]) if intervals and stamps[-1] > stamps[0] else None,
                 doa_median_gap_s=statistics.median(intervals) if intervals else None,
                 doa_max_gap_s=max(intervals) if intervals else None,
                 note="Check actual transcription and answer relevance, operator audibility, and full diagnostics; missing question is an incomplete stimulus.")
        return 0 if all(checks.values()) else 1


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--on-robot", action="store_true",
                        help="Confirm Qbo is on its support and the audio test is authorized.")
    parser.add_argument("--vision", action="store_true",
                        help="Phase 3C.4.3: require VISION, live face inference and safe external power.")
    parser.add_argument("--log-file", required=True, help="New JSON-lines log file.")
    args = parser.parse_args()
    if not args.on_robot:
        parser.error("Confirm the physical setup with --on-robot. No profile is started by this script.")
    with open(args.log_file, "x", encoding="utf-8") as log_stream:
        rclpy.init()
        probe = None
        try:
            probe = ConversationProbe(log_stream, vision=args.vision)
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
