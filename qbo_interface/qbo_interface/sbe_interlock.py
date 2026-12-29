"""Allow only the qualified, non-motion SBE graph alongside manual control.

A topology check is an interlock, not DDS authentication. Bringup remains
the authority for profile commands and the one-shot bootstrap gate.
"""
from collections import Counter

ROOT = "/"
BUILTIN = {"/rosout", "/parameter_events"}
CORE = {
    "qbo_social_event_adapter": ({"/qbo_social/events"}, {"/diagnostics"}),
    "qbo_social_world_model": ({"/qbo_social/energy_state"}, {"/qbo_social/events"}),
    "qbo_system_mode_manager": ({"/qbo_social/energy_decision"}, {"/qbo_social/energy_state"}),
    "qbo_social_behavior_engine": (
        {"/qbo_social/energy_behavior", "/qbo_social/energy_proposal", "/qbo_social/decision_trace"},
        {"/qbo_social/energy_decision"}),
}
EXECUTOR = "qbo_social_action_executor"
MANAGE = "/qbo_bringup/manage_profile"
TTS = "/qbo_driver/say_to_TTS"
ANNOUNCEMENT = "/qbo_social/energy_announcement_intent"
ANNOUNCEMENT_RESULT = "/qbo_social/energy_announcement_result"
PROTECTED = {"/qbo_social/world_state", "/qbo_social/intent", "/qbo_social/intent_raw",
             "/qbo_social/bootstrap_intent", "/qbo_social/bootstrap_result", ANNOUNCEMENT, ANNOUNCEMENT_RESULT} | set().union(
                 *(pubs for pubs, _ in CORE.values()))


def sbe_interlock(nodes, endpoints, publishers, subscribers, clients):
    """Return None only for no SBE or an exact qualified passive/limited graph.

    All callables read the ROS graph; exceptions must be handled fail-closed.
    """
    sbe = [(name, ns) for name, ns in nodes if name.startswith("qbo_social_")
           or name == "qbo_system_mode_manager" or ns.startswith("/qbo_social")]
    if not sbe:
        if any(endpoints(topic) for topic in PROTECTED):
            return "Publication SBE non qualifiée ; pilotage interdit."
        return None

    names = Counter(sbe)
    allowed = dict(CORE)
    bootstrap = (EXECUTOR, ROOT) in names
    if bootstrap:
        allowed["qbo_social_behavior_engine"] = (
            CORE["qbo_social_behavior_engine"][0] | {"/qbo_social/bootstrap_intent"},
            CORE["qbo_social_behavior_engine"][1])
        allowed[EXECUTOR] = ({"/qbo_social/bootstrap_result"}, {"/qbo_social/bootstrap_intent"})
    if names != Counter((name, ROOT) for name in allowed):
        return "SBE incomplet, en transition ou non qualifié ; pilotage interdit."

    speech = bootstrap and bool(endpoints(ANNOUNCEMENT) or endpoints(ANNOUNCEMENT_RESULT))
    if speech:
        be_pubs, be_subs = allowed["qbo_social_behavior_engine"]
        allowed["qbo_social_behavior_engine"] = (be_pubs | {ANNOUNCEMENT}, be_subs)
        pubs, subs = allowed[EXECUTOR]
        allowed[EXECUTOR] = (pubs | {ANNOUNCEMENT_RESULT}, subs | {ANNOUNCEMENT, "/qbo_social/energy_decision"})
    expected = {}
    for name, (pubs, subs) in allowed.items():
        if ({topic for topic, _ in publishers(name, ROOT)} - BUILTIN != pubs
                or {topic for topic, _ in subscribers(name, ROOT)} - BUILTIN != subs):
            return "Endpoints SBE non conformes ; pilotage interdit."
        service_clients = {topic for topic, _ in clients(name, ROOT)}
        if service_clients != (({MANAGE, TTS} if speech else {MANAGE}) if name == EXECUTOR else set()):
            return "Client de pilotage SBE non qualifié ; pilotage interdit."
        for topic in pubs:
            expected[topic] = [(name, ROOT)]
    for topic in PROTECTED:
        if [(e.node_name, e.node_namespace) for e in endpoints(topic)] != expected.get(topic, []):
            return "Publication SBE inattendue ou en transition ; pilotage interdit."
    return None
