"""B4.3: read-only local evidence for the existing YAML scenarios.

Reuse the production parse/resolve/status methods; do not construct a ROS
node, executor or HA client. The report never contains an utterance, entity
ID, label, zone name, warning, measured value or filesystem path.
"""
from __future__ import annotations

from collections import Counter
from pathlib import Path
from types import SimpleNamespace

from builtin_interfaces.msg import Time
from qbo_home_interfaces.msg import HomeIntent
from qbo_home_interfaces.srv import ParseHomeCommand

from .classifier import matches
from .dialogue_context import DialogueContextManager
from .execution_policy import CONTROL_ACTIONS, CONTROL_DOMAINS, DOMAIN_BY_CLASS, READ_ACTIONS
from .home_intent_node import HomeIntentNode
from .normalizer import normalize
from .private_data import private_resource, private_root
from .reference import load_aliases, load_areas
from .opening_bindings import validate_opening_links
from .resolver import HomeResolver
from .response_builder import ResponseBuilder
from .slot_extractor import SlotExtractor
from .validator import IntentValidator

_ACTIONS = READ_ACTIONS | CONTROL_ACTIONS
_CLASSES = frozenset(DOMAIN_BY_CLASS)
_DOMAINS = frozenset(DOMAIN_BY_CLASS.values())
_FAMILIES = {
    HomeIntent.INTENT_UNKNOWN: "UNKNOWN", HomeIntent.INTENT_CONTROL: "CONTROL",
    HomeIntent.INTENT_QUERY: "QUERY", HomeIntent.INTENT_STATUS: "STATUS",
    HomeIntent.INTENT_CANCEL: "CANCEL",
}
_STATUSES = {
    HomeIntent.STATUS_PARSED: "PARSED", HomeIntent.STATUS_RESOLVED: "RESOLVED",
    HomeIntent.STATUS_NEEDS_CLARIFICATION: "NEEDS_CLARIFICATION", HomeIntent.STATUS_REJECTED: "REJECTED",
}
_SLOTS = frozenset({"area", "device_class", "name", "action", "value"})
_FILTERS = ("entity_id", "area", "device_class", "name", "allowed_domains")


def _safe(value, allowed):
    return value if isinstance(value, str) and value in allowed else ("OTHER" if value else "-")


def _yes(value):
    return "YES" if value else "NO"


def _relation(expected, actual):
    if not expected:
        return "NA"
    if not actual:
        return "NONE"
    return "MATCH" if expected == actual else "DIFFERENT"


def _alias_index(groups):
    index = {}
    counts = Counter()
    for entries in groups.values():
        for key, spec in entries.items():
            target = spec.get("entity_id", "")
            if not target:
                continue
            counts[target] += 1
            for phrase in (key, *spec.get("aliases", [])):
                index.setdefault(normalize(phrase), set()).add(target)
    return index, counts


def _archives(root):
    """Only the inactive alias archive created by B3; never use it to resolve."""
    index, counts = {}, Counter()
    directory = root / "migration_backups"
    try:
        if not directory.is_dir() or directory.is_symlink() or not directory.resolve().is_relative_to(root):
            return index, counts, "NOT_AVAILABLE"
        children = sorted(directory.iterdir())
    except OSError:
        return index, counts, "NOT_AVAILABLE"
    loaded = 0
    partial = False
    for child in children:
        if child.is_symlink():
            partial = True
            continue
        path = child / "archived_aliases.yaml"
        if not path.exists() and not path.is_symlink():
            continue
        try:
            if path.is_symlink() or not path.is_file() or not path.resolve().is_relative_to(root):
                partial = True
                continue
            one_index, one_counts = _alias_index(load_aliases(path))
        except Exception:
            partial = True
            continue
        loaded += 1
        counts.update(one_counts)
        for key, ids in one_index.items():
            index.setdefault(key, set()).update(ids)
    return index, counts, "PARTIAL" if partial else ("AVAILABLE" if loaded else "NOT_AVAILABLE")


class _RecordingResolver:
    """Observe the actual resolver's criteria without changing its selection."""
    def __init__(self, resolver):
        self.base = resolver
        self.last = None

    @property
    def objects(self):
        return self.base.objects

    @property
    def opening_bindings(self):
        return self.base.opening_bindings

    def resolve(self, area="", device_class="", name="", entity_id="", allowed_domains=None):
        kwargs = dict(area=area, device_class=device_class, name=name,
                      entity_id=entity_id, allowed_domains=allowed_domains)
        result = self.base.resolve(**kwargs)
        self.last = (kwargs, len(result))
        return result

    def filter_evidence(self):
        if self.last is None:
            return "SKIPPED"
        filters, selected_count = self.last
        # The production resolver applies an intersection. Independent counts
        # and cumulative counts are diagnostic evidence, not alternative targets.
        cumulative = {}
        evidence = []
        for field in _FILTERS:
            value = filters[field]
            if not value:
                continue
            cumulative[field] = value
            # HomeResolver intentionally refuses queries with only a domain
            # and no target criterion. A domain-only *count* is an inventory
            # statistic, not a resolution attempt.
            independent = (sum(obj["entity_id"].partition(".")[0] in value for obj in self.base.objects)
                           if field == "allowed_domains" else len(self.base.resolve(**{field: value})))
            remaining = len(self.base.resolve(**cumulative))
            label = {"entity_id": "id", "area": "zone", "device_class": "class",
                     "name": "name", "allowed_domains": "domain"}[field]
            if field == "allowed_domains":
                label += "(" + ",".join(sorted(set(value) & _DOMAINS)) + ")"
            evidence.append(f"{label}={independent}/{remaining}")
        return " ".join(evidence) + f" final={selected_count}" if evidence else f"final={selected_count}"


class _OfflineParser:
    """Adapter used only for the parse service handler, with no executable path."""
    # Do not duplicate the grammar, safety evaluator, or status formulation.
    _resolve = HomeIntentNode._resolve
    _build_status_result = HomeIntentNode._build_status_result
    _handle_parse = HomeIntentNode._handle_parse

    def __init__(self, resource):
        base = HomeResolver(resource("knowledge/home_objects.yaml"),
                            resource("knowledge/virtual_objects.yaml"))
        self._resolver = _RecordingResolver(base)
        self._extractor = SlotExtractor(resource("config/actions.yaml"), resource("config/areas.yaml"),
                                        resource("config/aliases.yaml"), objects=base.objects)
        self._validator = IntentValidator(resource("config/capabilities.yaml"),
                                          resource("config/safety.yaml"))
        validate_opening_links(base.opening_bindings, load_areas(resource("config/areas.yaml")), self._validator)
        self._response = ResponseBuilder()
        self._context = DialogueContextManager()
        self.before = None

    def get_clock(self):
        # Required by the actual message-building methods. An offline audit
        # does not have a ROS clock; the stamp is not evidence of freshness.
        return SimpleNamespace(now=lambda: SimpleNamespace(to_msg=Time))

    def get_logger(self):
        # Production diagnostics may log errors, but no raw exceptions or user
        # data are sent to the console in this local audit.
        return SimpleNamespace(error=lambda *_: None, warn=lambda *_: None)

    def _parse(self, text, session_id):
        intent = HomeIntentNode._parse(self, text, session_id)
        self.before = dict(family=intent.intent_type, action=intent.action,
                           status=intent.status, kind=intent.target.device_class,
                           area=intent.target.area, entity=intent.target.entity_id,
                           missing=intent.missing_slot)
        return intent

    def parse(self, text):
        self.before = None
        self._resolver.last = None
        return self._handle_parse(ParseHomeCommand.Request(
            text=text, session_id="", resolve=True, execute=False), ParseHomeCommand.Response())


class CaseDiagnostics:
    """Evaluate suites against the currently installed private references."""
    def __init__(self, resource=private_resource, root=None):
        self.parser = _OfflineParser(resource)
        self.objects = {obj["entity_id"]: obj for obj in self.parser._resolver.objects}
        self.active_index, self.active_counts = _alias_index(load_aliases(resource("config/aliases.yaml")))
        root = private_root() if root is None else Path(root).resolve()
        self.archive_index, self.archive_counts, self.archive_status = _archives(root)

    def _expected_evidence(self, expected, before, intent, text):
        target = expected.get("entity_id", "")
        obj = self.objects.get(target)
        parsed_zone = before["area"]
        archive_status = ("YES" if target in self.archive_counts else
                          "NO" if self.archive_status == "AVAILABLE" else "UNKNOWN")
        active_hits = set().union(*(ids for _, _, ids in matches(text, self.active_index)))
        inactive_hits = set().union(*(ids for _, _, ids in matches(text, self.archive_index)))
        if not target:
            out = ["expected_id=NA"]
        else:
            out = [f"expected_id={'PRESENT' if obj else 'ABSENT'}",
                   f"active_aliases={self.active_counts[target]}",
                   f"archive={archive_status}",
                   f"phrase_active={'MATCH' if target in active_hits else 'OTHER' if active_hits else 'NONE'}",
                   f"phrase_archived={'MATCH' if target in inactive_hits else 'OTHER' if inactive_hits else 'NONE' if self.archive_status == 'AVAILABLE' else 'UNKNOWN'}",
                   f"expected_domain={_safe(target.partition('.')[0], _DOMAINS)}",
                   f"parsed_id={_relation(target, before['entity'])}",
                   f"resolved_id={_relation(target, intent.target.entity_id) if intent.status == HomeIntent.STATUS_RESOLVED else 'NOT_RESOLVED'}"]
            if obj:
                out.extend([
                    f"object_class={_safe(obj['device_class'], _CLASSES)}",
                    f"object_zone={'SET' if obj.get('area') else 'UNASSIGNED'}",
                    f"parsed_zone_match={_relation(parsed_zone, obj.get('area', ''))}",
                ])
        expected_area = expected.get("area", "")
        expected_class = expected.get("device_class", "")
        action = expected.get("action", "")
        if expected_area or expected_class or target:
            filters = dict(area=expected_area, device_class=expected_class, entity_id=target,
                           allowed_domains=CONTROL_DOMAINS.get(action))
            out.append(f"expected_candidates={len(self.parser._resolver.base.resolve(**filters))}")
        if expected_area:
            out.append(f"expected_zone_match={_relation(expected_area, parsed_zone)}")
        return " ".join(out)

    def _lexical_evidence(self, text):
        extractor = self.parser._extractor
        actions = matches(text, extractor._action_map)
        device_hits = matches(text, extractor._device_map)
        direct = {entity for _, _, targets in device_hits for entity, _ in targets if entity}
        generic = {kind for _, _, targets in device_hits for entity, kind in targets if not entity}
        zones = set().union(*(ids for _, _, ids in matches(text, extractor._area_map)))
        archived = set().union(*(ids for _, _, ids in matches(text, self.archive_index)))
        action_set = set().union(*(values for _, _, values in actions))
        known = ",".join(sorted(action_set & _ACTIONS)) or "-"
        return (f"action_hits={len(actions)} verbs={known} direct_ids={len(direct)} "
                f"generic_classes={len(generic)} zones={len(zones)} "
                f"archived_ids={len(archived) if self.archive_status == 'AVAILABLE' or archived else 'UNKNOWN'}")

    def evaluate(self, text, expected):
        # Import helpers lazily to keep the runner the source of its own
        # scenario contracts (also when invoked via python -m).
        from .runner_tests import (_compare, _extract_actual, _parse_contract,
                                   _positive_query, _read_allowed, _REASON_CODES)

        response = self.parser.parse(text)
        before = self.parser.before
        if before is None or not _parse_contract(response):
            raise RuntimeError("PARSE_CONTRACT")
        intent = response.intent
        actual = _extract_actual(response)
        differences = [field for field, _, _ in _compare(expected, actual)]
        expected_status = expected.get("status")
        if expected_status is None and expected.get("intent_type") in (
                HomeIntent.INTENT_QUERY, HomeIntent.INTENT_CONTROL):
            expected_status = HomeIntent.STATUS_RESOLVED
        if expected_status is not None and actual["status"] != expected_status and "status" not in differences:
            differences.append("status")
        if not differences and _positive_query(expected) and not _read_allowed(intent, expected):
            differences.append("read_target_contract")
        reason = _safe(actual["reason_code"], _REASON_CODES)
        family = _FAMILIES.get(intent.intent_type, "OTHER")
        status = _STATUSES.get(intent.status, "OTHER")
        actual_action = _safe(intent.action, _ACTIONS)
        actual_class = _safe(intent.target.device_class, _CLASSES)

        if not differences:
            return True, reason, [f"MATCH {family}/{actual_action}/{actual_class} status={status} reason={reason}"]

        phase = ("PARSE" if before["status"] != HomeIntent.STATUS_PARSED
                 else "RESOLVE" if intent.status != HomeIntent.STATUS_RESOLVED else "EXPECTATION")
        summary = (f"GAP phase={phase} diff={','.join(differences)} "
                   f"expected_status={_STATUSES.get(expected_status, '-')} status={status} reason={reason}")
        lex = self._lexical_evidence(normalize(text))
        parsed = (f"parsed family={_FAMILIES.get(before['family'], 'OTHER')} "
                  f"action={_safe(before['action'], _ACTIONS)} class={_safe(before['kind'], _CLASSES)} "
                  f"zone={_yes(before['area'])} id={_yes(before['entity'])} "
                  f"status={_STATUSES.get(before['status'], 'OTHER')} slot={_safe(before['missing'], _SLOTS)}")
        resolved = (f"result family={family} action={actual_action} class={actual_class} "
                    f"zone={_yes(intent.target.area)} id={_yes(intent.target.entity_id)} "
                    f"slot={_safe(intent.missing_slot, _SLOTS)} "
                    f"expected_action={_safe(expected.get('action'), _ACTIONS)} "
                    f"expected_class={_safe(expected.get('device_class'), _CLASSES)} "
                    f"expected_slot={_safe(expected.get('missing_slot'), _SLOTS)} "
                    f"confirm={_yes(intent.confirmation_required)} "
                    f"risk={intent.risk_level if intent.status == HomeIntent.STATUS_RESOLVED else 'UNASSESSED'} "
                    f"expected_confirm={_yes(expected['confirmation_required']) if 'confirmation_required' in expected else '-'}")
        filters = self.parser._resolver.filter_evidence()
        evidence = self._expected_evidence(expected, before, intent, normalize(text))
        return False, reason, [summary, "lex " + lex, parsed, resolved,
                               "filters independent/cumulative: " + filters, evidence]

    def run(self, suites, emit=print):
        total = sum(len(cases) for cases in suites)
        analyzed = matched = 0
        reasons = Counter()
        emit("MODE: B4.3 LOCAL DIAGNOSTICS (no ROS graph / HA / writes)")
        emit(f"ARCHIVED ALIASES: {self.archive_status}; live HA state NOT CHECKED")
        for number, cases in enumerate(suites, 1):
            emit(f"Suite {number:02d}: {len(cases)} scénario(s)")
            for i, (text, expected, _) in enumerate(cases, 1):
                prefix = f"S{number:02d}/T{i:03d}"
                try:
                    ok, reason, lines = self.evaluate(text, expected)
                except Exception:
                    # No exception repr, traceback, filename or private values.
                    emit(f"  {prefix}: DIAGNOSTIC_FAIL INTERNAL_OR_CONTRACT")
                    continue
                analyzed += 1
                matched += int(ok)
                if not ok:
                    reasons[reason] += 1
                emit(f"  {prefix}: {lines[0]}")
                for line in lines[1:]:
                    emit(f"    {line}")
        gaps = analyzed - matched
        emit(f"B4.3 DIAGNOSTIC {'COMPLETE' if analyzed == total else 'INCOMPLETE'}: "
             f"analyzed={analyzed}/{total} matched={matched} gaps={gaps}; HA_READS=0")
        if reasons:
            emit("GAP REASONS: " + " ".join(f"{key}={value}" for key, value in sorted(reasons.items())))
        return analyzed == total
