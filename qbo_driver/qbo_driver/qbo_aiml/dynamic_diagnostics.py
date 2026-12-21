"""Experimental, bounded source-specific diagnostic parser, independent of ROS/ML."""
from dataclasses import dataclass
from decimal import Decimal
from pathlib import Path
import re
from .diagnostic_knowledge import (
    DiagnosticKnowledge, canonical, level_name, read_json, require, fields, digest,
)

NUM = re.compile(r"-?(?:0|[1-9][0-9]{0,4})\.[0-9]", re.ASCII)
TOKEN = re.compile(r"[A-Za-z0-9_.:-]{1,256}", re.ASCII)
EXIT = re.compile(r"(-?(?:0|[1-9][0-9]{0,2})): (.{0,300})", re.ASCII)
LEVEL = {"warn": 1, "error": 2}
MAX_MESSAGE = 2048


@dataclass(frozen=True)
class Event:
    intent_id: str
    possible_levels: tuple
    response: str
    value: str | None = None  # exact decimal as emitted, not a fresh measurement
    unit: str | None = None


@dataclass(frozen=True)
class DynamicDecision:
    reason: str
    events: tuple = ()

    @property
    def response(self):
        return " ".join(x.response for x in self.events) if self.events else None


class DynamicDiagnostics:
    """Static lookup first; dynamic contracts use the audited threshold profile only."""

    def __init__(self, directory):
        self.static = DiagnosticKnowledge(directory)
        doc = read_json(Path(directory) / "dynamic.json")
        fields(doc, "schema_version source_commit source_sha256 threshold_profile routes")
        require(type(doc["schema_version"]) is int and doc["schema_version"] == 1, "Unknown dynamic schema")
        require(isinstance(doc["source_commit"], str) and re.fullmatch(r"[a-f0-9]{40}", doc["source_commit"]), "Missing source commit")
        self.sources = doc["source_sha256"]
        require(isinstance(self.sources, dict) and self.sources, "Missing source provenance")
        for path, sha in self.sources.items():
            require(not Path(path).is_absolute() and ".." not in Path(path).parts and
                    isinstance(sha, str) and re.fullmatch(r"[a-f0-9]{64}", sha), "Invalid source fingerprint")
        self.profile = doc["threshold_profile"]
        require(isinstance(self.profile, dict) and set(self.profile) == {"power", "temp", "ram", "cpu", "gpu", "storage"}, "Invalid threshold profile")
        for key, pair in self.profile.items():
            require(isinstance(pair, list) and len(pair) == 2 and
                    all(type(x) in (float, int) and 0 <= x <= 10000 for x in pair)
                    and pair[0] < pair[1], "Invalid thresholds")
            require(key not in {"ram", "cpu", "gpu", "storage"} or pair[1] <= 100, "Invalid percentage threshold")
        self.routes = {}
        require(isinstance(doc["routes"], list) and doc["routes"], "Missing routes")
        for route in doc["routes"]:
            fields(route, "hardware status_names mode order rules jtop_excludes")
            require(route["mode"] in ("single", "composite") and canonical(route["hardware"]) and
                    "|" not in route["hardware"], "Invalid route")
            order = route["order"]
            require(isinstance(order, list) and order and all(isinstance(s, str) and s for s in order)
                    and len(order) == len(set(order)), "Invalid slot order")
            require(isinstance(route["jtop_excludes"], list) and set(route["jtop_excludes"]) <= set(order)
                    and ("jtop" in order or not route["jtop_excludes"]), "Invalid exclusions")
            seen = set()
            require(isinstance(route["rules"], list) and route["rules"], "Missing rules")
            for rule in route["rules"]:
                kind = rule.get("kind")
                fields(rule, "id slot kind pattern levels response evidence" +
                       (" threshold unit minimum maximum" if kind == "number" else ""))
                require(kind in ("exact", "number", "opaque", "token", "exit") and rule["slot"] in order, "Invalid rule kind or slot")
                require(isinstance(rule["id"], str) and re.fullmatch(r"diagnostic\.[a-z0-9_]+\.[a-z0-9_]+", rule["id"]), "Invalid diagnostic ID")
                pattern = rule["pattern"]
                require(isinstance(pattern, str) and pattern.strip() and
                        not any(c in pattern for c in ";\r\n") and pattern not in seen, "Duplicate or invalid pattern")
                seen.add(pattern)
                require(isinstance(rule["levels"], list) and rule["levels"] and
                        len(set(rule["levels"])) == len(rule["levels"]) and set(rule["levels"]) <= set(LEVEL), "Invalid levels")
                response = rule["response"]
                require(isinstance(response, str) and response.strip() and not any(c in response for c in "\r\n"), "Invalid response")
                if kind == "number":
                    require(rule["threshold"] in self.profile and rule["unit"] in ("W", "°C", "%") and
                            type(rule["minimum"]) in (int, float) and type(rule["maximum"]) in (int, float) and
                            -10000 <= rule["minimum"] < rule["maximum"] <= 10000 and set(rule["levels"]) == set(LEVEL)
                            and response.count("{value}") == 1, "Invalid numeric contract")
                    response = response.replace("{value}", "")
                require("{" not in response and "}" not in response, "Unexpected response template")
                require(isinstance(rule["evidence"], list) and rule["evidence"], "Missing evidence")
                for e in rule["evidence"]:
                    fields(e, "path line literal")
                    require(e["path"] in self.sources and type(e["line"]) is int and e["line"] > 0
                            and isinstance(e["literal"], str) and e["literal"], "Invalid evidence")
            # No prefix overlap with another rule (would make classification ambiguous).
            for a in route["rules"]:
                for b in route["rules"]:
                    if a is not b and a["kind"] != "exact":
                        require(not b["pattern"].startswith(a["pattern"]), "Overlapping dynamic rules")
            require(isinstance(route["status_names"], list) and route["status_names"], "Missing status names")
            for name in route["status_names"]:
                require(canonical(name) and "|" not in name, "Invalid status name")
                key = canonical(route["hardware"]), canonical(name)
                require(key not in self.routes, "Duplicate dynamic route")
                self.routes[key] = route

    def verify_sources(self, root):
        self.static.verify_sources(root)
        for path, sha in self.sources.items():
            require(digest(Path(root) / path) == sha, f"Source changed: {path}")
        for route in self.routes.values():
            for rule in route["rules"]:
                for e in rule["evidence"]:
                    lines = (Path(root) / e["path"]).read_text(encoding="utf-8").splitlines()
                    require(e["line"] <= len(lines) and e["literal"] in lines[e["line"]-1], "Source witness mismatch")
        # Profile is the checked-in launch YAML, not a claim about live parameters.
        config = (Path(root) / "qbo_driver/config/OrinA608Diag_param.yaml").read_text()
        for name, pair in self.profile.items():
            for stage, expected in zip(("warning", "error"), pair):
                match = re.findall(r"^\s*"+name+"_"+stage+r"_threshold:\s*([0-9.]+)\s*$", config, re.M)
                require(len(match) == 1 and Decimal(match[0]) == Decimal(str(expected)), "Threshold profile differs from YAML")

    def _parse(self, rule, segment):
        pattern, kind = rule["pattern"], rule["kind"]
        if kind == "exact":
            if segment != pattern:
                return None
            suffix = ""
        elif segment.startswith(pattern):
            suffix = segment[len(pattern):]
        else:
            return None
        levels = tuple(rule["levels"])
        response, value, unit = rule["response"], None, None
        if kind == "number":
            if not NUM.fullmatch(suffix):
                return None
            n = Decimal(suffix)
            if not Decimal(str(rule["minimum"])) <= n <= Decimal(str(rule["maximum"])):
                return None
            warn, error = (Decimal(str(x)) for x in self.profile[rule["threshold"]])
            # Publisher rounds to one decimal AFTER computing severity.
            # Keep both possible levels in the 0.05-wide boundary region.
            lo, hi = max(n-Decimal("0.05"), Decimal(str(rule["minimum"]))), min(n+Decimal("0.05"), Decimal(str(rule["maximum"])))
            levels = tuple(l for l, possible in (("warn", hi >= warn and lo < error),
                            ("error", hi >= error)) if possible)
            if not levels:
                return None
            value, unit = suffix, rule["unit"]
            response = response.replace("{value}", suffix.replace(".", ","))
        elif kind == "token" and not TOKEN.fullmatch(suffix):
            return None
        elif kind == "opaque" and not suffix.strip():
            return None
        elif kind == "exit":
            m = EXIT.fullmatch(suffix)
            if not m or not 1 <= abs(int(m[1])) <= 255:
                return None
        # Never pass free-form error details or device identifiers to speech.
        return Event(rule["id"], levels, response, value, unit)

    def resolve(self, key, severity, message):
        if (not isinstance(key, str) or key.count("|") != 1 or len(key) > 512
                or not isinstance(message, str) or not message.strip() or len(message) > MAX_MESSAGE
                or any(not c.isprintable() for c in message)):
            return DynamicDecision("invalid_input")
        level = level_name(severity)
        hw, name = map(canonical, key.split("|"))
        if not hw or not name or level is None:
            return DynamicDecision("invalid_input")
        static = self.static.resolve(key, severity, message)
        if static.intent_id:
            return DynamicDecision("matched_static", (Event(static.intent_id, (level,), static.response),))
        route = self.routes.get((hw, name))
        if not route or level not in LEVEL:
            return DynamicDecision("unknown_event")
        segments = message.split("; ") if route["mode"] == "composite" else [message]
        if len(segments) > len(route["order"]) or any(not s for s in segments):
            return DynamicDecision("invalid_composite")
        events, slots = [], []
        for segment in segments:
            matches = [(r, e) for r in route["rules"] if (e := self._parse(r, segment)) is not None]
            if len(matches) != 1:
                return DynamicDecision("unknown_event" if not matches else "ambiguous_event")
            rule, event = matches[0]
            # Arbitrary jtop exception text can itself contain '; '.
            # Do not interpret additional segments after an opaque exception.
            if route["mode"] == "composite" and rule["kind"] == "opaque" and len(segments) != 1:
                return DynamicDecision("ambiguous_composite")
            if rule["slot"] in slots:
                return DynamicDecision("invalid_composite")
            slots.append(rule["slot"])
            events.append(event)
        if slots != sorted(slots, key=route["order"].index) or (
                "jtop" in slots and set(slots) & set(route["jtop_excludes"])):
            return DynamicDecision("invalid_composite")
        # Overall level is the maximum of the component levels. Keep only
        # assignments consistent with the published aggregate severity.
        target = LEVEL[level]
        from itertools import product
        assignments = [xs for xs in product(*(e.possible_levels for e in events))
                       if max(LEVEL[x] for x in xs) == target]
        if not assignments:
            return DynamicDecision("severity_mismatch")
        events = tuple(Event(e.intent_id, tuple(l for l in e.possible_levels
                             if any(xs[i] == l for xs in assignments)), e.response, e.value, e.unit)
                       for i, e in enumerate(events))
        return DynamicDecision("matched_dynamic" if len(events) == 1 else "matched_composite", events)
