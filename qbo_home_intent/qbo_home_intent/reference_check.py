"""Local read-only audit. No ROS, sockets, private values or modifications."""
from __future__ import annotations

from .private_data import private_resource
from .reference import ReferenceError, load_mapping, load_actions, load_areas, load_aliases, load_objects, require
from .resolver import HomeResolver
from .validator import IntentValidator
from .opening_bindings import validate_opening_links


def check_references(resource=private_resource):
    """Aggregated checks; only fixed filenames, stable codes and line numbers."""
    results = {}
    loaded = {}

    def check(label, fn):
        try:
            loaded[label] = fn()
            results[label] = "PASS"
        except ReferenceError as exc:
            results[label] = "FAIL " + str(exc)
        except Exception:
            # Even errors from malformed private YAML types must remain private.
            results[label] = "FAIL RESOURCE_INVALID_OR_MISSING"

    check("actions.yaml", lambda: load_actions(resource("config/actions.yaml")))
    check("areas.yaml", lambda: load_areas(resource("config/areas.yaml")))
    check("aliases.yaml", lambda: load_aliases(resource("config/aliases.yaml")))
    check("home_objects.yaml", lambda: load_objects(resource("knowledge/home_objects.yaml"), "objects"))
    check("virtual_objects.yaml", lambda: load_objects(resource("knowledge/virtual_objects.yaml"), "virtual_objects"))
    for filename in ("capabilities.yaml", "safety.yaml"):
        check(filename, lambda: load_mapping(resource("config/" + filename)))
    if all(results[f] == "PASS" for f in ("capabilities.yaml", "safety.yaml")):
        check("capabilities + safety schema", lambda: IntentValidator(
            resource("config/capabilities.yaml"), resource("config/safety.yaml")))
    else:
        results["capabilities + safety schema"] = "FAIL PREREQUISITE"

    def links():
        resolver = HomeResolver(resource("knowledge/home_objects.yaml"),
                                resource("knowledge/virtual_objects.yaml"))
        objects = {o["entity_id"]: o for o in resolver.objects}
        areas = loaded["areas.yaml"]
        for obj in objects.values():
            require(not obj.get("area") or obj["area"] in areas, "OBJECT_AREA_UNKNOWN")
        for group in loaded["aliases.yaml"].values():
            for spec in group.values():
                target = spec.get("entity_id")
                if target:
                    require(target in objects, "ALIAS_ENTITY_UNKNOWN")
                    kind = spec.get("device_class")
                    require(not kind or kind == objects[target]["device_class"] or
                            kind == "sensor" and target.startswith("sensor."), "ALIAS_OBJECT_CLASS_MISMATCH")
        validator = loaded["capabilities + safety schema"]
        for obj in objects.values():
            require(validator._capability(obj["device_class"]) is not None, "OBJECT_CAPABILITY_UNKNOWN")
        validate_opening_links(resolver.opening_bindings, areas, validator)

    if all(v == "PASS" for v in results.values()):
        check("cross references", links)
    else:
        results["cross references"] = "FAIL PREREQUISITE"
    return results
