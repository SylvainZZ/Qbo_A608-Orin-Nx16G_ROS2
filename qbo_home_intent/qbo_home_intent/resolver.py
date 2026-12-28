"""Resolve using the intersection of explicitly supplied, exact criteria."""
from __future__ import annotations

from pathlib import Path
from .normalizer import normalize
from .private_data import private_resource
from .reference import load_objects, require
from .execution_policy import DOMAIN_BY_CLASS
from .opening_bindings import load_opening_bindings


class HomeResolver:
    def __init__(self, objects_path: Path | None = None, virtual_path: Path | None = None):
        objects_path = objects_path or private_resource("knowledge/home_objects.yaml")
        self._objects = load_objects(objects_path, "objects")
        self._virtual = load_objects(virtual_path or private_resource("knowledge/virtual_objects.yaml"), "virtual_objects")
        self._all = self._objects + self._virtual
        require(len({o["entity_id"] for o in self._all}) == len(self._all), "OBJECT_ENTITY_DUPLICATE")
        self.opening_bindings = load_opening_bindings(objects_path, self._objects)

    @property
    def objects(self):
        return tuple(self._all)

    def resolve(self, area="", device_class="", name="", entity_id="", allowed_domains=None):
        if not any((area, device_class, name, entity_id)):
            return []
        candidates = list(self._all)
        if entity_id:
            candidates = [o for o in candidates if o["entity_id"] == entity_id]
        if area:
            candidates = [o for o in candidates if o.get("area") == area]
        if device_class:
            candidates = [o for o in candidates if o["device_class"] == device_class or
                          (device_class == "sensor" and DOMAIN_BY_CLASS[o["device_class"]] == "sensor")]
        if name:
            candidates = [o for o in candidates if normalize(name) in
                          {normalize(a) for a in ([o.get("label", "")] if o.get("label_is_alias", True) else [])
                           + o.get("aliases", [])}]
        if allowed_domains is not None:
            candidates = [o for o in candidates if o["entity_id"].split(".")[0] in allowed_domains]
        return candidates

    def find_by_alias(self, alias):
        return self.resolve(name=alias)
