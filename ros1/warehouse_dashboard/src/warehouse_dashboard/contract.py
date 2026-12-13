"""ADR-072: the dashboard contract, read from web/contract.json (the one table the page, the fake backend, the mission
node and the tests share). Structural checks only: field names, types, enums. What a value means (a slot that exists,
a free via point) is checked by the mission queue (ADR-074) and the scene validator (ADR-073).

Pure Python, no ROS, no websockets.
"""

import json
import os
import re
from typing import Any, Dict, List, Optional

HERE = os.path.dirname(os.path.realpath(__file__))
PACKAGE_DIR = os.path.normpath(os.path.join(HERE, "..", ".."))
WEB_DIR = os.path.join(PACKAGE_DIR, "web")
CONTRACT_PATH = os.path.join(WEB_DIR, "contract.json")

_BASES = ("string", "number", "integer", "boolean", "object", "array", "any")
_ENUM = re.compile(r"^enum\(([^)]*)\)$")


def load(path: str = CONTRACT_PATH) -> Dict[str, Any]:
    with open(path, "r", encoding="utf-8") as f:
        return json.load(f)


class Contract:
    def __init__(self, doc: Optional[Dict[str, Any]] = None) -> None:
        self.doc = doc if doc is not None else load()
        self.version = int(self.doc["contract"])
        self.schemas = self.doc["schemas"]   # type: Dict[str, Dict[str, str]]
        self.topics = {t["name"]: t for t in self.doc["topics"]}
        self.limits = self.doc.get("limits", {})

    def topic(self, name: str) -> Dict[str, Any]:
        return self.topics[name]

    def schema_of(self, topic: str) -> Optional[str]:
        return self.topics[topic].get("json")

    def topic_for_cmd(self, cmd: str) -> str:
        for t in self.doc["topics"]:
            if t.get("cmd") == cmd:
                return t["name"]
        raise KeyError(cmd)

    def validate(self, schema: str, value: Any, where: str = "") -> List[str]:
        """Problems with `value` against schema `schema`; an empty list means it conforms."""
        if schema not in self.schemas:
            return ["%s: unknown schema %s" % (where or "message", schema)]
        if not isinstance(value, dict):
            return ["%s: expected an object" % (where or schema)]
        problems = []  # type: List[str]
        fields = self.schemas[schema]
        for name, spec in fields.items():
            optional = spec.startswith("?")
            if name not in value:
                if not optional:
                    problems.append("%s.%s: missing" % (where or schema, name))
                continue
            problems.extend(self._check(spec.lstrip("?"), value[name], "%s.%s" % (where or schema, name)))
        return problems

    def validate_topic(self, topic: str, value: Any) -> List[str]:
        schema = self.schema_of(topic)
        if schema is None:
            return ["%s: not a JSON topic" % topic]
        return self.validate(schema, value, topic)

    def _check(self, spec: str, v: Any, where: str) -> List[str]:
        nullable = spec.endswith("|null")
        base = spec[:-5] if nullable else spec
        if v is None:
            return [] if nullable else ["%s: null not allowed" % where]
        m = _ENUM.match(base)
        if m:
            allowed = m.group(1).split("|")
            return [] if isinstance(v, str) and v in allowed else ["%s: %r not in %s" % (where, v, allowed)]
        if base.startswith("[") and base.endswith("]"):
            inner = base[1:-1]
            if not isinstance(v, list):
                return ["%s: expected a list" % where]
            out = []  # type: List[str]
            for i, item in enumerate(v):
                if inner in _BASES:
                    out.extend(self._check(inner, item, "%s[%d]" % (where, i)))
                else:
                    out.extend(self.validate(inner, item, "%s[%d]" % (where, i)))
            return out
        if base.startswith("{") and base.endswith("}"):
            return self.validate(base[1:-1], v, where)
        return [] if _is_type(base, v) else ["%s: expected %s, got %r" % (where, base, v)]

    def spec_problems(self) -> List[str]:
        """Problems in the contract itself: every field spec parses and every referenced schema exists."""
        out = []  # type: List[str]
        for sname, fields in self.schemas.items():
            for fname, spec in fields.items():
                base = spec.lstrip("?")
                base = base[:-5] if base.endswith("|null") else base
                if _ENUM.match(base) or base in _BASES:
                    continue
                if (base.startswith("[") and base.endswith("]")) or (base.startswith("{") and base.endswith("}")):
                    inner = base[1:-1]
                    if inner in _BASES or inner in self.schemas:
                        continue
                out.append("%s.%s: bad spec %r" % (sname, fname, spec))
        for t in self.doc["topics"]:
            if "json" in t and t["json"] not in self.schemas:
                out.append("%s: unknown schema %s" % (t["name"], t["json"]))
            if t.get("dir") not in ("sub", "pub"):
                out.append("%s: dir must be sub or pub" % t["name"])
        return out


def _is_type(base: str, v: Any) -> bool:
    if base == "any":
        return True
    if base == "string":
        return isinstance(v, str)
    if base == "boolean":
        return isinstance(v, bool)
    if base == "integer":
        return isinstance(v, int) and not isinstance(v, bool)
    if base == "number":
        return isinstance(v, (int, float)) and not isinstance(v, bool)
    if base == "object":
        return isinstance(v, dict)
    if base == "array":
        return isinstance(v, list)
    return False
