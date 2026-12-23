#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0
"""Schema-driven editing of the node config file for the rx_monitor Config tab.

``config_schema.json`` (standard JSON Schema plus a few ``x-`` keys) decides
which fields the page shows and how a change takes effect (``x-apply``):

- ``live``: the running trap applies it at its next idle block
- ``next_recording``: read fresh by process_recording / upload for each recording
- ``restart``: the trap only reads it at start
- ``monitor``: the web monitor rebinds itself

Changes arrive as ``{dotted.path: {"old": value_the_page_saw, "new": value}}``.
The file is re-read before saving, and a field that changed on disk since the
page loaded it (``aoa_calibrate.py``, a hand edit) is refused rather than
overwritten. Keys the schema does not describe are kept untouched. Each save
leaves a timestamped copy of the previous file in ``config_backups/`` next to it.
"""

from __future__ import annotations

import copy
import hashlib
import ipaddress
import json
import os
import tempfile
import threading
import time
from typing import Any

_THIS_DIR = os.path.dirname(os.path.abspath(__file__))
DEFAULT_SCHEMA = os.path.join(_THIS_DIR, "config_schema.json")
BACKUP_DIR_NAME = "config_backups"
KEEP_BACKUPS = 20
APPLY_ORDER = ("restart", "live", "monitor", "next_recording")
_MISSING = object()


def load_schema(path: str = DEFAULT_SCHEMA) -> dict[str, Any]:
    with open(path, encoding="utf-8") as f:
        return json.load(f)


def leaf_fields(schema: dict[str, Any], prefix: str = "") -> dict[str, dict[str, Any]]:
    """Dotted path -> field schema for every non-object property."""
    out: dict[str, dict[str, Any]] = {}
    for key, sub in (schema.get("properties") or {}).items():
        path = f"{prefix}{key}"
        if sub.get("type") == "object":
            out.update(leaf_fields(sub, path + "."))
        else:
            out[path] = sub
    return out


def get_path(cfg: dict[str, Any], path: str, default: Any = None) -> Any:
    node: Any = cfg
    for part in path.split("."):
        if not isinstance(node, dict) or part not in node:
            return default
        node = node[part]
    return node


def set_path(cfg: dict[str, Any], path: str, value: Any) -> None:
    parts = path.split(".")
    node = cfg
    for part in parts[:-1]:
        nxt = node.get(part)
        if not isinstance(nxt, dict):
            nxt = {}
            node[part] = nxt
        node = nxt
    node[parts[-1]] = value


def _types(field: dict[str, Any]) -> list[str]:
    t = field.get("type", "string")
    return list(t) if isinstance(t, list) else [t]


def check_value(field: dict[str, Any], value: Any) -> str | None:
    """Error message if ``value`` does not fit the field schema, else None."""
    types = _types(field)
    if value is None:
        return None if "null" in types else "required"
    if "array" in types:
        if not isinstance(value, list):
            return "must be a list"
        if len(value) < int(field.get("minItems", 0)):
            return f"needs at least {field['minItems']} value(s)"
        item = field.get("items") or {}
        for i, v in enumerate(value):
            err = check_value(item, v)
            if err:
                return f"item {i + 1}: {err}"
        return None
    if "boolean" in types and isinstance(value, bool):
        pass
    elif "integer" in types and isinstance(value, int) and not isinstance(value, bool):
        pass
    elif "number" in types and isinstance(value, (int, float)) and not isinstance(value, bool):
        if value != value or value in (float("inf"), float("-inf")):
            return "must be a finite number"
    elif "string" in types and isinstance(value, str):
        if field.get("format") == "ipv4":
            try:
                ipaddress.IPv4Address(value)
            except ValueError:
                return "must be an IPv4 address"
        if field.get("format") == "uri" and not value.startswith(("http://", "https://")):
            return "must start with http:// or https://"
    else:
        return f"must be {' or '.join(t for t in types if t != 'null')}"
    if "enum" in field and value not in field["enum"]:
        return f"must be one of {', '.join(map(str, field['enum']))}"
    if isinstance(value, (int, float)) and not isinstance(value, bool):
        if "minimum" in field and value < field["minimum"]:
            return f"must be at least {field['minimum']}"
        if "maximum" in field and value > field["maximum"]:
            return f"must be at most {field['maximum']}"
    return None


def semantic_errors(cfg: dict[str, Any]) -> dict[str, str]:
    """Checks that need the trap's own parsing (the listen plan, rx_port, bind names...)."""
    from gp_channel_plan import build_channel_plan, process_opts_from_cfg, resolve_freqs_mhz
    from gp_config import monitor_settings, pluto_rx_port, pluto_section, rx_delay_section

    errs: dict[str, str] = {}
    pcfg = pluto_section(cfg)
    try:
        rate = int(pcfg.get("sample_rate_hz") or pcfg.get("stream_sample_rate_hz", 2_048_000))
        build_channel_plan(cfg, freqs_mhz=resolve_freqs_mhz(cfg), sample_rate_hz=rate)
    except (TypeError, ValueError) as e:
        errs["freqs_mhz"] = str(e)
    try:
        process_opts_from_cfg(cfg)
    except (TypeError, ValueError) as e:
        errs["channelizer"] = str(e)
    try:
        pluto_rx_port(pcfg)
    except ValueError as e:
        errs["pluto.rx_port"] = str(e)
    try:
        rx_delay_section(cfg)
    except ValueError as e:
        errs["rx_delay"] = str(e)
    try:
        monitor_settings(cfg)
    except ValueError as e:
        errs["monitor.bind"] = str(e)
    return errs


def apply_classes(paths: list[str], fields: dict[str, dict[str, Any]]) -> dict[str, list[str]]:
    out: dict[str, list[str]] = {}
    for p in paths:
        out.setdefault(fields.get(p, {}).get("x-apply", "restart"), []).append(p)
    return {k: out[k] for k in APPLY_ORDER if k in out}


def file_version(path: str) -> str:
    try:
        with open(path, "rb") as f:
            return hashlib.sha256(f.read()).hexdigest()[:16]
    except OSError:
        return ""


def write_with_backup(path: str, cfg: dict[str, Any], *, keep: int = KEEP_BACKUPS) -> str | None:
    """Atomically replace ``path``; the previous file goes to ``config_backups/`` beside it.

    Returns the backup path.
    """
    backup_dir = os.path.join(os.path.dirname(os.path.abspath(path)), BACKUP_DIR_NAME)
    backup = None
    if os.path.isfile(path):
        os.makedirs(backup_dir, exist_ok=True)
        stem = os.path.splitext(os.path.basename(path))[0]
        backup = os.path.join(backup_dir, f"{stem}.{time.strftime('%Y%m%d-%H%M%S')}.json")
        with open(path, "rb") as src, open(backup, "wb") as dst:
            dst.write(src.read())
        olds = sorted(f for f in os.listdir(backup_dir) if f.startswith(stem + ".") and f.endswith(".json"))
        for old in olds[:-keep]:
            try:
                os.unlink(os.path.join(backup_dir, old))
            except OSError:
                pass
    directory = os.path.dirname(os.path.abspath(path)) or "."
    fd, tmp = tempfile.mkstemp(prefix=".tmp-", suffix=".json", dir=directory)
    try:
        with os.fdopen(fd, "w", encoding="utf-8") as f:
            json.dump(cfg, f, indent=2)
            f.write("\n")
        if os.path.isfile(path):
            os.chmod(tmp, os.stat(path).st_mode & 0o777)
        os.replace(tmp, path)
    except Exception:
        try:
            os.unlink(tmp)
        except OSError:
            pass
        raise
    return backup


class ConfigEditor:
    def __init__(self, path: str, schema_path: str = DEFAULT_SCHEMA):
        self.path = os.path.abspath(path)
        self.schema_path = schema_path
        self.lock = threading.Lock()

    def _read(self) -> dict[str, Any]:
        with open(self.path, encoding="utf-8") as f:
            return json.load(f)

    def view(self) -> dict[str, Any]:
        """Schema, current values (secrets withheld) and file version for the page."""
        schema = load_schema(self.schema_path)
        fields = leaf_fields(schema)
        cfg = self._read()
        values: dict[str, Any] = {}
        secrets_set: list[str] = []
        for path, field in fields.items():
            v = get_path(cfg, path, _MISSING)
            if field.get("x-secret"):
                if v not in (_MISSING, None, ""):
                    secrets_set.append(path)
                continue
            if v is not _MISSING:
                values[path] = v
        return {
            "path": self.path,
            "version": file_version(self.path),
            "schema": schema,
            "values": values,
            "secrets_set": secrets_set,
        }

    def save(self, changes: dict[str, Any]) -> tuple[dict[str, Any], dict[str, Any] | None]:
        """Validate and write ``{path: {"old", "new"}}``.

        Returns (result for the page, the new config or None). The result never
        contains secret values.
        """
        schema = load_schema(self.schema_path)
        fields = leaf_fields(schema)
        errors: dict[str, str] = {}
        conflicts: dict[str, Any] = {}
        if not isinstance(changes, dict) or not changes:
            return {"ok": False, "errors": {"": "no changes"}}, None
        with self.lock:
            cfg = self._read()
            new_cfg = copy.deepcopy(cfg)
            changed: list[str] = []
            for path, ch in changes.items():
                field = fields.get(path)
                if field is None:
                    errors[path] = "not an editable field"
                    continue
                if not isinstance(ch, dict) or "new" not in ch:
                    errors[path] = "malformed change"
                    continue
                new = ch["new"]
                err = check_value(field, new)
                if err:
                    errors[path] = err
                    continue
                disk = get_path(cfg, path, None)
                if not field.get("x-secret") and "old" in ch and disk != ch["old"]:
                    conflicts[path] = disk
                    continue
                if disk != new:
                    set_path(new_cfg, path, new)
                    changed.append(path)
            if errors or conflicts:
                return {"ok": False, "errors": errors, "conflicts": conflicts}, None
            if not changed:
                return {"ok": True, "changed": [], "apply": {}, "version": file_version(self.path)}, None
            sem = semantic_errors(new_cfg)
            if sem:
                return {"ok": False, "errors": sem}, None
            backup = write_with_backup(self.path, new_cfg)
        result = {
            "ok": True,
            "changed": changed,
            "apply": apply_classes(changed, fields),
            "backup": backup,
            "version": file_version(self.path),
        }
        return result, new_cfg
