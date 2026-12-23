#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0
"""Config tab: schema checks, safe saves, apply classes and the monitor's HTTP endpoints."""

from __future__ import annotations

import json
import os
import urllib.error
import urllib.request

import pytest

import config_editor
from config_editor import ConfigEditor, apply_classes, check_value, leaf_fields, load_schema
from gp_config import monitor_settings
from rx_monitor import resolve_bind

BASE = {
    "freqs_mhz": [121.5],
    "tune_offset_hz": 400000,
    "snr_threshold_db": 10,
    "unknown_key": {"kept": True},
    "pluto": {"host": "192.168.2.1", "sample_rate_hz": 3000000, "gain_db": 50, "rx_port": 1},
    "upload": {"enabled": True, "bearer_token": "s3cret", "node_id": "n1"},
    "interferometer": {"spacing_m": 0.9, "baseline_azimuth_deg": 90.0, "phase_offset_rad": 0.5},
}


@pytest.fixture()
def cfg_file(tmp_path):
    p = tmp_path / "config_test.json"
    p.write_text(json.dumps(BASE, indent=2))
    return p


def test_schema_covers_node_config_keys() -> None:
    fields = leaf_fields(load_schema())
    for path in ("freqs_mhz", "pluto.gain_db", "monitor.bind", "upload.bearer_token", "demod.envelope_mode"):
        assert path in fields
    for path, f in fields.items():
        assert f.get("x-apply") in ("live", "next_recording", "restart", "monitor"), path
        if f.get("x-mlat-warning"):
            assert f.get("x-advanced") is True, f"{path} has x-mlat-warning but is not x-advanced"
    for removed in ("upload.node_id", "upload.send_rx2", "pluto.rx_channels", "interferometer.spacing_m"):
        assert removed not in fields


def test_check_value_types_and_ranges() -> None:
    f = {"type": "number", "minimum": 0, "maximum": 73}
    assert check_value(f, 40) is None
    assert "at most" in check_value(f, 80)
    assert check_value(f, True) is not None
    assert check_value(f, None) == "required"
    assert check_value({"type": ["number", "null"]}, None) is None
    assert check_value({"type": "integer", "enum": [1, 2]}, 3) is not None
    assert check_value({"type": "string", "format": "ipv4"}, "192.168.2.300") is not None
    arr = {"type": "array", "items": {"type": "number", "minimum": 30}, "minItems": 1}
    assert check_value(arr, []) is not None
    assert "item 2" in check_value(arr, [121.5, 10])


def test_view_withholds_secrets(cfg_file) -> None:
    v = ConfigEditor(str(cfg_file)).view()
    assert "upload.bearer_token" not in v["values"]
    assert v["secrets_set"] == ["upload.bearer_token"]
    assert "s3cret" not in json.dumps(v)
    assert v["values"]["pluto.gain_db"] == 50


def test_save_writes_backup_keeps_unknown_keys_and_classifies(cfg_file, tmp_path) -> None:
    ed = ConfigEditor(str(cfg_file))
    res, new = ed.save({
        "pluto.gain_db": {"old": 50, "new": 40},
        "pluto.sample_rate_hz": {"old": 3000000, "new": 2048000},
        "upload.timeout_s": {"old": None, "new": 90},
        "monitor.bind": {"old": None, "new": ["localhost", "tailnet"]},
    })
    assert res["ok"], res
    assert res["apply"] == {
        "restart": ["pluto.sample_rate_hz"],
        "live": ["pluto.gain_db"],
        "monitor": ["monitor.bind"],
        "next_recording": ["upload.timeout_s"],
    }
    assert "s3cret" not in json.dumps(res)
    disk = json.loads(cfg_file.read_text())
    assert disk == new
    assert disk["unknown_key"] == {"kept": True}
    assert disk["interferometer"]["phase_offset_rad"] == 0.5
    assert disk["upload"]["bearer_token"] == "s3cret"
    assert disk["monitor"]["bind"] == ["localhost", "tailnet"]
    backups = os.listdir(tmp_path / config_editor.BACKUP_DIR_NAME)
    assert len(backups) == 1
    assert json.loads((tmp_path / config_editor.BACKUP_DIR_NAME / backups[0]).read_text()) == BASE


def test_save_refuses_field_changed_on_disk(cfg_file) -> None:
    ed = ConfigEditor(str(cfg_file))
    disk = json.loads(cfg_file.read_text())
    disk["snr_threshold_db"] = 14
    cfg_file.write_text(json.dumps(disk))
    res, new = ed.save({"snr_threshold_db": {"old": 10, "new": 12}})
    assert not res["ok"] and res["conflicts"] == {"snr_threshold_db": 14} and new is None
    res, _ = ed.save({"pluto.gain_db": {"old": 50, "new": 45}})
    assert res["ok"]
    assert json.loads(cfg_file.read_text())["snr_threshold_db"] == 14


def test_save_rejects_bad_values_and_bad_plans(cfg_file) -> None:
    ed = ConfigEditor(str(cfg_file))
    res, _ = ed.save({"pluto.gain_db": {"old": 50, "new": 99}})
    assert not res["ok"] and "pluto.gain_db" in res["errors"]
    res, _ = ed.save({"freqs_mhz": {"old": [121.5], "new": [121.5, 135.0]}})
    assert not res["ok"] and "freqs_mhz" in res["errors"]
    res, _ = ed.save({"not.in.schema": {"new": 1}})
    assert not res["ok"]
    assert json.loads(cfg_file.read_text()) == BASE


def test_secret_replace_and_clear(cfg_file) -> None:
    ed = ConfigEditor(str(cfg_file))
    res, _ = ed.save({"upload.bearer_token": {"new": "fresh"}})
    assert res["ok"] and json.loads(cfg_file.read_text())["upload"]["bearer_token"] == "fresh"
    res, _ = ed.save({"upload.bearer_token": {"new": None}})
    assert res["ok"] and json.loads(cfg_file.read_text())["upload"]["bearer_token"] is None


def test_apply_classes_unknown_path_needs_restart() -> None:
    assert apply_classes(["x.y"], {}) == {"restart": ["x.y"]}


def test_monitor_settings() -> None:
    assert monitor_settings({}) == (["localhost"], 8780)
    assert monitor_settings({"pluto": {"monitor_port": 8790}}) == (["localhost"], 8790)
    assert monitor_settings({"monitor": {"bind": "Tailnet", "port": 0}}) == (["tailnet"], 0)
    assert monitor_settings({"monitor": {"bind": ["localhost", "100.64.0.10", "localhost"]}})[0] == [
        "localhost",
        "100.64.0.10",
    ]
    with pytest.raises(ValueError):
        monitor_settings({"monitor": {"bind": ["lan"]}})
    with pytest.raises(ValueError):
        monitor_settings({"monitor": {"bind": []}})


def test_resolve_bind(monkeypatch) -> None:
    import rx_monitor

    monkeypatch.setattr(rx_monitor, "tailnet_ipv4", lambda: None)
    assert resolve_bind(["localhost", "tailnet"]) == (["127.0.0.1"], ["tailnet"])
    monkeypatch.setattr(rx_monitor, "tailnet_ipv4", lambda: "100.64.0.10")
    assert resolve_bind(["localhost", "tailnet"]) == (["127.0.0.1", "100.64.0.10"], [])
    assert resolve_bind(["localhost", "all"]) == (["0.0.0.0"], [])


def _req(url, body=None, header=True):
    data = None if body is None else json.dumps(body).encode()
    headers = {"Content-Type": "application/json"}
    if header:
        headers["X-GP-Monitor"] = "1"
    req = urllib.request.Request(url, data=data, headers=headers)
    try:
        with urllib.request.urlopen(req, timeout=5) as r:
            return r.status, json.loads(r.read() or b"null")
    except urllib.error.HTTPError as e:
        return e.code, json.loads(e.read() or b"null")


def test_trap_monitor_endpoints(cfg_file, tmp_path, monkeypatch) -> None:
    import socket

    import rx_monitor

    monkeypatch.setattr(rx_monitor, "last_exit_path", lambda: str(tmp_path / "last_exit.json"))
    s = socket.socket()
    s.bind(("127.0.0.1", 0))
    port = s.getsockname()[1]
    s.close()
    tap = rx_monitor.start_passive(json.loads(cfg_file.read_text()), str(cfg_file), port=port)
    assert tap is not None
    url = f"http://127.0.0.1:{port}"
    try:
        tap.board.phase("xo_lock", "running", "INVALID after 10 of 90 s")
        code, st = _req(url + "/status")
        assert code == 200 and st["role"] == "trap"
        assert [p["state"] for p in st["phases"] if p["id"] == "xo_lock"] == ["running"]
        assert st["web"]["urls"] == [f"http://127.0.0.1:{port}/"]

        code, view = _req(url + "/config")
        assert code == 200 and "s3cret" not in json.dumps(view)

        code, _ = _req(url + "/config", {"changes": {"pluto.gain_db": {"old": 50, "new": 40}}}, header=False)
        assert code == 403
        code, res = _req(url + "/config", {"changes": {
            "pluto.gain_db": {"old": 50, "new": 40},
            "pluto.sample_rate_hz": {"old": 3000000, "new": 2048000},
        }})
        assert code == 200 and res["ok"]
        cfg, live = tap.take_config()
        assert live == ["pluto.gain_db"] and cfg["pluto"]["gain_db"] == 40
        assert tap.take_config() is None
        code, st = _req(url + "/status")
        assert st["config"]["restart_needed"] == ["pluto.sample_rate_hz"]

        code, res = _req(url + "/restart", {})
        assert code == 200 and tap.restart.is_set()
    finally:
        tap.web.close()
        tap.stop.set()
