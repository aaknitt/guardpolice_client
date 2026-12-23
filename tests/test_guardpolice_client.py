# SPDX-License-Identifier: GPL-3.0
"""Host program: receiver selection, argument hand-over and exit records."""

from __future__ import annotations

import json
import os
import signal

import pytest

import gp_config
import guardpolice_client as gc
import rx_monitor
from config_editor import semantic_errors
from receivers import EXIT_RESTART, RECEIVERS, load_receiver, pluto

ROOT = os.path.dirname(os.path.abspath(gc.__file__))


@pytest.fixture
def node(tmp_path, monkeypatch):
    """A config file plus isolated global state (config override, exit record, SIGTERM)."""
    monkeypatch.setattr(gp_config, "_OVERRIDE", None)
    monkeypatch.setenv("GUARDPOLICE_CONFIG", "")
    monkeypatch.setattr(gc, "configure_logging", lambda **kw: None)
    exits: list[dict] = []
    monkeypatch.setattr(rx_monitor, "write_last_exit", exits.append)
    old = signal.getsignal(signal.SIGTERM)
    cfg = tmp_path / "config.json"
    cfg.write_text(json.dumps({"freqs_mhz": [121.5]}))
    yield cfg, exits
    signal.signal(signal.SIGTERM, old)


def test_select_receiver_order():
    assert gc.select_receiver([], {}) == "pluto"
    assert gc.select_receiver([], {"receiver": "other"}) == "other"
    assert gc.select_receiver(["--receiver", "pluto"], {"receiver": "other"}) == "pluto"


def test_help_works_without_a_config(node, tmp_path, capsys):
    with pytest.raises(SystemExit) as e:
        gc.main(["-c", str(tmp_path / "missing.json"), "--help"])
    assert e.value.code == 0
    assert "--freqs-mhz" in capsys.readouterr().out


def test_every_receiver_has_the_interface():
    for name in RECEIVERS:
        mod = load_receiver(name)
        assert callable(mod.run)
        gc.build_arg_parser(mod)
    with pytest.raises(ValueError, match="unknown receiver"):
        load_receiver("nope")


def test_main_passes_arguments_and_records_exit(node, monkeypatch):
    cfg, exits = node
    seen = {}

    def run(args, ctx):
        seen.update(vars(args), ctx=ctx)
        return EXIT_RESTART

    monkeypatch.setattr(pluto, "run", run)
    assert gc.main(["-c", str(cfg), "--freqs-mhz", "121.5,122.0", "--gain", "33"]) == EXIT_RESTART
    assert (seen["freqs_mhz"], seen["gain"], seen["config"]) == ("121.5,122.0", 33.0, str(cfg))
    assert seen["ctx"]["cfg"] == {"freqs_mhz": [121.5]}
    assert seen["ctx"]["config_path"] == str(cfg)
    assert exits[0]["reason"] == "restarted from the web monitor"


def test_main_records_crash_and_early_stop(node, monkeypatch):
    cfg, exits = node

    def crash(args, ctx):
        raise RuntimeError("boom")

    monkeypatch.setattr(pluto, "run", crash)
    with pytest.raises(RuntimeError):
        gc.main(["-c", str(cfg)])
    assert exits[-1]["reason"] == "RuntimeError: boom"

    def stopped(args, ctx):
        raise KeyboardInterrupt

    monkeypatch.setattr(pluto, "run", stopped)
    assert gc.main(["-c", str(cfg)]) == 130


def test_bad_config_is_a_clean_error(node, tmp_path, capsys):
    cfg, _ = node
    assert gc.main(["-c", str(tmp_path / "missing.json")]) == 2
    assert "cannot read config" in capsys.readouterr().err
    cfg.write_text(json.dumps({"receiver": "nope"}))
    assert gc.main(["-c", str(cfg)]) == 2
    assert "unknown receiver 'nope'" in capsys.readouterr().err


def test_example_config_is_valid_and_does_not_upload():
    with open(os.path.join(ROOT, "config_example.json"), encoding="utf-8") as f:
        cfg = json.load(f)
    assert semantic_errors(cfg) == {}
    assert cfg["receiver"] in RECEIVERS
    assert cfg["upload"]["enabled"] is False
