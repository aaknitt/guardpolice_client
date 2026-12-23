# SPDX-License-Identifier: GPL-3.0
"""Settings, logs and recordings belong in the client folder, not beside the modules in lib/."""

from __future__ import annotations

import os
import subprocess
import sys

import pytest

import gp_channel_plan
import gp_config
import gp_logging
import level_cal
import level_cal_app
import process_recording

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def test_default_paths_are_in_the_client_folder(monkeypatch):
    monkeypatch.delenv("GUARDPOLICE_CONFIG", raising=False)
    monkeypatch.delenv("GUARDPOLICE_LOG_REL_DIR", raising=False)
    monkeypatch.setattr(gp_config, "_OVERRIDE", None)
    assert gp_config.config_path() == os.path.join(ROOT, "config.json")
    assert gp_logging.repo_log_dir() == os.path.join(ROOT, "logfile")
    assert gp_channel_plan.recordings_root(cfg={}) == os.path.join(ROOT, "recordings")
    assert gp_channel_plan.recordings_root(cfg={"recordings_dir": "rec"}) == os.path.join(ROOT, "rec")
    assert level_cal.default_sessions_root() == os.path.join(ROOT, "recordings_level_cal")
    assert process_recording._CLIENT_DIR == ROOT
    assert level_cal_app._CLIENT_DIR == ROOT


@pytest.mark.parametrize(
    "script",
    [
        "guardpolice_client.py",
        "lib/process_recording.py",
        "lib/level_cal_app.py",
        "lib/rx_monitor.py",
        "wip/aoa_calibrate.py",
        "wip/aoa_offline_check.py",
    ],
)
def test_scripts_start_from_any_folder(script, tmp_path):
    env = {k: v for k, v in os.environ.items() if k != "PYTHONPATH"}
    r = subprocess.run(
        [sys.executable, os.path.join(ROOT, script), "--help"],
        cwd=tmp_path, env=env, capture_output=True, text=True, timeout=60,
    )
    assert r.returncode == 0, r.stderr
