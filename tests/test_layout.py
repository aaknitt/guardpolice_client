# SPDX-License-Identifier: GPL-3.0
"""One module knows where the client folder and config file are; everything else is told."""

from __future__ import annotations

import glob
import json
import os
import re
import subprocess
import sys

import pytest

import gp_channel_plan
import gp_config
import gp_logging
import level_cal

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

#: Modules that may use ``__file__``, and why.
FILE_USERS = {
    "lib/gp_config.py",  # defines CLIENT_DIR
    "guardpolice_client.py",  # makes lib/ importable
    "wip/aoa_calibrate.py",  # makes lib/ importable
    "lib/config_editor.py",  # config_schema.json beside it
    "lib/level_cal_app.py",  # level_cal.html beside it
    "lib/rx_monitor.py",  # rx_monitor_page.html beside it
}
#: Programs, plus the receiver's one deliberate re-read (process_max_concurrent).
CONFIG_READERS = {
    "guardpolice_client.py",
    "receivers/pluto.py",
    "lib/gp_config.py",
    "lib/process_recording.py",
    "lib/get_ch_bw_from_wav.py",
    "lib/demod_am_from_wav.py",
    "lib/level_cal_app.py",
    "lib/rtlsdr_check.py",
    "lib/rx_monitor.py",
}


def _sources():
    for pattern in ("*.py", "lib/*.py", "receivers/*.py", "wip/*.py"):
        for path in glob.glob(os.path.join(ROOT, pattern)):
            with open(path, encoding="utf-8") as f:
                yield os.path.relpath(path, ROOT).replace(os.sep, "/"), f.read()


def test_only_known_modules_locate_files_or_read_the_config():
    src = dict(_sources())
    assert {name for name, text in src.items() if "__file__" in text} == FILE_USERS
    assert {name for name, text in src.items() if re.search(r"\bload_config\(", text)} == CONFIG_READERS


def test_default_paths_are_in_the_client_folder(monkeypatch):
    monkeypatch.delenv("GUARDPOLICE_CONFIG", raising=False)
    monkeypatch.delenv("GUARDPOLICE_LOG_REL_DIR", raising=False)
    monkeypatch.setattr(gp_config, "_OVERRIDE", None)
    assert gp_config.CLIENT_DIR == ROOT
    assert gp_config.config_path() == os.path.join(ROOT, "config.json")
    assert gp_logging.repo_log_dir() == os.path.join(ROOT, "logfile")
    assert gp_channel_plan.recordings_root({}) == os.path.join(ROOT, "recordings")
    assert gp_channel_plan.recordings_root({"recordings_dir": "rec"}) == os.path.join(ROOT, "rec")
    assert level_cal.default_sessions_root() == os.path.join(ROOT, "recordings_level_cal")


def test_absolute_recordings_dir_is_used_as_is(tmp_path):
    assert gp_channel_plan.recordings_root({"recordings_dir": str(tmp_path)}) == str(tmp_path)


def _run(script, *args, cwd):
    env = {k: v for k, v in os.environ.items() if k not in ("PYTHONPATH", "GUARDPOLICE_CONFIG")}
    env["GUARDPOLICE_LOG_REL_DIR"] = str(cwd / "log")
    return subprocess.run(
        [sys.executable, os.path.join(ROOT, script), *args],
        cwd=cwd, env=env, capture_output=True, text=True, timeout=60,
    )


@pytest.mark.parametrize(
    "script",
    [
        "guardpolice_client.py",
        "lib/process_recording.py",
        "lib/get_ch_bw_from_wav.py",
        "lib/demod_am_from_wav.py",
        "lib/fm_level_calibrate.py",
        "lib/level_cal_app.py",
        "lib/compare_receivers.py",
        "lib/rtlsdr_check.py",
        "lib/rx_monitor.py",
        "wip/aoa_calibrate.py",
        "wip/aoa_offline_check.py",
    ],
)
def test_scripts_start_from_any_folder(script, tmp_path):
    r = _run(script, "--help", cwd=tmp_path)
    assert r.returncode == 0, r.stderr


def test_process_recording_uses_the_given_config(tmp_path):
    """End to end: settings from ``--config`` reach the channelizer, the demod and the output folder."""
    import numpy as np
    import soundfile as sf

    fs = 1_536_000
    t = np.arange(fs) / fs
    iq = 0.3 * (1 + 0.5 * np.sin(2 * np.pi * 600 * t)) * np.exp(2j * np.pi * 300e3 * t)
    wav = tmp_path / "1700000000_1700000000.wav"
    sf.write(wav, np.column_stack((iq.real, iq.imag)), fs, subtype="PCM_16")
    (tmp_path / "1700000000_1700000000_rx.json").write_text(json.dumps({
        "rx_lo_hz": 121.2e6, "channel_freq_hz": 121.5e6, "pps_pulse_present": False,
        "trim_trailing_pps_second": False, "iq_start_unix_exact": 1700000000.25,
    }))

    def process(name, demod):
        cfg = {"freqs_mhz": [121.5], "recordings_dir": str(tmp_path / name), "channel_out_rate_hz": 48000,
               "channelizer": "polyphase", "upload": {"enabled": False}, "demod": demod}
        path = tmp_path / f"{name}.json"
        path.write_text(json.dumps(cfg))
        r = _run("lib/process_recording.py", "-f", str(wav), "--config", str(path), cwd=tmp_path)
        assert r.returncode == 0, r.stderr
        out = tmp_path / name / "121500000"
        assert sf.info(out / "1700000000_channel.wav").samplerate == 48000
        return sf.read(out / "1700000000_audio.wav")[0]

    slow, aggressive = process("a", {"envelope_mode": "slow"}), process("b", {"envelope_mode": "aggressive"})
    assert not np.allclose(slow, aggressive)


def test_capture_job_gets_the_config_and_live_concurrency(tmp_path, monkeypatch):
    """A capture goes where the running config says; process_max_concurrent follows later edits."""
    import types

    from receivers import pluto

    path = tmp_path / "node.json"
    cfg = {"recordings_dir": str(tmp_path / "rec"), "process_max_concurrent": 1}
    path.write_text(json.dumps({**cfg, "process_max_concurrent": 3}))
    jobs = []
    queue = types.ModuleType("process_queue")  # the real one needs fcntl (not on Windows)
    queue.max_concurrent_from_cfg = lambda c: c["process_max_concurrent"]
    queue.spawn_process_recording = lambda cmd, **kw: jobs.append((cmd, kw))
    monkeypatch.setitem(sys.modules, "process_queue", queue)

    state = pluto.StreamTrap(preroll=pluto.deque())
    state.sample_rate = 100_000
    args = pluto.argparse.Namespace(sample_rate=100_000, hang=0.5, no_process=False)

    def capture():
        state.active_iq = bytearray(400_000)
        state.open_unix_s = 1_700_000_000
        return pluto.close_recording(
            state, cfg=cfg, cfg_path=str(path), args=args, rx_lo_hz=121.1e6, channel_hz=121.5e6,
            snr_thresh=12.0, trim_hang_tail=False, sync=True,
        )

    wav = capture()
    assert os.path.dirname(wav) == str(tmp_path / "rec" / "captures")
    cmd, kw = jobs[0]
    assert os.path.isfile(cmd[1]) and cmd[-2:] == ["--config", str(path)]
    assert kw["env"]["GUARDPOLICE_CONFIG"] == str(path)
    assert kw["max_concurrent"] == 3

    path.write_text("{ half saved")
    capture()
    assert jobs[1][1]["max_concurrent"] == 1


def test_upload_uses_the_config_it_is_given(tmp_path, monkeypatch):
    import guardpolice_upload as gu

    wav, audio = tmp_path / "x_channel.wav", tmp_path / "x_audio.wav"
    wav.touch()
    audio.touch()
    posted = []
    monkeypatch.setattr(gu, "post_capture", lambda **kw: posted.append(kw))
    monkeypatch.setattr(gu, "_nmea_position_from_rx_sidecar", lambda _p: (1.0, 2.0, 3.0))

    def upload(enabled):
        cfg = {"upload": {"enabled": enabled, "base_url": "https://example.invalid", "bearer_token": "k"}}
        return cfg, gu.maybe_upload_after_processing(
            cfg=cfg, channel_iq_wav=str(wav), audio_wav=str(audio), file_start_time=1.0,
            recording_wav_path=str(tmp_path / "x.wav"),
        )

    assert upload(False)[1] is None and posted == []
    cfg, ok = upload(True)
    assert ok is True and posted[0]["cfg"] is cfg
