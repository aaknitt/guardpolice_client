# SPDX-License-Identifier: GPL-3.0
"""Ground-transmitter AOA calibration (aoa_calibrate.py) on synthetic data."""

from __future__ import annotations

import json
import math
from types import SimpleNamespace

import numpy as np
import pytest

import aoa_calibrate as cal
from aoa_offline_check import predicted_phase_deg
from gp_config import interferometer_section

NODE = (43.0, -88.0, 250.0)
IFM = {"spacing_m": 0.9, "baseline_azimuth_deg": 135.0, "baseline_tilt_deg": 0.0}
BAND = (118e6, 137e6)


def _tx_ring(freqs_mhz, bearings_deg, dist_km=40.0):
    out = []
    for i, (f, b) in enumerate(zip(freqs_mhz, bearings_deg)):
        dlat = dist_km / 111.0 * math.cos(math.radians(b))
        dlon = dist_km / (111.0 * math.cos(math.radians(NODE[0]))) * math.sin(math.radians(b))
        out.append(cal.Transmitter(f"T{i}", f * 1e6, NODE[0] + dlat, NODE[1] + dlon, 300.0))
    return out


def _observe(txs, *, sign, offset, delay_s=0.0, ref_hz=None, az=IFM["baseline_azimuth_deg"], noise_deg=0.0, seed=1):
    rng = np.random.default_rng(seed)
    ifm = {**IFM, "baseline_azimuth_deg": az}
    ref = ref_hz if ref_hz is not None else float(np.mean([t.freq_hz for t in txs]))
    obs = []
    for t in txs:
        geo = math.radians(predicted_phase_deg(NODE, t.position(NODE), ifm, t.freq_hz)[0])
        ph = sign * geo + offset + 2 * math.pi * delay_s * (t.freq_hz - ref) + math.radians(noise_deg) * rng.standard_normal()
        obs.append(cal.Observation(t, float(cal._wrap(ph)), math.radians(max(noise_deg, 1.0))))
    return obs


def _ang_err(a, b):
    return abs(float(cal._wrap(a - b)))


def test_fit_recovers_sign_and_offset_two_sites() -> None:
    txs = _tx_ring([162.40, 162.55], [20.0, 200.0])
    for sign in (1, -1):
        res = cal.fit_calibration(_observe(txs, sign=sign, offset=1.1), NODE, IFM, band_hz=BAND)
        assert res["phase_sign"] == sign
        assert res["sign_status"] == "verified"
        assert _ang_err(res["phase_offset_rad"], 1.1) < 1e-6
        assert not res["fit_slope"] and res["phase_slope_rad_per_hz"] == 0.0


def test_single_site_assumes_sign_and_includes_extrapolation() -> None:
    txs = _tx_ring([162.475], [60.0])
    res = cal.fit_calibration(_observe(txs, sign=1, offset=-0.7), NODE, IFM, band_hz=BAND)
    assert res["phase_sign"] == 1 and res["sign_status"] == "assumed"
    assert _ang_err(res["phase_offset_rad"], -0.7) < 1e-6
    parts = res["sigma_parts_deg"]
    # 10 cm at vf 0.66 carried 44.475 MHz down to 118 MHz.
    assert parts["band_extrapolation"] == pytest.approx(360 * 0.1 / (0.66 * cal.C_M_S) * 44.475e6, rel=1e-3)
    assert parts["geometry"] > 0.0  # no spare dof: azimuth uncertainty is charged
    assert any("phase_sign assumed" in w for w in res["warnings"])


def test_fit_recovers_slope_and_azimuth() -> None:
    txs = _tx_ring([118.5, 125.0, 131.0, 136.5, 162.4], [10.0, 80.0, 170.0, 240.0, 310.0])
    obs = _observe(txs, sign=-1, offset=0.3, delay_s=0.8e-9, ref_hz=None, az=138.0, noise_deg=0.5)
    res = cal.fit_calibration(obs, NODE, IFM, band_hz=BAND, fit_azimuth=True)
    # Reversed antennas at 138° are the same array as normal order at 318°: the azimuth carries the order.
    assert res["phase_sign"] == 1 and res["sign_status"] == "from_azimuth"
    assert res["fit_slope"]
    assert res["delay_s"] == pytest.approx(0.8e-9, abs=0.05e-9)
    assert res["baseline_azimuth_deg"] == pytest.approx(318.0, abs=0.5)
    assert not res["azimuth_ambiguous"]
    assert any("other way round" in w for w in res["warnings"])
    block = cal.config_block(res)
    assert block["baseline_azimuth_deg"] == pytest.approx(318.0, abs=0.5)
    assert block["calibration_source"] == "ground_tx:5"
    res_fwd = cal.fit_calibration(
        _observe(txs, sign=1, offset=0.3, delay_s=0.8e-9, az=138.0, noise_deg=0.5), NODE, IFM, band_hz=BAND, fit_azimuth=True
    )
    assert res_fwd["baseline_azimuth_deg"] == pytest.approx(138.0, abs=0.5)
    assert not any("other way round" in w for w in res_fwd["warnings"])


def test_fm_band_calibration_fits_azimuth_without_a_compass() -> None:
    """Ten FM stations around the compass: azimuth, order and cable delay all come from the fit."""
    bearings = [5.0, 40.0, 75.0, 115.0, 150.0, 190.0, 225.0, 260.0, 300.0, 335.0]
    freqs = [88.5, 90.7, 92.5, 94.5, 96.5, 98.3, 100.7, 102.9, 104.7, 107.7]
    txs = _tx_ring(freqs, bearings)
    obs = _observe(txs, sign=1, offset=-1.2, delay_s=0.5e-9, az=101.0, noise_deg=2.0)
    res = cal.fit_calibration(obs, NODE, {**IFM, "baseline_azimuth_deg": 90.0}, band_hz=BAND, fit_azimuth=True)
    assert res["baseline_azimuth_deg"] == pytest.approx(101.0, abs=1.5)
    assert res["delay_s"] == pytest.approx(0.5e-9, abs=0.1e-9)
    assert not res["azimuth_ambiguous"] and res["sign_status"] == "from_azimuth"


def test_multipath_station_is_left_out() -> None:
    """A clean-looking but biased station (house reflection) must not drag the fit."""
    bearings = [5.0, 40.0, 75.0, 115.0, 150.0, 190.0, 225.0, 260.0, 300.0, 335.0]
    freqs = [88.5, 90.7, 92.5, 94.5, 96.5, 98.3, 100.7, 102.9, 104.7, 107.7]
    txs = _tx_ring(freqs, bearings)
    ifm = {**IFM, "baseline_azimuth_deg": 90.0}
    obs = _observe(txs, sign=1, offset=-1.2, delay_s=0.5e-9, az=101.0, noise_deg=2.0)
    for i in (5, 6):  # behind the house
        obs[i].phase_rad = float(cal._wrap(obs[i].phase_rad + math.radians(40.0)))
    res = cal.fit_calibration(obs, NODE, ifm, band_hz=BAND, fit_azimuth=True)
    assert {d["name"] for d in res["dropped"]} == {"T5", "T6"}
    assert any("left out 2" in w for w in res["warnings"])
    assert res["baseline_azimuth_deg"] == pytest.approx(101.0, abs=1.5)
    assert res["delay_s"] == pytest.approx(0.5e-9, abs=0.1e-9)
    assert "left out" in cal.format_solution(res, cal.config_block(res))
    clean = cal.fit_calibration(
        _observe(txs, sign=1, offset=-1.2, delay_s=0.5e-9, az=101.0, noise_deg=2.0), NODE, ifm, band_hz=BAND, fit_azimuth=True
    )
    assert clean["dropped"] == []


def test_a_tight_core_survives_a_bad_site() -> None:
    """Five of eleven stations wrecked (deck next to a house): the clean six still fit, flagged core_only."""
    bearings = [5.0, 35.0, 70.0, 100.0, 135.0, 165.0, 200.0, 230.0, 265.0, 300.0, 330.0]
    freqs = [88.5, 90.7, 92.5, 94.1, 96.5, 98.3, 100.7, 102.9, 104.7, 106.1, 107.7]
    txs = _tx_ring(freqs, bearings)
    obs = _observe(txs, sign=1, offset=0.4, az=101.0, noise_deg=1.0)
    for i, bias in zip((1, 3, 6, 8, 10), (70.0, -120.0, 95.0, 150.0, -60.0)):
        obs[i].phase_rad = float(cal._wrap(obs[i].phase_rad + math.radians(bias)))
    ifm = {**IFM, "baseline_azimuth_deg": 90.0}
    res = cal.fit_calibration(obs, NODE, ifm, band_hz=BAND, fit_azimuth=True, fit_slope=False)
    assert {d["name"] for d in res["dropped"]} == {"T1", "T3", "T6", "T8", "T10"}
    assert res["core_only"]
    assert res["baseline_azimuth_deg"] == pytest.approx(101.0, abs=2.0)
    assert any("rests on 6 of 11" in w for w in res["warnings"])


def test_unmatched_cable_delay_is_flagged() -> None:
    txs = _tx_ring([118.5, 125.0, 131.0, 136.5, 162.4], [10.0, 80.0, 170.0, 240.0, 310.0])
    obs = _observe(txs, sign=1, offset=0.3, delay_s=12e-9, noise_deg=0.5)
    res = cal.fit_calibration(obs, NODE, IFM, band_hz=BAND)
    assert res["delay_s"] == pytest.approx(12e-9, abs=0.1e-9)
    assert any("absorbing errors" in w for w in res["warnings"])
    small = cal.fit_calibration(_observe(txs, sign=1, offset=0.3, delay_s=0.5e-9, noise_deg=0.5), NODE, IFM, band_hz=BAND)
    assert not any("absorbing errors" in w for w in small["warnings"])


def test_station_selection() -> None:
    names = ["WTKM-FM", "WHAD", "WHQG", "UES-AWOS-3"]
    assert cal.select_stations(names, "whad,wtkm", None, key=str) == ["WTKM-FM", "WHAD"]
    assert cal.select_stations(names, None, "UES-AWOS-3", key=str) == ["WTKM-FM", "WHAD", "WHQG"]
    with pytest.raises(ValueError):
        cal.select_stations(names, "WXYZ", None, key=str)
    assert cal.select_stations(names, "WXYZ,WHAD", None, key=str, strict=False) == ["WHAD"]
    args = SimpleNamespace(tx=["A,162.4,43,-88", "B,162.55,43.1,-88"], tx_file=None, discover=False, only="B", exclude=None)
    assert [t.name for t in cal.gather_transmitters(args)] == ["B"]


def test_unexplained_phases_trust_nothing() -> None:
    """Phases geometry cannot produce (mismatched inputs): no azimuth/order claims, no config."""
    bearings = [8.0, 127.0, 173.0, 261.0, 272.0, 358.0, 16.0, 106.0]
    freqs = [104.9, 99.1, 90.7, 94.1, 93.1, 97.7, 92.5, 102.9]
    phases = [140.2, 1.1, -57.1, -100.5, -68.5, 24.4, -154.6, -67.4]
    imbalance = [25.6, 12.4, 14.4, 14.6, 13.2, 7.9, 4.8, 14.8]
    obs = [
        cal.Observation(t, math.radians(ph), math.radians(1.0), 2, None, imb)
        for t, ph, imb in zip(_tx_ring(freqs, bearings), phases, imbalance)
    ]
    res = cal.fit_calibration(obs, NODE, {**IFM, "spacing_m": 0.94, "baseline_azimuth_deg": 152.5}, band_hz=BAND, fit_azimuth=True)
    assert not res["fit_ok"]
    assert "does not explain" in res["warnings"][0]
    assert not any("other way round" in w or "azimuth ambiguous" in w for w in res["warnings"])
    assert any("7/8 stations" in w for w in res["warnings"])


def test_calibration_round_trips_through_server_model() -> None:
    """s·wrap(raw − off − slope·(f − ref)) must give back the geometric phase at an airband frequency."""
    txs = _tx_ring([118.5, 127.0, 136.0, 162.4], [30.0, 120.0, 200.0, 300.0])
    obs = _observe(txs, sign=-1, offset=2.0, delay_s=-1.5e-9)
    res = cal.fit_calibration(obs, NODE, IFM, band_hz=BAND)
    probe = _tx_ring([125.0], [75.0])[0]
    geo = math.radians(predicted_phase_deg(NODE, probe.position(NODE), IFM, probe.freq_hz)[0])
    ref = float(np.mean([t.freq_hz for t in txs]))
    raw = -geo + 2.0 + 2 * math.pi * -1.5e-9 * (probe.freq_hz - ref)
    s, off = res["phase_sign"], res["phase_offset_rad"]
    corrected = s * cal._wrap(raw - off - res["phase_slope_rad_per_hz"] * (probe.freq_hz - res["phase_ref_freq_hz"]))
    assert _ang_err(corrected, geo) < math.radians(0.5)


def test_sign_ambiguous_when_sites_look_alike() -> None:
    # Same bearing: s=+1 and s=-1 fit equally well.
    txs = _tx_ring([162.40, 162.425], [45.0, 45.5])
    res = cal.fit_calibration(_observe(txs, sign=1, offset=0.2), NODE, IFM, band_hz=BAND)
    assert res["sign_status"] == "ambiguous"


def test_plan_window_and_spacing_guidance() -> None:
    txs = _tx_ring([162.55], [90.0])
    rep = cal.plan_report(IFM, NODE, txs, band_hz=BAND, cable_mismatch_m=0.1, velocity_factor=0.66, max_err_deg=5.0)
    assert rep["unambiguous_max_hz"] == pytest.approx(cal.C_M_S / 1.8)
    assert rep["unambiguous_ok"]
    lo, hi = rep["window_hz"]
    w = 5.0 / (360.0 * 0.1 / (0.66 * cal.C_M_S))
    assert lo == pytest.approx(137e6 - w) and hi == pytest.approx(118e6 + w)
    assert not rep["transmitters"][0]["in_window"]
    assert rep["noaa_match_m"] < 0.1
    assert rep["transmitters"][0]["bearing_deg"] == pytest.approx(90.0, abs=0.5)
    text = cal.format_plan(rep, max_err_deg=5.0, cable_mismatch_m=0.1, velocity_factor=0.66)
    assert "NOAA weather" in text and "outside window" in text

    wide = cal.plan_report({**IFM, "spacing_m": 1.5}, None, [], band_hz=BAND, cable_mismatch_m=0.1,
                           velocity_factor=0.66, max_err_deg=5.0)
    assert not wide["unambiguous_ok"]
    assert wide["max_spacing_for_band_m"] == pytest.approx(cal.C_M_S / (2 * 137e6))


def _block(seq, sample0, x1, x2, center):
    def ci16(x):
        iq = np.empty(2 * len(x), dtype="<i2")
        iq[0::2] = np.round(x.real * 8000).astype("<i2")
        iq[1::2] = np.round(x.imag * 8000).astype("<i2")
        return iq.tobytes()

    return SimpleNamespace(
        seq=seq, epoch=1, sample0=sample0, nsamples=len(x1), center_freq_hz=center,
        iq=ci16(x1), iq_rx2=ci16(x2),
    )


def test_measure_stream_recovers_phase_and_restarts_on_gap() -> None:
    fs, lo, tx_f = 1_024_000.0, 162_000_000.0, 162_400_000.0
    blk_n = 102_400
    rng = np.random.default_rng(3)
    blocks = [_block(0, 0, np.zeros(blk_n, complex), np.zeros(blk_n, complex), 150e6)]  # stale tune
    phase = 0.9
    s0 = 0
    for i in range(30):
        n = np.arange(s0, s0 + blk_n)
        x1 = 0.5 * np.exp(2j * np.pi * (tx_f - lo) * n / fs + 0.3j * np.sin(2 * np.pi * 900 * n / fs))
        x1 = x1 + 0.02 * (rng.standard_normal(blk_n) + 1j * rng.standard_normal(blk_n))
        x2 = 0.4 * x1 * np.exp(1j * phase) + 0.02 * (rng.standard_normal(blk_n) + 1j * rng.standard_normal(blk_n))
        if i == 12:
            s0 += blk_n  # dropped block
            continue
        blocks.append(_block(i + 1, s0, x1, x2, lo))
        s0 += blk_n
    res = cal.measure_stream(iter(blocks), fs=fs, tx_freq_hz=tx_f, lo_hz=lo, window_s=0.5, n_windows=3, settle_s=0.1)
    assert len(res["windows"]) == 3
    assert res["gaps"] == 1
    summ = cal.summarize_windows(res["windows"], min_coherence=0.8)
    assert summ["status"] == "ok"
    assert summ["phase_rad"] == pytest.approx(phase, abs=0.02)
    assert summ["imbalance_db"] == pytest.approx(20 * math.log10(0.4), abs=0.3)
    assert summ["snr_db"] > 25.0
    assert "peak_dbfs" in summ


def _band_noise(rng, n, fs, center_hz, half_bw_hz):
    """Complex Gaussian noise confined to center ± half_bw (FFT mask)."""
    z = rng.standard_normal(n) + 1j * rng.standard_normal(n)
    f = np.fft.fftfreq(n, 1.0 / fs)
    z = np.fft.ifft(np.fft.fft(z) * (np.abs(f - center_hz) <= half_bw_hz))
    return z / np.sqrt(np.mean(np.abs(z) ** 2))


def _window_summary(x1, x2, fs, mix, *, need_carrier=False):
    st, *_ = cal.measure_window(x1.astype(np.complex64), x2.astype(np.complex64), fs=fs, mix_hz=mix)
    return st, cal.summarize_windows([st], min_coherence=0.8, need_carrier=need_carrier)


def test_common_background_is_not_a_station() -> None:
    """One broadband source heard by both antennas is coherent but sits at the empty-channel floor."""
    fs, mix, n = 1_024_000.0, 400e3, 512_000
    rng = np.random.default_rng(5)
    common = 0.01 * (rng.standard_normal(n) + 1j * rng.standard_normal(n))
    x1 = common + 0.001 * (rng.standard_normal(n) + 1j * rng.standard_normal(n))
    x2 = 0.7 * np.exp(1j * 2.6) * common + 0.001 * (rng.standard_normal(n) + 1j * rng.standard_normal(n))
    st, s = _window_summary(x1, x2, fs, mix)
    assert st["coherence"] > 0.95
    assert s["status"] == "noise"
    assert s["snr_db"] < 3.0
    assert s["floor_coherence"] > 0.9
    obs = [{"transmitter": {"freq_hz": 118.875e6}, "summary": s}]
    assert "nearby broadband noise source" in cal.common_background_note(obs)
    assert cal.common_background_note([{"transmitter": {"freq_hz": 98.1e6}, "summary": s}]) is None
    line = cal.format_capture_line(1, cal.Transmitter("UES", 118.875e6, 43, -88), s, min_coherence=0.8, min_snr_db=15)
    assert "rejected" in line and "common background" in line


def test_am_needs_a_carrier() -> None:
    fs, mix, n = 1_024_000.0, 400e3, 512_000
    rng = np.random.default_rng(6)
    t = np.arange(n) / fs
    voice = np.real(_band_noise(rng, n, fs, 0.0, 3e3))
    am = 0.05 * (1.0 + 0.5 * voice / np.max(np.abs(voice))) * np.exp(2j * np.pi * mix * t)
    floor = lambda: 1e-4 * (rng.standard_normal(n) + 1j * rng.standard_normal(n))  # noqa: E731
    _, ok = _window_summary(am + floor(), 0.8 * np.exp(0.4j) * am + floor(), fs, mix, need_carrier=True)
    assert ok["status"] == "ok" and ok["carrier_frac"] > 0.5
    assert ok["phase_rad"] == pytest.approx(0.4, abs=0.02)
    hiss = 0.05 * _band_noise(rng, n, fs, mix, 10e3)
    _, bad = _window_summary(hiss + floor(), 0.8 * hiss + floor(), fs, mix, need_carrier=True)
    assert bad["status"] == "no_carrier"
    _, fm = _window_summary(hiss + floor(), 0.8 * hiss + floor(), fs, mix)
    assert fm["status"] == "ok"


def test_headroom_reports_clipping() -> None:
    a = 2047 / 32768.0
    x = np.array([a + 0j, 0.5 * a + 0.2j * a, -a * 1j], dtype=np.complex64)
    peak, clipped = cal._headroom(x)
    assert peak == pytest.approx(2047, abs=0.5) and clipped == 2
    s = cal._headroom_summary([{"peak1": 2047.0, "peak2": 900.0, "clip1": 2, "clip2": 0}])
    assert s["peak_dbfs"] > -0.1 and s["clipped"] == 2
    assert cal._headroom_summary([{"peak1": 4000.0, "peak2": 10.0}]).keys() == {"peak_dbfs"}
    hot = cal.Observation(_tx_ring([162.4], [0.0])[0], 0.0, 0.01, peak_dbfs=-0.2)
    cold = cal.Observation(_tx_ring([162.55], [180.0])[0], 0.0, 0.01, peak_dbfs=-20.0)
    res = cal.fit_calibration([hot, cold], NODE, IFM, band_hz=BAND)
    assert any("T0: input within" in w for w in res["warnings"])


def test_summarize_rejects_noise() -> None:
    w = [{"coherence": 0.05, "phase_rad": 0.0, "p1": 1.0, "p2": 1.0, "r12_re": 0.0, "r12_im": 0.0}]
    assert cal.summarize_windows(w, min_coherence=0.8)["status"] == "weak"


def test_repeated_passes_flag_retune_instability() -> None:
    tx = cal.Transmitter("WX", 162.4e6, 43.3, -87.9, 300.0)
    man = {"observations": [
        {"transmitter": vars(tx) | {}, "summary": {"status": "ok", "phase_rad": 0.1, "sigma_rad": 0.01}},
        {"transmitter": vars(tx) | {}, "summary": {"status": "ok", "phase_rad": 0.1 + math.pi / 2, "sigma_rad": 0.01}},
    ]}
    obs = cal.observations_from_manifests([man])
    assert len(obs) == 1 and obs[0].n_passes == 2
    assert obs[0].sigma_rad > math.radians(30)
    res = cal.fit_calibration(obs, NODE, IFM, band_hz=BAND)
    assert any("between retunes" in w for w in res["warnings"])


def test_interferometer_section_passes_node_calibration() -> None:
    base = {"spacing_m": 0.9, "baseline_azimuth_deg": 135}
    good = interferometer_section({"interferometer": {
        **base, "phase_sign": -1, "phase_offset_rad": 1.2, "phase_slope_rad_per_hz": 1e-8,
        "phase_ref_freq_hz": 162.4e6, "phase_cal_sigma_rad": 0.08, "calibration_source": "ground_tx:3",
        "calibrated_at": "2026-12-09T00:00:00Z",
    }})
    assert good["phase_sign"] == -1 and good["phase_offset_rad"] == 1.2
    assert good["calibration_source"] == "ground_tx:3"
    bad = interferometer_section({"interferometer": {**base, "phase_offset_rad": 1.2, "phase_sign": 2}})
    assert bad["spacing_m"] == 0.9 and "phase_offset_rad" not in bad and "phase_sign" not in bad


def test_write_config_replaces_old_calibration(tmp_path) -> None:
    path = tmp_path / "config.json"
    path.write_text(json.dumps({"interferometer": {"spacing_m": 0.9, "baseline_azimuth_deg": 135,
                                                   "phase_offset_rad": 0.5, "phase_slope_rad_per_hz": 3e-9}}))
    block = {"phase_sign": 1, "phase_offset_rad": -0.25, "phase_ref_freq_hz": 162.4e6,
             "phase_cal_sigma_rad": 0.1, "calibration_source": "ground_tx:1"}
    backup = cal.write_config(str(path), block)
    new = json.loads(path.read_text())["interferometer"]
    assert new["phase_offset_rad"] == -0.25 and "phase_slope_rad_per_hz" not in new
    assert new["spacing_m"] == 0.9
    assert json.loads(open(backup).read())["interferometer"]["phase_offset_rad"] == 0.5


def test_solve_cli_writes_config(tmp_path, capsys) -> None:
    txs = _tx_ring([162.40, 162.55], [20.0, 200.0])
    obs = _observe(txs, sign=-1, offset=0.6)
    man = {
        "kind": cal.MANIFEST_KIND,
        "node": {"lat": NODE[0], "lon": NODE[1], "alt_m": NODE[2]},
        "interferometer": IFM,
        "observations": [
            {"transmitter": vars(o.tx), "summary": {"status": "ok", "phase_rad": o.phase_rad, "sigma_rad": 0.01}}
            for o in obs
        ],
    }
    mpath = tmp_path / "manifest.json"
    mpath.write_text(json.dumps(man))
    cpath = tmp_path / "config.json"
    cpath.write_text(json.dumps({"interferometer": dict(IFM)}))
    assert cal.main(["solve", "--config", str(cpath), "--write-config", str(mpath)]) == 0
    ifm = interferometer_section(json.loads(cpath.read_text()))
    assert ifm["phase_sign"] == -1
    assert _ang_err(ifm["phase_offset_rad"], 0.6) < 1e-4
    assert ifm["calibration_source"] == "ground_tx:2"
    assert "wrote" in capsys.readouterr().out


def test_parse_tx_and_file(tmp_path) -> None:
    t = cal.parse_tx("KEC60,162.550,43.07,-87.92")
    assert t.freq_hz == 162.55e6 and t.alt_m is None
    assert t.position(NODE)[2] == NODE[2]
    f = tmp_path / "tx.json"
    f.write_text(json.dumps([{"name": "A", "freq_mhz": 162.4, "lat": 43, "lon": -88, "alt_m": 400}]))
    assert cal.load_tx_file(str(f))[0].alt_m == 400.0
    with pytest.raises(ValueError):
        cal.parse_tx("bad,1")
