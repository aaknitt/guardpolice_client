# SPDX-License-Identifier: GPL-3.0
import json
import math

import numpy as np
import pytest

import fm_level_calibrate as fmc


def test_measure_fm_power_parseval_and_noise_subtraction():
    fs = 2_048_000.0
    n = 262_144
    t = np.arange(n) / fs
    mix = 400_000.0
    # Complex tone at -20 dBFS (amplitude 0.1 of ADC full scale) + low white noise
    amp = 0.1
    rng = np.random.default_rng(42)
    noise = (rng.standard_normal(n) + 1j * rng.standard_normal(n)) * 1e-4
    x = (amp * np.exp(2j * np.pi * mix * t) + noise).astype(np.complex64)
    res = fmc.measure_fm_power(x, fs=fs, mix_hz=mix)
    assert res["status"] == "ok"
    assert res["clipped"] == 0
    assert abs(res["channel_dbfs"] - (-20.0)) < 0.2
    assert res["snr_db"] > 40.0


def test_select_fm_stations_filters_da_and_horizontal():
    node = (43.0, -88.0, 200.0)
    rows = [
        # Circularly polarized ND — keep, use erp_v_kw
        {"call": "WOK1", "freq_hz": 95.5e6, "service": "FM", "da": "ND", "status": "LIC",
         "erp_h_kw": 50.0, "erp_v_kw": 50.0, "haat_m": 150.0, "facility_id": "1",
         "lat": 43.2, "lon": -88.0, "rcamsl_m": 400.0},
        # Directional — skip
        {"call": "WDA1", "freq_hz": 97.3e6, "service": "FM", "da": "DA", "status": "LIC",
         "erp_h_kw": 50.0, "erp_v_kw": 50.0, "haat_m": 150.0, "facility_id": "2",
         "lat": 43.2, "lon": -88.1, "rcamsl_m": 400.0},
        # Horizontal only — skip
        {"call": "WHOR", "freq_hz": 99.1e6, "service": "FM", "da": "ND", "status": "LIC",
         "erp_h_kw": 50.0, "erp_v_kw": None, "haat_m": 150.0, "facility_id": "3",
         "lat": 43.2, "lon": -87.9, "rcamsl_m": 400.0},
    ]
    picked, skipped = fmc.select_fm_stations(rows, node)
    assert [s.name for s in picked] == ["WOK1"]
    assert picked[0].erp_v_kw == 50.0
    assert picked[0].polarization == "circular"
    assert len(skipped) == 2


def test_fit_and_range_guess_roundtrip():
    node = (43.0, -88.0, 200.0)
    true_c = -15.0
    obs = []
    for idx, (lat, lon, f_mhz, erp_v) in enumerate([
        (43.20, -88.00, 91.5, 50.0),
        (42.80, -88.05, 95.7, 25.0),
        (43.02, -87.75, 101.3, 100.0),
        (43.05, -88.30, 106.1, 10.0),
        # Outlier station (20 dB shadowed)
        (43.15, -88.25, 103.7, 50.0),
    ]):
        d_km, brg = fmc.distance_bearing(node[0], node[1], lat, lon)
        st = fmc.FmStation(
            name=f"WST{idx}", freq_hz=f_mhz * 1e6, lat=lat, lon=lon, alt_m=400.0,
            erp_v_kw=erp_v, erp_h_kw=erp_v, haat_m=150.0,
            distance_km=d_km, bearing_deg=brg, polarization="circular",
        )
        _, _, pred_dbm = fmc.predicted_iso_rx_dbm(node, st)
        gain = 10.0
        offset = -20.0 if idx == 4 else 0.0
        meas_dbfs = true_c + pred_dbm + gain + offset
        obs.append({
            "station": st.__dict__,
            "gain_db": gain,
            "measurement": {"status": "ok", "channel_dbfs": meas_dbfs, "snr_db": 35.0, "peak_dbfs": -10.0, "clipped": 0},
        })
    res = fmc.fit_fm_calibration(obs, node, aircraft_erp_w=10.0, aircraft_sigma_db=8.0)
    assert res["ok"] is True
    assert res["n_stations"] == 3
    assert res["n_dropped"] == 2
    assert "WST4" in [r["name"] for r in res["dropped"]]
    assert abs(res["site_constant_db"] - true_c) < 0.05

    block = fmc.config_block(res)
    # Simulate a 10 W aircraft at 20 km on 121.5 MHz with 40 dB RX gain
    d_true_km = 20.0
    eirp_dbm = 30.0 + 10.0 * math.log10(10.0) + fmc.DIPOLE_GAIN_DBI
    pred_ac_dbm = eirp_dbm - fmc.fspl_db(121.5e6, d_true_km)
    rms_dbfs = true_c + pred_ac_dbm + 40.0
    guess = fmc.range_guess_from_fm_cal(block, rms_dbfs=rms_dbfs, gain_db=40.0, freq_mhz=121.5)
    assert guess is not None
    assert guess["range_guess_source"] == "fm_broadcast"
    assert abs(guess["range_guess_m"] / 1000.0 - d_true_km) < 0.1
    assert guess["range_guess_lo_nm"] < guess["range_guess_nm"] < guess["range_guess_hi_nm"]


def test_fit_uses_least_obstructed_stations():
    node = (43.0, -88.0, 200.0)
    obs = []
    # Three clear paths (one reads 12 dB hot) and four obstructed ones: a plain median would be -40.
    for i, c in enumerate([-18.0, -30.0, -31.0, -40.0, -45.0, -50.0, -55.0]):
        st = fmc.FmStation(
            name=f"W{i}", freq_hz=95e6, lat=43.2, lon=-88.0, alt_m=400.0, erp_v_kw=10.0, erp_h_kw=10.0,
            haat_m=150.0, distance_km=22.2, bearing_deg=0.0, polarization="circular",
        )
        level = c + fmc.predicted_iso_rx_dbm(node, st)[2] + 10.0
        obs.append({"station": st.__dict__, "gain_db": 10.0,
                    "measurement": {"status": "ok", "channel_dbfs": level, "snr_db": 30.0, "peak_dbfs": -10.0}})
    res = fmc.fit_fm_calibration(obs, node)
    assert abs(res["site_constant_db"] - (-30.0)) < 0.01
    assert [r["name"] for r in res["kept"]] == ["W0", "W1", "W2"]
    assert res["fm_sigma_db"] > 6.0 and res["warnings"]


def test_terrain_correction_uses_the_strongest_stations():
    node = (43.0, -88.0, 200.0)
    obs, excess = [], {"A": 2.0, "B": 15.0, "C": 12.0, "D": 30.0}
    for name, c in [("A", -27.0), ("B", -40.0), ("C", -37.5), ("D", -60.0)]:
        st = fmc.FmStation(
            name=name, freq_hz=95e6, lat=43.2, lon=-88.0, alt_m=400.0, erp_v_kw=10.0, erp_h_kw=10.0,
            haat_m=150.0, distance_km=22.2, bearing_deg=0.0, polarization="circular",
        )
        level = c + fmc.predicted_iso_rx_dbm(node, st)[2] + 10.0
        obs.append({"station": st.__dict__, "gain_db": 10.0,
                    "measurement": {"status": "ok", "channel_dbfs": level, "snr_db": 30.0, "peak_dbfs": -10.0}})
    res = fmc.fit_fm_calibration(obs, node, terrain_db=lambda st: excess[st.name])
    assert {r["name"] for r in res["kept"]} == {"A", "B", "C"}
    assert abs(res["site_constant_db"] - (-25.0)) < 0.01
    assert fmc.config_block(res)["terrain_model"] == "longley_rice"
    assert "FIT FAILED" not in fmc.format_solution(res)


def test_longley_rice_ridge_costs_more_than_flat_ground():
    pytest.importorskip("itmlogic")
    flat = [250.0] * fmc.PROFILE_POINTS
    ridge = list(flat)
    for i in range(95, 106):
        ridge[i] = 450.0
    args = (30.0, 98e6, 150.0, 10.0)
    a, b = fmc.longley_rice_excess_db(flat, *args), fmc.longley_rice_excess_db(ridge, *args)
    assert -3.0 < a < 25.0
    assert b > a + 5.0


def test_terrain_profile_is_cached_and_reports_failures(tmp_path):
    cache = str(tmp_path / "c" / "terrain.json")
    calls = []

    def fetch(pts):
        calls.append(len(pts))
        return [100.0] * len(pts)

    path = ((43.2, -88.0), (43.0, -88.0))
    z = fmc.terrain_profile(*path, cache, fetch=fetch)
    assert len(z) == fmc.PROFILE_POINTS and calls == [100, 100]
    assert fmc.terrain_profile(*path, cache, fetch=fetch) == z and len(calls) == 2

    def down(_pts):
        raise OSError("offline")

    with pytest.raises(ValueError, match="terrain lookup failed"):
        fmc.terrain_profile((43.3, -88.0), path[1], cache, fetch=down)


def test_upload_uses_the_fm_calibration():
    import guardpolice_upload as gu

    cfg = {"level_calibration": {"source": "fm_broadcast", "site_constant_db": -25.0, "total_sigma_db": 8.5}}
    level = {"channel_rms_dbfs": -40.0, "rx_gain_db": 40.0}
    guess = gu._range_guess_for_upload(cfg, level, 121_500_000)
    assert guess["range_guess_source"] == "fm_broadcast"
    assert guess["range_guess_lo_nm"] < guess["range_guess_nm"] < guess["range_guess_hi_nm"]
    assert gu._range_guess_for_upload(cfg, {**level, "channel_clipped": True}, 121_500_000) is None


def test_write_config_keeps_other_settings(tmp_path):
    path = tmp_path / "config.json"
    path.write_text(json.dumps({"node_id": "x", "level_calibration": {"old": 1}}))
    backup = fmc.write_config(str(path), {"source": "fm_broadcast"})
    assert json.loads(path.read_text()) == {"node_id": "x", "level_calibration": {"source": "fm_broadcast"}}
    assert json.loads(open(backup).read())["level_calibration"] == {"old": 1}


def test_gps_altitude_noise_does_not_change_the_terrain_loss(monkeypatch):
    pytest.importorskip("itmlogic")
    monkeypatch.setattr(fmc, "terrain_profile", lambda *_a, **_k: [270.0 + i % 7 for i in range(fmc.PROFILE_POINTS)])
    st = fmc.FmStation(
        name="A", freq_hz=95e6, lat=43.2, lon=-88.0, alt_m=400.0, erp_v_kw=10.0, erp_h_kw=10.0,
        haat_m=150.0, distance_km=22.2, bearing_deg=0.0, polarization="circular",
    )
    low, high = (fmc.terrain_excess_db((43.0, -88.0, alt), st) for alt in (265.0, 295.0))
    assert low == high
    assert fmc.terrain_excess_db((43.0, -88.0, 280.0), st, antenna_height_m=15.0) < low


def test_range_guess_stops_at_the_maximum_range():
    cal = {"source": "fm_broadcast", "site_constant_db": -25.0, "total_sigma_db": 8.5}

    def guess(rms):
        return fmc.range_guess_from_fm_cal(cal, rms_dbfs=rms, gain_db=50.0, freq_mhz=121.5)

    near, far = guess(-30.0), guess(-50.0)
    assert near["range_guess_hi_nm"] < fmc.MAX_RANGE_NM
    assert far["range_guess_nm"] < far["range_guess_hi_nm"] == fmc.MAX_RANGE_NM
    assert guess(-65.0) is None
