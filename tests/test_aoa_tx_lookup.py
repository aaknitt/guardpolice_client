# SPDX-License-Identifier: GPL-3.0
"""Calibration transmitter lookup (aoa_tx_lookup.py) on recorded FCC/FAA responses."""

from __future__ import annotations

import datetime as dt
import io
import json
import math
import zipfile

import pytest

import aoa_calibrate as cal
import aoa_tx_lookup as lk

NODE = (43.0667, -88.0, 250.0)

# Real FM Query list=4 rows (Milwaukee area), trimmed to the fields the parser reads.
FCC_TEXT = "\n".join(
    [
        "|WMWK |88.1 MHz |FM |201 |ND |H |B |- |LIC |MILWAUKEE |WI |US |0000299768 |4.6 kW |4.6 kW |280.0 |280.0 |21010 |N |43 |5 |46.2 |W |87 |54 |15.0 |LOAM MEDIA, INC. | 8.46 km | 5.26 mi | 67.11 deg |477. m|477.0 m|- |- |1057482 | m|299768 |x |y |",
        "|WHAD |90.7 MHz |FM |214 |ND |H |B |- |LIC |DELAFIELD |WI |US |BLED-20030129AIT |72. kW |72. kW |208.0 |208.0 |63091 |N |43 |1 |42.0 |W |88 |23 |32.3 |STATE OF WISCONSIN | 32.25 km | 20.04 mi |262.52 deg |487. m|487.0 m|- |- |1207851 | m|200301293 |x |y |",
        "|WGTD |91.1 MHz |FM |216 |DA |H |A |- |LIC |KENOSHA |WI |US |BLED-20080411AEC |3.2 kW |3.2 kW |62.0 |62.0 |23347 |N |42 |36 |32.1 |W |87 |50 |56.3 |GATEWAY TECHNICAL COLLEGE | 52.33 km | 32.52 mi |166.35 deg |279. m|279.0 m|- |0. |1252272 | m|200804118 |x |y |",
        "|- |91.5 MHz |FM |218 |DA | |B1 |- |NCECP |DELAFIELD |WI |US |0000167847 |14. kW |14. kW |48.0 |48.0 |768344 |N |43 |11 |23.6 |W |88 |28 |1.4 |OPTIMA | 40.40 km | 25.10 mi |290.03 deg |331. m|331.0 m|- |0. |1221965 | m|167847 |x |y |",
        "|WMBZ |92.5 MHz |FM |223 |ND | |B |- |LIC |WEST BEND |WI |US |BLH-19950601KA |17.5 kW |17.5 kW |164.0 |164.0 |71542 |N |43 |25 |45.9 |W |88 |18 |2.3 |MAGNUM | 47.12 km | 29.28 mi |328.98 deg |474. m|474.0 m|- |- |- | m|199506010 |x |y |",
        "|WHORZ |94.1 MHz |FM |231 |ND | |B |- |LIC |SOMEWHERE |WI |US |X |20. kW |- |200.0 |- |99999 |N |42 |50 |0.0 |W |88 |30 |0.0 |HORIZONTAL ONLY | 50.0 km | 31.0 mi |240.0 deg |400. m|- |- |- |- | m|1 |x |y |",
        "|WCOA |95.1 MHz |FM |236 |ND | |B |- |LIC |UNION GROVE |WI |US |X |50. kW |50. kW |117.0 |117.0 |28473 |N |42 |33 |10.1 |W |87 |53 |38.3 |A | 57.74 km | 35.88 mi |171.36 deg |326. m|326.0 m|- |- |- | m|2 |x |y |",
        "|W236ZZ |95.1 MHz |FX |236 |ND | |D |- |LIC |NEARBY |WI |US |X |0.01 kW |0.01 kW |50.0 |50.0 |77777 |N |43 |10 |0.0 |W |88 |0 |0.0 |B | 12.0 km | 7.5 mi |0.0 deg |300. m|300.0 m|- |- |- | m|3 |x |y |",
        "|WJMR-FM |98.3 MHz |FM |252 |ND |H |A |- |LIC |MENOMONEE FALLS |WI |US |X |4.9 kW |4.9 kW |111.0 |111.0 |26222 |N |43 |2 |49.0 |W |87 |58 |52.3 |L | 2.67 km | 1.66 mi |145.13 deg |330. m|330.0 m|- |- |1033712 | m|4 |x |y |",
    ]
)

FRQ_CSV = "\n".join(
    [
        '"EFF_DATE","FACILITY","FAC_NAME","FACILITY_TYPE","ARTCC_OR_FSS_ID","CPDLC","TOWER_HRS","SERVICED_FACILITY",'
        '"SERVICED_FAC_NAME","SERVICED_SITE_TYPE","LAT_DECIMAL","LONG_DECIMAL","SERVICED_CITY","SERVICED_STATE",'
        '"SERVICED_COUNTRY","TOWER_OR_COMM_CALL","PRIMARY_APPROACH_RADIO_CALL","FREQ","SECTORIZATION","FREQ_USE","REMARK"',
        '"2026/11/26","UES","","ASOS_AWOS","","","","UES","","ASOS",43.0410,-88.2370,"WAUKESHA","WI","US","","","135.325","","UES ASOS",""',
        '"2026/11/26","ETB","","ASOS_AWOS","","","","ETB","","AWOS-3",43.4220,-88.1280,"WEST BEND","WI","US","","","118.375","","ETB AWOS-3",""',
        '"2026/11/26","AAA","","ASOS_AWOS","","","","AAA","","AWOS-3",43.30,-88.40,"X","WI","US","","","119.275","","",""',
        '"2026/11/26","BBB","","ASOS_AWOS","","","","BBB","","AWOS-3",43.40,-88.50,"Y","WI","US","","","119.275","","",""',
        '"2026/11/26","MKE","GEN MITCHELL","ATCT","","","","MKE","","AIRPORT",42.947,-87.896,"MILWAUKEE","WI","US","","","126.4","","ATIS",""',
    ]
)


def test_parse_fcc_fm_fields():
    rows = lk.parse_fcc_fm(FCC_TEXT)
    wmwk = next(r for r in rows if r["call"] == "WMWK")
    assert wmwk["freq_hz"] == 88.1e6
    assert wmwk["lat"] == pytest.approx(43 + 5 / 60 + 46.2 / 3600)
    assert wmwk["lon"] == pytest.approx(-(87 + 54 / 60 + 15.0 / 3600))
    assert wmwk["rcamsl_m"] == 477.0 and wmwk["erp_v_kw"] == 4.6 and wmwk["status"] == "LIC"
    assert next(r for r in rows if r["facility_id"] == "768344")["call"] == "FAC768344"


def test_fm_candidates_filters():
    c, skipped = lk.fm_candidates(lk.parse_fcc_fm(FCC_TEXT), NODE, min_km=10.0, max_km=100.0)
    names = {x.name for x in c}
    assert {"WHAD", "WGTD", "WMBZ", "WCOA"} <= names
    assert "WMWK" not in names and "WJMR-FM" not in names  # closer than 10 km
    assert "WHORZ" not in names  # horizontal only
    assert "FAC768344" not in names  # construction permit, not on the air
    assert "W236ZZ" not in names  # translator service not selected by default
    whad = next(x for x in c if x.name == "WHAD")
    assert whad.polarization == "circular" and whad.alt_m == 487.0 and whad.pos_sigma_m == lk.FCC_POS_SIGMA_M
    d, b = lk.distance_bearing(NODE[0], NODE[1], whad.lat, whad.lon)
    assert whad.distance_km == pytest.approx(d) and 250 < b < 275
    assert any("horizontally polarized" in s for s in skipped)
    assert "directional antenna" in next(x for x in c if x.name == "WGTD").notes


def test_co_channel_translator_spoils_station():
    rows = lk.parse_fcc_fm(FCC_TEXT)
    for r in rows:
        if r["call"] == "W236ZZ":
            r["erp_h_kw"] = r["erp_v_kw"] = 20.0
    c, skipped = lk.fm_candidates(rows, NODE)
    assert "WCOA" not in {x.name for x in c}
    assert any(s.startswith("WCOA") and "co-channel" in s for s in skipped)


def test_auxiliary_site_is_neither_candidate_nor_rival():
    rows = lk.parse_fcc_fm(FCC_TEXT)
    whad = next(r for r in rows if r["call"] == "WHAD")
    rows.append({**whad, "service": "FS", "lat": whad["lat"] + 0.05, "erp_h_kw": 100.0, "erp_v_kw": 100.0})
    rows.append({**whad, "erp_h_kw": 10.0, "erp_v_kw": 10.0})  # older main record, same tower
    c, skipped = lk.fm_candidates(rows, NODE)
    [w] = [x for x in c if x.name == "WHAD"]
    assert (w.lat, w.erp_kw) == (whad["lat"], 72.0)
    assert not any(s.startswith("WHAD") for s in skipped)


def test_awos_parse_and_co_channel():
    rows = lk.parse_faa_awos(FRQ_CSV)
    assert {r["id"] for r in rows} == {"UES", "ETB", "AAA", "BBB"}  # ATIS rows are not ASOS/AWOS
    c, skipped = lk.awos_candidates(rows, NODE, max_km=60.0, pos_sigma_m=250.0)
    names = {x.name for x in c}
    assert names == {"UES-ASOS", "ETB-AWOS-3"}
    assert all(x.pos_sigma_m == 250.0 and x.alt_m is None for x in c)
    assert any("co-channel" in s for s in skipped)


def test_nasr_cycles():
    assert lk.nasr_cycles(dt.date(2026, 12, 10)) == [dt.date(2026, 11, 26), dt.date(2026, 10, 29)]
    assert lk.nasr_cycles(dt.date(2026, 12, 24))[0] == dt.date(2026, 12, 24)
    assert lk._cycle_name(dt.date(2026, 11, 26)) == "26_Nov_2026"


def test_fcc_url_dms():
    url = lk.fcc_fm_url(43.0667, -88.0, 100)
    assert "dlat2=43&mlat2=4&slat2=0.1&NS=N" in url and "dlon2=88&mlon2=0&slon2=0.0&EW=W" in url and "list=4" in url


def test_select_spreads_bearings_and_limits_per_site():
    def c(name, brg, erp=10.0, site=None):
        lat, lon = site or (43 + brg / 1000, -88 + brg / 1000)
        return lk.Candidate(name, 95e6, lat, lon, 300.0, "fcc_fm", 30.0, brg, 30.0, erp_kw=erp)

    tower = (43.2, -87.9)
    fm = [c(f"T{i}", 45.0, erp=50.0, site=tower) for i in range(4)] + [c("S", 180.0, 1.0), c("W", 270.0, 1.0)]
    aw = [lk.Candidate("A1", 120e6, 0, 0, None, "faa_awos", d, 0.0, 300.0) for d in (40.0, 10.0)]
    picked = lk.select_candidates(fm, aw, n_fm=4, n_awos=1)
    names = [p.name for p in picked]
    assert sum(n.startswith("T") for n in names) == 2  # one tower, at most two frequencies
    assert {"S", "W"} <= set(names)
    assert picked[-1].distance_km == 10.0


def _fake_fetch(fcc_ok=True, faa_ok=True):
    calls = []

    def fetch(url, timeout):
        calls.append(url)
        if "fcc.gov" in url:
            if not fcc_ok:
                raise OSError("fcc down")
            return FCC_TEXT.encode()
        if not faa_ok:
            raise OSError("faa down")
        buf = io.BytesIO()
        with zipfile.ZipFile(buf, "w") as z:
            z.writestr("FRQ.csv", FRQ_CSV)
        return buf.getvalue()

    return fetch, calls


def test_discover_falls_back_to_cache_in_an_outage(tmp_path):
    fetch, calls = _fake_fetch()
    rep = lk.discover(NODE, str(tmp_path), fetch=fetch)
    assert rep["sources"]["fcc_fm"] == "fcc" and rep["sources"]["faa_awos"].startswith("faa")
    assert {s.source for s in rep["selected"]} == {"fcc_fm", "faa_awos"}
    n_calls = len(calls)
    rep2 = lk.discover(NODE, str(tmp_path), fetch=fetch)
    assert len(calls) == n_calls + 1  # FCC asked again, FAA cycle reused
    assert rep2["sources"]["faa_awos"].startswith("cache")
    down, _ = _fake_fetch(fcc_ok=False, faa_ok=False)
    rep3 = lk.discover((NODE[0] + 0.01, NODE[1], NODE[2]), str(tmp_path), fetch=down)
    assert rep3["sources"]["fcc_fm"] == "cache" and rep3["selected"]
    far = lk.discover((40.0, -100.0, 500.0), str(tmp_path), fetch=down, awos=False)
    assert not far["selected"] and "FM:" in far["errors"][0]


def test_tx_file_round_trip(tmp_path):
    fetch, _ = _fake_fetch()
    rep = lk.discover(NODE, str(tmp_path), fetch=fetch)
    path = lk.write_tx_file(str(tmp_path / "tx.json"), rep)
    txs = cal.load_tx_file(path)
    assert len(txs) == len(rep["selected"])
    awos = [t for t in txs if t.source == "faa_awos"]
    assert awos and all(t.pos_sigma_m == lk.DEFAULT_AWOS_POS_SIGMA_M for t in awos)
    assert json.load(open(path))["sources"]["fcc_fm"] == "fcc"


def test_position_sigma_down_weights_in_fit():
    """A badly placed low-confidence site must not drag the fit; σ_pos inflates its phase σ."""
    ifm = {"spacing_m": 0.9, "baseline_azimuth_deg": 135.0, "baseline_tilt_deg": 0.0}

    def tx(name, f_mhz, brg, dist_km=40.0, pos_sigma=0.0):
        dlat = dist_km / 111.0 * math.cos(math.radians(brg))
        dlon = dist_km / (111.0 * math.cos(math.radians(NODE[0]))) * math.sin(math.radians(brg))
        return cal.Transmitter(name, f_mhz * 1e6, NODE[0] + dlat, NODE[1] + dlon, 300.0, pos_sigma, "x")

    from aoa_offline_check import predicted_phase_deg

    good = [tx("A", 90.0, 20.0), tx("B", 100.0, 110.0), tx("C", 106.0, 250.0)]
    bad_true = tx("D", 120.0, 220.0, dist_km=8.0)  # near broadside: position errors matter most

    def offset_err(pos_sigma):
        listed = tx("D", 120.0, 225.0, dist_km=8.0, pos_sigma=pos_sigma)  # listed ~700 m off
        obs = []
        for t_true, t_list in [(g, g) for g in good] + [(bad_true, listed)]:
            geo = math.radians(predicted_phase_deg(NODE, t_true.position(NODE), ifm, t_true.freq_hz)[0])
            obs.append(cal.Observation(t_list, float(cal._wrap(geo + 0.4)), math.radians(1.0)))
        res = cal.fit_calibration(obs, NODE, ifm, band_hz=(118e6, 137e6), fit_slope=False, reject_outliers=False)
        d_row = next(r for r in res["residuals"] if r["name"] == "D")
        return abs(math.degrees(float(cal._wrap(res["phase_offset_rad"] - 0.4)))), d_row["pos_sigma_deg"]

    err_trusted, _ = offset_err(0.0)
    err_weighted, pos_deg = offset_err(800.0)
    assert err_trusted > 2.0
    assert err_weighted < 0.5 and pos_deg > 8.0
