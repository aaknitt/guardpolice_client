# SPDX-License-Identifier: GPL-3.0
"""Level-calibration measurements, diversity gate, and fit."""

from __future__ import annotations

import json
import math
import os
import tempfile
import unittest

import numpy as np
import soundfile as sf

import channel_level
import level_cal as cal
from get_ch_bw_from_wav import write_stereo_iq_wav


def _write_channel(path: str, rms: float, sr: int = 100000, seconds: float = 0.4) -> None:
    n = int(sr * seconds)
    t = np.arange(n) / sr
    tone = rms * np.exp(1j * 2 * np.pi * 1000 * t)
    iq = np.column_stack([tone.real, tone.imag]).astype(np.float32)
    sf.write(path, iq, sr, subtype="PCM_16")


class LevelCalTests(unittest.TestCase):
    def test_measure_channel_level(self):
        with tempfile.TemporaryDirectory() as d:
            path = os.path.join(d, "ch.wav")
            amp = 100.0 / channel_level.CAPTURE_COUNTS_PER_FLOAT
            n = 40000
            t = np.arange(n) / 100000.0
            y = amp * np.exp(1j * 2 * np.pi * 1000 * t)
            peak = channel_level.iq_peak_iq(y)
            write_stereo_iq_wav(path, y, 100000, subtype="PCM_16")
            m = cal.measure_channel_level(path, channel_iq_peak=peak)
            expect = channel_level.adc_dbfs(amp)
            self.assertLess(abs(m["rms_dbfs"] - expect), 0.6)
            self.assertTrue(m["level_absolute"])
            self.assertFalse(m["clipped"])
            self.assertGreater(m["duration_s"], 0.3)

    def test_pcm16_normalize_undo_recovers_level(self):
        with tempfile.TemporaryDirectory() as d:
            path = os.path.join(d, "ch.wav")
            amp = 80.0 / channel_level.CAPTURE_COUNTS_PER_FLOAT
            n = 4000
            t = np.arange(n) / 100000.0
            y = amp * np.exp(1j * 2 * np.pi * 1000 * t)
            peak = channel_level.iq_peak_iq(y)
            write_stereo_iq_wav(path, y, 100000, subtype="PCM_16")
            raw = cal.measure_channel_level(path)
            self.assertFalse(raw["level_absolute"])
            undone = cal.measure_channel_level(path, channel_iq_peak=peak)
            self.assertTrue(undone["level_absolute"])
            self.assertLess(abs(undone["rms_dbfs"] - channel_level.adc_dbfs(amp)), 0.8)
            self.assertLess(undone["peak_dbfs"], -5.0)

    def test_ingest_uses_absolute_json_level(self):
        with tempfile.TemporaryDirectory() as d:
            session = cal.new_session(
                session_dir=os.path.join(d, "sess"),
                freqs_mhz=[126.875],
                config_path=os.path.join(d, "cfg.json"),
                node_id="lab",
                gain_db=40.0,
                adsb_path=None,
            )
            freq_dir = os.path.join(d, "products")
            os.makedirs(freq_dir)
            channel = os.path.join(freq_dir, "200_channel.wav")
            audio = os.path.join(freq_dir, "200_audio.wav")
            _write_channel(channel, 0.9)
            sf.write(audio, np.zeros(800, dtype=np.float32), 8000, subtype="FLOAT")
            meta = {
                "audio_filename": audio,
                "channel_filename": channel,
                "channel_freq_hz": 126875000.0,
                "file_start_time": 200.0,
                "level_absolute": True,
                "level_ref": "adc_dbfs",
                "channel_peak_dbfs": -28.4,
                "channel_rms_dbfs": -31.2,
                "channel_noise_dbfs": -40.0,
                "channel_clip_fraction": 0.0,
                "channel_clipped": False,
                "channel_active_duration_s": 0.4,
                "rx_gain_db": 34.0,
            }
            json_path = os.path.join(freq_dir, "200.json")
            with open(json_path, "w", encoding="utf-8") as f:
                json.dump(meta, f)
            tx = cal.ingest_processed_json(session, json_path)
            self.assertIsNotNone(tx)
            self.assertAlmostEqual(tx["rms_dbfs"], -31.2)
            self.assertAlmostEqual(tx["peak_dbfs"], -28.4)
            self.assertAlmostEqual(tx["gain_db"], 34.0)
            self.assertAlmostEqual(tx["level_gain_corr_db"], -65.2)
            self.assertFalse(tx["clipped"])

    def test_channel_level_record_is_absolute(self):
        amp = 120.0 / channel_level.CAPTURE_COUNTS_PER_FLOAT
        n = 8000
        t = np.arange(n) / 100000.0
        y = amp * np.exp(1j * 2 * np.pi * 1000 * t)
        rec = channel_level.channel_level_record(
            y, 100000.0, clip_iq=y, subtype="PCM_16", gain_db=40.0
        )
        self.assertTrue(rec["level_absolute"])
        self.assertEqual(rec["level_ref"], "adc_dbfs")
        self.assertAlmostEqual(rec["rx_gain_db"], 40.0)
        self.assertLess(abs(rec["channel_rms_dbfs"] - channel_level.adc_dbfs(amp)), 0.2)
        self.assertFalse(rec["channel_clipped"])
        self.assertAlmostEqual(rec["channel_iq_scale"], 0.9 / rec["channel_iq_peak"])

    def test_coverage_requires_count_and_spread(self):
        quiet = [-40.0] * 12
        cov = cal.coverage_from_levels(quiet, min_transmissions=12, min_level_span_db=12)
        self.assertFalse(cov["enough"])
        varied = [-48.0, -42.0, -36.0, -30.0, -44.0, -33.0, -39.0, -28.0, -46.0, -31.0, -41.0, -29.0]
        cov = cal.coverage_from_levels(varied, min_transmissions=12, min_level_span_db=12)
        self.assertTrue(cov["enough"])
        self.assertGreaterEqual(cov["level_span_db"], 12)
        self.assertGreaterEqual(cov["level_bins"], 3)

    def test_fit_recovers_slope(self):
        with tempfile.TemporaryDirectory() as d:
            session = cal.new_session(
                session_dir=os.path.join(d, "sess"),
                freqs_mhz=[126.875],
                config_path=os.path.join(d, "cfg.json"),
                node_id="lab",
                gain_db=40.0,
                adsb_path=None,
            )
            site = {"lat": 43.14, "lon": -88.41, "alt_m": 270.0}
            intercept = -20.0
            slope = -20.0
            for i, km in enumerate([8, 12, 18, 25, 35, 50, 70]):
                level = intercept + slope * math.log10(km)
                session["transmissions"].append(
                    {
                        "id": f"t{i}",
                        "freq_mhz": 126.875,
                        "rms_dbfs": level + 40.0,
                        "level_gain_corr_db": level,
                        "level_absolute": True,
                        "gain_db": 40.0,
                        "clipped": False,
                        "site": site,
                        "label": {
                            "unmatched": False,
                            "hex": f"abc{i}",
                            "tail": f"N{i}",
                            "slant_range_m": km * 1000.0,
                            "elevation_deg": 5.0,
                        },
                    }
                )
            result = cal.fit_level_model(session)
            self.assertTrue(result["ok"])
            self.assertLess(abs(result["model"]["slope_db_per_decade"] - slope), 0.2)
            self.assertLess(abs(result["model"]["intercept_db"] - intercept), 0.3)
            self.assertEqual(result["level_ref"], "adc_dbfs")
            self.assertFalse(session["settings"]["auto_gain"])
            guess = cal.range_guess_from_level(
                result,
                rms_dbfs=-20.0 - 20.0 * math.log10(25.0) + 40.0,
                gain_db=40.0,
                freq_mhz=126.875,
            )
            self.assertIsNotNone(guess)
            self.assertLess(abs(guess["range_guess_m"] - 25000.0), 1500.0)
            old = dict(result)
            old["level_ref"] = None
            self.assertIsNone(
                cal.range_guess_from_level(old, rms_dbfs=-8.0, gain_db=40.0, freq_mhz=126.875)
            )
            self.assertTrue(os.path.isfile(cal.calibration_path(session["session_dir"])))

    def test_snapshot_and_ingest(self):
        with tempfile.TemporaryDirectory() as d:
            adsb = os.path.join(d, "aircraft.json")
            with open(adsb, "w", encoding="utf-8") as f:
                json.dump(
                    {
                        "aircraft": [
                            {
                                "hex": "a1b2c3",
                                "flight": "AAL1  ",
                                "lat": 43.20,
                                "lon": -88.40,
                                "alt_baro": 10000,
                                "track": 90,
                                "gs": 300,
                            }
                        ]
                    },
                    f,
                )
            session = cal.new_session(
                session_dir=os.path.join(d, "sess"),
                freqs_mhz=[126.875],
                config_path=os.path.join(d, "cfg.json"),
                node_id="lab",
                gain_db=40.0,
                adsb_path=adsb,
            )
            cap = os.path.join(d, "sess", "recordings", "captures")
            os.makedirs(cap, exist_ok=True)
            rx = {
                "lat": 43.14,
                "lon": -88.41,
                "alt_m": 270.0,
                "t0_gps": 100,
                "gnss_pulse_filename_anchor_unix_s": 100,
            }
            with open(os.path.join(cap, "100_100_rx.json"), "w", encoding="utf-8") as f:
                json.dump(rx, f)
            self.assertEqual(cal.snapshot_new_captures(session), 1)
            with open(os.path.join(cap, "100_100_adsb.json"), encoding="utf-8") as f:
                snap = json.load(f)
            self.assertEqual(snap["aircraft"][0]["tail"], "AAL1")
            self.assertEqual(snap["source"], "local")
            freq_dir = os.path.join(d, "products")
            os.makedirs(freq_dir)
            channel = os.path.join(freq_dir, "100_channel.wav")
            audio = os.path.join(freq_dir, "100_audio.wav")
            _write_channel(channel, 0.05)
            sf.write(audio, np.zeros(800, dtype=np.float32), 8000, subtype="FLOAT")
            meta = {
                "audio_filename": audio,
                "channel_filename": channel,
                "channel_freq_hz": 126875000.0,
                "file_start_time": 100.2,
                "rx_sidecar": os.path.join(cap, "100_100_rx.json"),
                "iq_timing": {"full_rate_capture_basename_no_ext": "100_100"},
            }
            json_path = os.path.join(freq_dir, "100.json")
            with open(json_path, "w", encoding="utf-8") as f:
                json.dump(meta, f)
            tx = cal.ingest_processed_json(session, json_path)
            self.assertIsNotNone(tx)
            self.assertGreater(tx["aircraft"][0]["slant_range_m"], 1000)
            labeled = cal.apply_label(session, "100", hex_id="a1b2c3")
            self.assertEqual(labeled["label"]["tail"], "AAL1")
            wav = cal.audio_to_pcm16_wav(audio)
            self.assertEqual(wav[:4], b"RIFF")

    def test_opensky_fallback_when_local_missing(self):
        import opensky_adsb

        def fake_fetch(lat, lon, **_kwargs):
            self.assertAlmostEqual(lat, 43.14)
            self.assertAlmostEqual(lon, -88.41)
            return [
                {
                    "hex": "abc123",
                    "tail": "WEB1",
                    "lat": 43.2,
                    "lon": -88.3,
                    "alt_m": 2000.0,
                    "heading_deg": 90.0,
                    "speed_knots": 200.0,
                    "adsb_source": "opensky",
                }
            ]

        orig = opensky_adsb.fetch_opensky_adsb_snapshot
        opensky_adsb.fetch_opensky_adsb_snapshot = fake_fetch
        import level_cal as calmod

        calmod.fetch_opensky_adsb_snapshot = fake_fetch
        try:
            with tempfile.TemporaryDirectory() as d:
                dest = os.path.join(d, "snap.json")
                snap = cal.snapshot_adsb(
                    "/no/such/aircraft.json",
                    dest,
                    site={"lat": 43.14, "lon": -88.41, "alt_m": 250.0},
                )
                self.assertEqual(snap["source"], "opensky")
                self.assertEqual(snap["aircraft"][0]["tail"], "WEB1")
                self.assertIsNone(snap["error"])
        finally:
            opensky_adsb.fetch_opensky_adsb_snapshot = orig
            calmod.fetch_opensky_adsb_snapshot = orig

    def test_gain_drops_when_peaks_are_hot(self):
        txs = [
            {"peak_dbfs": -0.4, "clipped": True, "gain_db": 40.0},
            {"peak_dbfs": -0.8, "clipped": False, "gain_db": 40.0},
            {"peak_dbfs": -0.2, "clipped": True, "gain_db": 40.0},
        ]
        decision = cal.suggest_gain_change(txs, 40.0)
        self.assertIsNotNone(decision)
        self.assertLess(decision["gain_db"], 40.0)

    def test_gain_rises_when_peaks_are_weak(self):
        txs = [
            {"peak_dbfs": -24.0, "clipped": False, "gain_db": 20.0},
            {"peak_dbfs": -22.5, "clipped": False, "gain_db": 20.0},
            {"peak_dbfs": -26.0, "clipped": False, "gain_db": 20.0},
        ]
        decision = cal.suggest_gain_change(txs, 20.0)
        self.assertIsNotNone(decision)
        self.assertGreater(decision["gain_db"], 20.0)

    def test_gain_holds_in_target_window(self):
        txs = [
            {"peak_dbfs": -9.0, "clipped": False, "gain_db": 28.0},
            {"peak_dbfs": -7.5, "clipped": False, "gain_db": 28.0},
            {"peak_dbfs": -8.2, "clipped": False, "gain_db": 28.0},
        ]
        self.assertIsNone(cal.suggest_gain_change(txs, 28.0))


if __name__ == "__main__":
    unittest.main()
