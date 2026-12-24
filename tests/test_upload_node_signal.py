#!/usr/bin/env python3
import json
import os
import tempfile
import unittest

from guardpolice_upload import _channel_level_metadata, _channel_snr_metadata


class UploadNodeSignalTests(unittest.TestCase):
    def _write_channel_json(self, payload: dict) -> str:
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        wav_path = os.path.join(tmp.name, "capture_channel.wav")
        json_path = os.path.join(tmp.name, "capture.json")
        with open(wav_path, "wb") as f:
            f.write(b"")
        with open(json_path, "w", encoding="utf-8") as f:
            json.dump(payload, f)
        return wav_path

    def test_snr_prefers_capture_peak(self):
        wav_path = self._write_channel_json(
            {
                "snr_capture_peak_db": 21.4,
                "snr_peak_db": 18.0,
                "snr_mean_db": 12.5,
            }
        )
        self.assertEqual(
            _channel_snr_metadata(wav_path),
            {"snr_db": 21.4, "snr_mean_db": 12.5},
        )

    def test_snr_falls_back_to_channel_peak(self):
        wav_path = self._write_channel_json({"snr_peak_db": 18.6, "snr_mean_db": 11.2})
        self.assertEqual(
            _channel_snr_metadata(wav_path),
            {"snr_db": 18.6, "snr_mean_db": 11.2},
        )

    def test_level_requires_absolute_measurement(self):
        wav_path = self._write_channel_json(
            {
                "level_absolute": False,
                "channel_rms_dbfs": -28.4,
                "channel_peak_dbfs": -22.1,
                "rx_gain_db": 40.0,
            }
        )
        self.assertEqual(_channel_level_metadata(wav_path), {})

    def test_level_copies_absolute_fields(self):
        wav_path = self._write_channel_json(
            {
                "level_absolute": True,
                "channel_rms_dbfs": -28.4,
                "channel_peak_dbfs": -22.1,
                "rx_gain_db": 40.0,
            }
        )
        level = _channel_level_metadata(wav_path)
        self.assertEqual(level["channel_rms_dbfs"], -28.4)
        self.assertEqual(level["channel_peak_dbfs"], -22.1)
        self.assertEqual(level["rx_gain_db"], 40.0)
        self.assertTrue(level["level_absolute"])


if __name__ == "__main__":
    unittest.main()
