#!/usr/bin/env python3
import os
import tempfile
import unittest
import wave

from guardpolice_upload import min_upload_duration_s, wav_duration_s


class MinUploadDurationTests(unittest.TestCase):
    def test_unset_null_and_zero_disable_the_gate(self):
        self.assertIsNone(min_upload_duration_s({}))
        self.assertIsNone(min_upload_duration_s({"upload": {}}))
        self.assertIsNone(min_upload_duration_s({"upload": {"min_duration_s": None}}))
        self.assertIsNone(min_upload_duration_s({"upload": {"min_duration_s": 0}}))

    def test_positive_value_is_the_gate(self):
        self.assertEqual(
            min_upload_duration_s({"upload": {"min_duration_s": 0.8}}),
            0.8,
        )

    def test_bad_value_is_ignored(self):
        self.assertIsNone(min_upload_duration_s({"upload": {"min_duration_s": "nope"}}))
        self.assertIsNone(min_upload_duration_s({"upload": {"min_duration_s": -1}}))

    def test_wav_duration(self):
        fd, path = tempfile.mkstemp(suffix=".wav")
        os.close(fd)
        try:
            with wave.open(path, "wb") as w:
                w.setnchannels(1)
                w.setsampwidth(2)
                w.setframerate(8000)
                w.writeframes(b"\x00\x00" * 4000)
            self.assertAlmostEqual(wav_duration_s(path), 0.5, places=6)
        finally:
            os.remove(path)


if __name__ == "__main__":
    unittest.main()
