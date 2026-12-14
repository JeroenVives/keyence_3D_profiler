import sys
import tempfile
import unittest
from pathlib import Path

import numpy as np


MODULE_DIR = Path(__file__).resolve().parents[1]
if str(MODULE_DIR) not in sys.path:
    sys.path.insert(0, str(MODULE_DIR))

from scan_data import RotationScanSession, analyze_raw_scan, unsigned_counter_deltas


class ScanDataTests(unittest.TestCase):
    def test_counter_wrap_is_contiguous(self):
        values = np.asarray([0xFFFFFFFE, 0xFFFFFFFF, 0, 1], dtype=np.uint32)
        np.testing.assert_array_equal(unsigned_counter_deltas(values), [1, 1, 1])

    def test_analysis_uses_controller_timer(self):
        height = np.asarray([[0, 0], [32768, 32769], [32769, 32770]], dtype=np.uint16)
        result = analyze_raw_scan(
            height=height,
            luminance=np.ones_like(height),
            trigger_counts=np.asarray([10, 11, 12], dtype=np.uint32),
            timer_counts=np.asarray([1000, 1500, 2000], dtype=np.uint32),
            requested_frequency_hz=20,
            expected_profiles=3,
        )
        self.assertEqual(result["leading_all_invalid_profiles"], 1)
        self.assertEqual(result["missing_profile_numbers"], 0)
        self.assertEqual(result["actual_frequency_hz"], 20.0)
        self.assertEqual(result["timer_interval_ms_median"], 50.0)

    def test_save_reload_preserves_raw_content(self):
        height = np.asarray([[32768, 0], [32769, 32770]], dtype=np.uint16)
        session = RotationScanSession(
            height=height,
            luminance=np.asarray([[1, 0], [2, 3]], dtype=np.uint16),
            trigger_counts=np.asarray([5, 6], dtype=np.uint32),
            encoder_counts=np.asarray([0, 0], dtype=np.int32),
            timer_counts=np.asarray([100, 600], dtype=np.uint32),
            z_phase_flags=np.asarray([False, False]),
            metadata={"test": True},
            notifications=[0],
        )
        expected_hash = session.content_sha256()
        with tempfile.TemporaryDirectory() as temporary_directory:
            saved = session.save(Path(temporary_directory), "roundtrip")
            loaded = RotationScanSession.load(saved)
        self.assertEqual(loaded.content_sha256(), expected_hash)
        self.assertEqual(loaded.notifications, [0])
        np.testing.assert_array_equal(loaded.height, session.height)
        np.testing.assert_array_equal(loaded.timer_counts, session.timer_counts)


if __name__ == "__main__":
    unittest.main()
