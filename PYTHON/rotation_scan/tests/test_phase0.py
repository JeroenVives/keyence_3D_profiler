import sys
import unittest
from pathlib import Path

import numpy as np


MODULE_DIR = Path(__file__).resolve().parents[1]
if str(MODULE_DIR) not in sys.path:
    sys.path.insert(0, str(MODULE_DIR))

import rotation_scan


class Phase0HelperTests(unittest.TestCase):
    def test_parse_ipv4(self):
        self.assertEqual(
            rotation_scan.parse_ipv4("192.168.0.1"),
            (192, 168, 0, 1),
        )
        with self.assertRaises(ValueError):
            rotation_scan.parse_ipv4("192.168.0.999")

    def test_return_code_formatting(self):
        self.assertIn("Normal termination", rotation_scan.format_return_code(0))
        self.assertIn("0x1004", rotation_scan.format_return_code(0x1004))

    def test_default_command_is_read_only(self):
        args = rotation_scan.build_parser().parse_args([])
        self.assertFalse(args.capture)
        self.assertFalse(args.temporary_external_trigger)
        self.assertEqual(args.ip, "192.168.0.1")
        self.assertEqual(args.expected_frequency_hz, 20.0)
        self.assertEqual(args.callback_profile_count, 1)
        self.assertEqual(args.max_trigger_attempts, 5)

    def test_capture_analysis_finds_gap_and_invalid_point(self):
        metadata = rotation_scan.ProfileMetadata(
            profiles_per_trigger=1,
            x_points=3,
            luminance_output=False,
            x_start_001_um=0,
            x_pitch_001_um=10000,
            z_unit_001_um=100,
            callback_profile_count=3,
        )
        capture = rotation_scan.CaptureResult(
            height=np.asarray([
                [32768, 32769, 0],
                [32770, 32771, 32772],
                [32773, 32774, 32775],
            ], dtype=np.uint16),
            luminance=None,
            trigger_counts=np.asarray([20, 21, 23], dtype=np.uint32),
            encoder_counts=np.asarray([0, 0, 0], dtype=np.int32),
            timer_counts=np.asarray([100, 600, 1100], dtype=np.uint32),
            z_phase_flags=np.zeros(3, dtype=np.bool_),
            notifications=[0],
            triggers_issued=3,
            trigger_to_data_seconds=0.15,
            total_capture_seconds=0.2,
        )

        result = rotation_scan.analyze_capture(capture, metadata, 20.0)

        self.assertEqual(result["received_lines"], 3)
        self.assertTrue(result["line_count_within_trigger_bound"])
        self.assertEqual(result["invalid_points"], 1)
        self.assertEqual(result["trigger_discontinuity_count"], 1)
        self.assertEqual(result["estimated_missing_triggers"], 1)
        self.assertIsNone(result["estimated_frequency_hz"])

    def test_contiguous_trigger_counts_have_no_gap(self):
        metadata = rotation_scan.ProfileMetadata(
            profiles_per_trigger=1,
            x_points=1,
            luminance_output=False,
            x_start_001_um=0,
            x_pitch_001_um=1,
            z_unit_001_um=1,
            callback_profile_count=2,
        )
        capture = rotation_scan.CaptureResult(
            height=np.asarray([[32768], [32768]], dtype=np.uint16),
            luminance=None,
            trigger_counts=np.asarray([99, 100], dtype=np.uint32),
            encoder_counts=np.zeros(2, dtype=np.int32),
            timer_counts=np.asarray([100, 600], dtype=np.uint32),
            z_phase_flags=np.zeros(2, dtype=np.bool_),
            notifications=[0, 0],
            triggers_issued=2,
            trigger_to_data_seconds=1.0,
            total_capture_seconds=1.0,
        )

        result = rotation_scan.analyze_capture(capture, metadata, 20.0)
        self.assertEqual(result["trigger_discontinuity_count"], 0)


if __name__ == "__main__":
    unittest.main()
