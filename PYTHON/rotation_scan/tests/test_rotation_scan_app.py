import subprocess
import sys
import tempfile
import unittest
import json
from pathlib import Path
from unittest.mock import patch


MODULE_DIR = Path(__file__).resolve().parents[1]
if str(MODULE_DIR) not in sys.path:
    sys.path.insert(0, str(MODULE_DIR))

from rotation_scan_app import (
    DEFAULT_MACHINE_AXIS_CALIBRATIONS,
    RotationScanApp,
    mounting_parameters,
    normalized_display_name,
    optional_positive_float,
    physical_calibration_freshness,
    rotation_direction_value,
    scanner_x_range_to_roi,
)


class RotationScanAppTests(unittest.TestCase):
    def test_display_name_validation(self):
        self.assertEqual(normalized_display_name("  Cylinder A  "), "Cylinder A")
        self.assertEqual(normalized_display_name("  ", allow_empty=True), "")
        with self.assertRaisesRegex(ValueError, "control"):
            normalized_display_name("bad\nname")
        with self.assertRaisesRegex(ValueError, "120"):
            normalized_display_name("x" * 121)

    def test_mounting_and_optional_distance_validation(self):
        self.assertEqual(mounting_parameters("Straight (0°)")["scanner_tilt_degrees"], 0.0)
        self.assertEqual(mounting_parameters("Angled (+14°)")["scanner_tilt_degrees"], 14.0)
        self.assertEqual(
            rotation_direction_value("Clockwise (viewed from above)"),
            "clockwise",
        )
        self.assertEqual(
            rotation_direction_value("Counter-clockwise (viewed from above)"),
            "counter-clockwise",
        )
        with self.assertRaisesRegex(ValueError, "rotation direction"):
            rotation_direction_value("sideways")
        self.assertIsNone(optional_positive_float("", "distance"))
        self.assertEqual(optional_positive_float("380", "distance"), 380.0)
        with self.assertRaisesRegex(ValueError, "positive"):
            optional_positive_float("0", "distance")
        self.assertEqual(
            scanner_x_range_to_roi(-10.0, 10.0, -120.0, 0.075, 3200),
            (1467, 1734),
        )
        with self.assertRaisesRegex(ValueError, "outside"):
            scanner_x_range_to_roi(200.0, 210.0, -120.0, 0.075, 3200)
        self.assertEqual(
            set(DEFAULT_MACHINE_AXIS_CALIBRATIONS),
            {"Straight (0°)", "Angled (+14°)"},
        )
        for path in DEFAULT_MACHINE_AXIS_CALIBRATIONS.values():
            self.assertTrue(path.is_file(), path)

    def test_cleanup_history_is_human_readable(self):
        summary = RotationScanApp._history_summary([
            {
                "operation": "box_crop",
                "input_points": 1000,
                "output_points": 750,
            },
            {
                "operation": "statistical_outlier_removal",
                "input_points": 750,
                "output_points": 700,
            },
        ])
        self.assertEqual(
            summary,
            "1. box crop (1,000->750); 2. statistical cleanup (750->700)",
        )

    def test_superseded_physical_calibration_is_reported(self):
        current_path = DEFAULT_MACHINE_AXIS_CALIBRATIONS["Angled (+14°)"]
        from machine_calibration import load_machine_axis_calibration
        current = load_machine_axis_calibration(current_path)
        config = {
            "axis_coordinate_source": "physical_distance_calibration",
            "mounting_preset": "Angled (+14°)",
            "physical_axis_calibration": {
                "calibration_file_sha256": "obsolete",
            },
        }
        self.assertIn("superseded", physical_calibration_freshness(config))
        config["physical_axis_calibration"][
            "calibration_file_sha256"] = current.file_sha256
        self.assertIsNone(physical_calibration_freshness(config))

    @patch("rotation_scan_app.subprocess.run")
    def test_worker_result_uses_last_json_line(self, run_mock):
        run_mock.return_value = subprocess.CompletedProcess(
            args=[],
            returncode=0,
            stdout="Open3D message\n{\"ok\": true, \"point_count\": 42}\n",
            stderr="",
        )
        result = RotationScanApp._worker_result(["build", "in", "out"])
        self.assertEqual(result["point_count"], 42)

    @patch("rotation_scan_app.subprocess.run")
    def test_worker_result_propagates_structured_error(self, run_mock):
        run_mock.return_value = subprocess.CompletedProcess(
            args=[],
            returncode=1,
            stdout="{\"ok\": false, \"error\": \"bad cloud\"}\n",
            stderr="",
        )
        with self.assertRaisesRegex(RuntimeError, "bad cloud"):
            RotationScanApp._worker_result(["import", "in", "out"])

    @patch("rotation_scan_app.subprocess.run")
    def test_overlap_worker_treats_rejection_as_valid_result(self, run_mock):
        run_mock.return_value = subprocess.CompletedProcess(
            args=[], returncode=2, stdout="Decision: REJECTED\n", stderr="")
        with tempfile.TemporaryDirectory() as temporary_directory:
            output = Path(temporary_directory)
            (output / "overlap_result.json").write_text(
                json.dumps({"accepted": False, "reason": "ambiguous"}),
                encoding="utf-8")
            result = RotationScanApp._overlap_worker_result([], output)
        self.assertFalse(result["accepted"])

    @patch("rotation_scan_app.subprocess.run")
    def test_overlap_worker_requires_result_file(self, run_mock):
        run_mock.return_value = subprocess.CompletedProcess(
            args=[], returncode=1, stdout="", stderr="worker failed")
        with tempfile.TemporaryDirectory() as temporary_directory:
            with self.assertRaisesRegex(RuntimeError, "worker failed"):
                RotationScanApp._overlap_worker_result(
                    [], Path(temporary_directory))


if __name__ == "__main__":
    unittest.main()
