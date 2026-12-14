import json
import sys
import tempfile
import unittest
from pathlib import Path


MODULE_DIR = Path(__file__).resolve().parents[1]
if str(MODULE_DIR) not in sys.path:
    sys.path.insert(0, str(MODULE_DIR))

from machine_calibration import load_machine_axis_calibration


class MachineCalibrationTests(unittest.TestCase):
    def test_project_calibration_resolves_current_physical_distance(self):
        calibration = load_machine_axis_calibration(
            MODULE_DIR / "calibrations" / "ljx8400_straight_housing_20260909.json")
        self.assertAlmostEqual(
            calibration.processed_axis_coordinate(
                432.0, "Straight (0°)", 0.0),
            47.590550031714955,
            places=10,
        )
        self.assertAlmostEqual(
            calibration.processed_axis_coordinate(
                442.0, "Straight (0°)", 0.0),
            57.590550031714955,
            places=10,
        )
        self.assertAlmostEqual(
            calibration.housing_to_processed_origin_offset_mm,
            384.40944996828504,
            places=10,
        )
        with self.assertRaisesRegex(ValueError, "not 'Angled"):
            calibration.processed_axis_coordinate(
                432.0, "Angled (+14°)", 14.0)
        calibration.validate_session_identity({
            "identity": {
                "head_model": "LJ-X8400",
                "head_serial_number": "C8910108",
                "controller_serial_number": "8A910383",
            },
        })
        with self.assertRaisesRegex(ValueError, "head_serial_number"):
            calibration.validate_session_identity({
                "identity": {
                    "head_model": "LJ-X8400",
                    "head_serial_number": "different",
                    "controller_serial_number": "8A910383",
                },
            })

        self.assertEqual(
            calibration.validate_geometry_settings({"settings": {}})["status"],
            "not_recorded_in_source_session",
        )
        matched_metadata = {
            "settings": {
                "active_program": 0,
                "geometry_setting_snapshot": {
                    "measurement_range_z": {
                        "raw_hex": "00 00 f4 01 00 00 00 00",
                    },
                    "reverse_x": False,
                    "reverse_z": False,
                    "shift_x_mm": 0.0,
                    "shift_z_mm": 0.0,
                    "tilt_correction": {"enabled": False},
                    "height_correction": {"enabled": False},
                },
            },
        }
        self.assertTrue(
            calibration.validate_geometry_settings(matched_metadata)["matched"])
        matched_metadata["settings"]["geometry_setting_snapshot"][
            "shift_z_mm"] = 1.0
        with self.assertRaisesRegex(ValueError, "shift_z_mm"):
            calibration.validate_geometry_settings(matched_metadata)

    def test_angled_calibration_resolves_current_physical_distance(self):
        calibration = load_machine_axis_calibration(
            MODULE_DIR / "calibrations"
            / "ljx8400_angled_14deg_housing_20260909.json")
        self.assertEqual(calibration.mounting_preset, "Angled (+14°)")
        self.assertEqual(calibration.scanner_tilt_degrees, 14.0)
        self.assertAlmostEqual(
            calibration.processed_axis_coordinate(
                432.0, "Angled (+14°)", 14.0),
            60.11323448929893,
            places=10,
        )
        self.assertAlmostEqual(
            calibration.processed_axis_coordinate(
                442.0, "Angled (+14°)", 14.0),
            70.11323448929893,
            places=10,
        )
        with self.assertRaisesRegex(ValueError, "not 'Straight"):
            calibration.processed_axis_coordinate(
                432.0, "Straight (0°)", 0.0)

    def test_invalid_calibration_schema_is_rejected(self):
        with tempfile.TemporaryDirectory() as temporary_directory:
            path = Path(temporary_directory) / "bad.json"
            path.write_text(json.dumps({"schema_version": 99}), encoding="utf-8")
            with self.assertRaisesRegex(ValueError, "schema"):
                load_machine_axis_calibration(path)


if __name__ == "__main__":
    unittest.main()
