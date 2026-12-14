import sys
import unittest
from pathlib import Path


MODULE_DIR = Path(__file__).resolve().parents[1]
if str(MODULE_DIR) not in sys.path:
    sys.path.insert(0, str(MODULE_DIR))

from ljx_device import LJXDevice


class LJXDeviceTests(unittest.TestCase):
    def test_geometry_setting_snapshot_decodes_documented_units(self):
        snapshot = LJXDevice._decode_geometry_setting_snapshot({
            "measurement range Z": bytes.fromhex("00 00 f4 01 00 00 00 00"),
            "reverse X": bytes((0, 0, 0, 0)),
            "reverse Z": bytes((1, 0, 0, 0)),
            "shift X": int(-250_000).to_bytes(4, "little", signed=True),
            "shift Z": int(3_925_000).to_bytes(4, "little", signed=True),
            "tilt correction": bytes(28),
            "height correction": bytes(28),
        })
        self.assertEqual(snapshot["measurement_range_z"]["center_percent"], 50.0)
        self.assertFalse(
            snapshot["measurement_range_z"]["range_expansion_enabled"])
        self.assertFalse(snapshot["reverse_x"])
        self.assertTrue(snapshot["reverse_z"])
        self.assertEqual(snapshot["shift_x_mm"], -2.5)
        self.assertEqual(snapshot["shift_z_mm"], 39.25)
        self.assertFalse(snapshot["tilt_correction"]["enabled"])
        self.assertFalse(snapshot["height_correction"]["enabled"])


if __name__ == "__main__":
    unittest.main()
