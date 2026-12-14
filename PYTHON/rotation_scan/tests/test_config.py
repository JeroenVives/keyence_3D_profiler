import sys
import unittest
from pathlib import Path


MODULE_DIR = Path(__file__).resolve().parents[1]
if str(MODULE_DIR) not in sys.path:
    sys.path.insert(0, str(MODULE_DIR))

from config import AcquisitionConfig, ConnectionConfig


class ConfigTests(unittest.TestCase):
    def test_phase1_default_is_20_hz(self):
        config = AcquisitionConfig()
        self.assertEqual(config.sampling_code, 1)
        self.assertEqual(config.expected_profiles, 100)
        self.assertEqual(config.controller_interval_seconds, 0.05)
        config.validate()

    def test_unsupported_frequency_is_rejected(self):
        with self.assertRaisesRegex(ValueError, "unsupported LJ-X frequency"):
            AcquisitionConfig(frequency_hz=25).validate()

    def test_memory_limit_is_enforced(self):
        config = AcquisitionConfig(
            frequency_hz=16000,
            duration_seconds=60,
            max_memory_mb=1,
        )
        with self.assertRaisesRegex(ValueError, "estimated raw acquisition memory"):
            config.validate()

    def test_ports_must_differ(self):
        with self.assertRaisesRegex(ValueError, "must be different"):
            ConnectionConfig(command_port=24691, high_speed_port=24691).validate()


if __name__ == "__main__":
    unittest.main()
