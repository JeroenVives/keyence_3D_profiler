import sys
import unittest
from pathlib import Path

import numpy as np


MODULE_DIR = Path(__file__).resolve().parents[1]
if str(MODULE_DIR) not in sys.path:
    sys.path.insert(0, str(MODULE_DIR))

from cylinder_offset import (
    estimate_reference_axis_coordinate,
    fit_eccentric_known_cylinder,
    predicted_circle_radius,
)


class CylinderOffsetTests(unittest.TestCase):
    def test_reference_circle_recovers_axis_coordinate_with_correct_depth_sign(self):
        theta = np.linspace(0.0, 2.0 * np.pi, 720, endpoint=False)
        radius = predicted_circle_radius(theta, 2.0, -3.0, 38.0)
        axis_coordinate = 87.5
        raw = np.repeat((axis_coordinate - radius)[:, None], 20, axis=1)
        result = estimate_reference_axis_coordinate(raw, 38.0)
        self.assertAlmostEqual(
            result["axis_coordinate_mm"], axis_coordinate, places=10)

    def test_physical_radial_profile_recovers_known_cylinder_eccentricity(self):
        theta = np.linspace(0.0, 2.0 * np.pi, 720, endpoint=False)
        expected_center = np.asarray([-9.5, -31.5])
        radius = predicted_circle_radius(theta, *expected_center, 38.0)
        observed = radius + 0.02 * np.sin(7.0 * theta)
        fit = fit_eccentric_known_cylinder(observed, 38.0)
        np.testing.assert_allclose(
            [fit.center_x_mm, fit.center_y_mm], expected_center, atol=0.05)
        self.assertAlmostEqual(
            fit.eccentricity_mm, np.linalg.norm(expected_center), delta=0.05)
        self.assertGreater(fit.axis_clearance_mm, 0.0)

        counter_clockwise_fit = fit_eccentric_known_cylinder(
            observed, 38.0, rotation_direction="counter-clockwise")
        self.assertAlmostEqual(
            counter_clockwise_fit.center_x_mm, -expected_center[0], delta=0.05)
        self.assertAlmostEqual(
            counter_clockwise_fit.center_y_mm, expected_center[1], delta=0.05)
        self.assertAlmostEqual(
            counter_clockwise_fit.eccentricity_mm,
            fit.eccentricity_mm,
            places=10,
        )


if __name__ == "__main__":
    unittest.main()
