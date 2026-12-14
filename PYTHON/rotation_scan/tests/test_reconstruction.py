import json
import sys
import tempfile
import unittest
from pathlib import Path

import numpy as np


MODULE_DIR = Path(__file__).resolve().parents[1]
if str(MODULE_DIR) not in sys.path:
    sys.path.insert(0, str(MODULE_DIR))

from cylinder_offset import predicted_circle_radius
from plot_reconstruction import (
    render_reconstruction_review,
    select_cross_section_indices,
)
from reconstruction import (
    RevolutionSource,
    ZeroShiftConfig,
    build_zero_shift_reconstruction,
    load_phase3_revolution,
    save_reconstruction_artifacts,
    verify_rotational_ply,
    write_rotational_ply,
)
from scan_data import RotationScanSession


def synthetic_source(
        radii_mm: np.ndarray,
        x_points: int = 101,
        x_pitch_mm: float = 1.0,
        z_unit_mm: float = 0.001,
) -> RevolutionSource:
    radii = np.asarray(radii_mm, dtype=np.float64).reshape(-1)
    profile_count = radii.size
    z_mm = -np.repeat(radii[:, None], x_points, axis=1)
    height = np.rint(z_mm / z_unit_mm + 32768.0).astype(np.uint16)
    luminance = np.repeat(
        np.linspace(100, 900, profile_count, dtype=np.uint16)[:, None],
        x_points,
        axis=1,
    )
    arrays = {
        "height": height,
        "luminance": luminance,
        "trigger_counts": np.arange(profile_count, dtype=np.uint32),
        "encoder_counts": np.zeros(profile_count, dtype=np.int32),
        "timer_counts": np.arange(profile_count, dtype=np.uint32) * 500,
        "z_phase_flags": np.zeros(profile_count, dtype=np.bool_),
    }
    return RevolutionSource(
        **arrays,
        overlap_directory=Path("synthetic_overlap"),
        source_session_directory=Path("synthetic_session"),
        phase3_metadata={
            "overlap_result": {
                "accepted": True,
                "roi_start_x": 0,
                "roi_stop_x_exclusive": x_points,
                "metrics": {"detailed_best_shift": {}},
            },
        },
        session_metadata={
            "profile_metadata": {
                "x_start_mm": 0.0,
                "x_pitch_mm": x_pitch_mm,
                "z_unit_mm": z_unit_mm,
            },
        },
        source_raw_content_sha256="synthetic_raw",
        revolution_content_sha256="synthetic_revolution",
    )


class ReconstructionTests(unittest.TestCase):
    def test_review_cross_sections_use_nearest_eligible_10_50_90_percent(self):
        eligible = np.ones(101, dtype=np.bool_)
        eligible[[10, 90]] = False
        np.testing.assert_array_equal(
            select_cross_section_indices(eligible),
            np.asarray([9, 50, 89]),
        )

    def test_zero_shift_config_rejects_phase4bis_shift(self):
        with self.assertRaisesRegex(ValueError, "Phase 4bis"):
            ZeroShiftConfig(radial_shift_mm=1.0).validate()
        with self.assertRaisesRegex(ValueError, "axis height sign"):
            ZeroShiftConfig(axis_height_sign=0).validate()
        with self.assertRaisesRegex(ValueError, "rotation direction"):
            ZeroShiftConfig(rotation_direction="sideways").validate()
        with self.assertRaisesRegex(ValueError, "scanner tilt"):
            ZeroShiftConfig(scanner_tilt_degrees=90.0).validate()
        with self.assertRaisesRegex(ValueError, "reference radius"):
            ZeroShiftConfig(validation_reference_radius_mm=0.0).validate()

    def test_clockwise_default_and_counter_clockwise_option_have_expected_quadrants(self):
        source = synthetic_source(
            np.asarray([10.0, 20.0, 30.0, 40.0]),
            x_points=2,
            z_unit_mm=1.0,
        )
        reconstruction = build_zero_shift_reconstruction(
            source, ZeroShiftConfig(profile_block_size=4))
        points, _colors = next(reconstruction.iter_point_blocks())
        representative = points[::2]
        np.testing.assert_allclose(representative, [
            [0.0, 10.0, 0.0],
            [-20.0, 0.0, 0.0],
            [0.0, -30.0, 0.0],
            [40.0, 0.0, 0.0],
        ], atol=1e-5)
        np.testing.assert_allclose(points[1::2, 2], 1.0, atol=1e-5)
        metadata = reconstruction.metadata()
        self.assertEqual(metadata["schema_version"], 7)
        self.assertIn("+scanner X", metadata["coordinate_convention"]["z"])
        self.assertEqual(
            metadata["assumptions"]["table_rotation"],
            "clockwise viewed from above",
        )
        counter_clockwise = build_zero_shift_reconstruction(
            source,
            ZeroShiftConfig(
                profile_block_size=4,
                rotation_direction="counter-clockwise",
            ),
        )
        ccw_points, _ = next(counter_clockwise.iter_point_blocks())
        np.testing.assert_allclose(ccw_points[::2, 0], -representative[:, 0])

    def test_measured_scanner_tilt_is_corrected_before_rotation(self):
        source = synthetic_source(np.full(40, 10.0), x_points=5)
        angle = np.deg2rad(14.0)
        scanner_x = np.arange(5, dtype=np.float64)
        outward = 10.0 / np.cos(angle) + np.tan(angle) * scanner_x
        scanner_z = -np.repeat(outward[None, :], 40, axis=0)
        source.height = np.rint(
            scanner_z / 0.001 + 32768.0).astype(np.uint16)
        reconstruction = build_zero_shift_reconstruction(
            source,
            ZeroShiftConfig(
                scanner_tilt_degrees=14.0,
                validation_reference_radius_mm=38.0,
            ),
        )
        points = np.concatenate([
            block for block, _colors in reconstruction.iter_point_blocks()
        ])
        np.testing.assert_allclose(
            np.hypot(points[:, 0], points[:, 1]), 10.0, atol=0.001)
        reference = reconstruction.radius_reference_summary()
        self.assertAlmostEqual(
            reference["observed_zero_shift_equivalent_radius_mm"],
            10.0,
            places=3,
        )
        self.assertAlmostEqual(
            reference["difference_observed_minus_reference_mm"],
            -28.0,
            places=3,
        )

    def test_validation_reference_does_not_change_geometry_or_volume(self):
        source = synthetic_source(np.full(40, 12.0), x_points=5)
        without_reference = build_zero_shift_reconstruction(source)
        with_reference = build_zero_shift_reconstruction(
            source, ZeroShiftConfig(validation_reference_radius_mm=38.0))
        first_points, _ = next(without_reference.iter_point_blocks())
        second_points, _ = next(with_reference.iter_point_blocks())
        np.testing.assert_array_equal(first_points, second_points)
        self.assertEqual(
            without_reference.volume.provisional_volume_mm3,
            with_reference.volume.provisional_volume_mm3,
        )
        self.assertFalse(
            with_reference.metadata()["assumptions"]
            ["validation_reference_used_for_geometry"])

    def test_cylinder_volume_matches_polar_integral_without_dimension_input(self):
        source = synthetic_source(np.full(360, 10.0))
        reconstruction = build_zero_shift_reconstruction(source)
        self.assertAlmostEqual(
            reconstruction.volume.provisional_volume_mm3,
            np.pi * 10.0**2 * 100.0,
            places=5,
        )
        self.assertFalse(reconstruction.metadata()["trusted_metric_volume"])
        self.assertFalse(
            reconstruction.metadata()["assumptions"]["product_dimensions_used"])

    def test_axis_compensation_preserves_eccentric_cylinder_volume(self):
        theta = np.linspace(0.0, 2.0 * np.pi, 720, endpoint=False)
        true_radius = 10.0
        physical_radius = predicted_circle_radius(
            theta, center_x_mm=3.0, center_y_mm=-4.0,
            radius_mm=true_radius)
        axis_coordinate = 50.0
        measured_scanner_depth = axis_coordinate - physical_radius
        source = synthetic_source(
            measured_scanner_depth, x_points=2, z_unit_mm=0.002)
        reconstruction = build_zero_shift_reconstruction(
            source,
            ZeroShiftConfig(
                axis_coordinate_mm=axis_coordinate,
                axis_coordinate_source="operator_estimate",
            ),
        )
        self.assertAlmostEqual(
            reconstruction.volume.provisional_volume_mm3,
            np.pi * true_radius**2,
            delta=0.10,
        )
        metadata = reconstruction.metadata()
        self.assertEqual(
            metadata["calibration_status"], "axis_anchored_provisional")
        self.assertFalse(metadata["trusted_metric_volume"])

    def test_physical_sensor_distance_is_comparison_only(self):
        source = synthetic_source(np.full(40, 12.0), x_points=5)
        base = build_zero_shift_reconstruction(source)
        compared = build_zero_shift_reconstruction(
            source,
            ZeroShiftConfig(estimated_sensor_to_axis_distance_mm=380.0),
        )
        base_points, _ = next(base.iter_point_blocks())
        compared_points, _ = next(compared.iter_point_blocks())
        np.testing.assert_array_equal(base_points, compared_points)
        self.assertEqual(
            base.volume.provisional_volume_mm3,
            compared.volume.provisional_volume_mm3)
        assumptions = compared.metadata()["assumptions"]
        self.assertEqual(
            assumptions["estimated_physical_sensor_to_axis_distance_mm"], 380.0)
        self.assertFalse(assumptions["estimated_physical_distance_used_for_geometry"])

    def test_calibrated_physical_distance_is_recorded_as_geometry_input(self):
        source = synthetic_source(
            np.full(40, 49.5), x_points=5, z_unit_mm=0.002)
        calibration = {
            "calibration_id": "test-calibration",
            "reference_physical_distance_mm": 432.0,
            "reference_processed_axis_coordinate_mm": 87.5,
            "current_physical_distance_mm": 432.0,
        }
        reconstructed = build_zero_shift_reconstruction(
            source,
            ZeroShiftConfig(
                axis_coordinate_mm=87.5,
                axis_coordinate_source="physical_distance_calibration",
                estimated_sensor_to_axis_distance_mm=432.0,
                physical_axis_calibration=calibration,
            ),
        )
        points, _ = next(reconstructed.iter_point_blocks())
        np.testing.assert_allclose(
            np.hypot(points[:, 0], points[:, 1]), 38.0, atol=0.001)
        metadata = reconstructed.metadata()
        self.assertTrue(
            metadata["assumptions"]
            ["estimated_physical_distance_used_for_geometry"])
        self.assertEqual(
            metadata["configuration"]["physical_axis_calibration"]
            ["calibration_id"],
            "test-calibration",
        )

    def test_ellipse_and_asymmetric_radial_surface_are_not_forced_circular(self):
        theta = np.linspace(0.0, 2.0 * np.pi, 720, endpoint=False)
        semi_a, semi_b = 12.0, 7.0
        ellipse_radii = semi_a * semi_b / np.sqrt(
            (semi_b * np.cos(theta)) ** 2
            + (semi_a * np.sin(theta)) ** 2)
        ellipse = build_zero_shift_reconstruction(
            synthetic_source(ellipse_radii, x_points=2, z_unit_mm=0.0005))
        self.assertAlmostEqual(
            ellipse.volume.provisional_volume_mm3,
            np.pi * semi_a * semi_b,
            delta=0.05,
        )

        asymmetric_radii = 10.0 + 2.0 * np.cos(3.0 * theta) + np.sin(5.0 * theta)
        asymmetric = build_zero_shift_reconstruction(
            synthetic_source(asymmetric_radii, x_points=2, z_unit_mm=0.0005))
        expected_area = np.pi * (100.0 + 2.0 + 0.5)
        self.assertAlmostEqual(
            asymmetric.volume.provisional_volume_mm3,
            expected_area,
            delta=0.08,
        )

    def test_missing_and_nonpositive_radius_samples_are_reported_not_filled(self):
        source = synthetic_source(np.full(20, 5.0), x_points=3)
        mutable = source.height.copy()
        mutable[0, 0] = 0
        mutable[1, 1] = 32769
        source.height = mutable
        reconstruction = build_zero_shift_reconstruction(
            source, ZeroShiftConfig(minimum_slice_coverage=0.90))
        summary = reconstruction.volume.summary()
        self.assertEqual(reconstruction.point_count, 59)
        self.assertEqual(summary["nonpositive_radius_point_count"], 1)
        self.assertFalse(summary["missing_values_interpolated"])
        emitted = np.concatenate([
            points for points, _colors in reconstruction.iter_point_blocks()
        ])
        self.assertEqual(emitted.shape[0], 59)
        self.assertTrue(np.all(np.hypot(emitted[:, 0], emitted[:, 1]) > 0.0))
        cloud_filter = reconstruction.metadata()["cloud_filter"]
        self.assertEqual(cloud_filter["excluded_nonpositive_radius_points"], 0)
        self.assertEqual(cloud_filter["retained_nonpositive_radius_points"], 1)

    def test_streamed_ply_round_trip_is_hash_verified_and_deterministic(self):
        source = synthetic_source(8.0 + np.arange(40) / 20.0, x_points=5)
        reconstruction = build_zero_shift_reconstruction(
            source, ZeroShiftConfig(profile_block_size=7))
        with tempfile.TemporaryDirectory() as temporary_directory:
            first_path = Path(temporary_directory) / "first.ply"
            second_path = Path(temporary_directory) / "second.ply"
            first = write_rotational_ply(first_path, reconstruction)
            second = write_rotational_ply(second_path, reconstruction)
            verified = verify_rotational_ply(first_path, first, read_block_points=11)
        self.assertTrue(verified["verified"])
        self.assertEqual(first["content_sha256"], second["content_sha256"])
        self.assertEqual(first["point_count"], reconstruction.point_count)

    def test_saved_reconstruction_cloud_has_cleanup_sidecar(self):
        reconstruction = build_zero_shift_reconstruction(
            synthetic_source(np.full(12, 4.0), x_points=4))
        with tempfile.TemporaryDirectory() as temporary_directory:
            output = Path(temporary_directory) / "result"
            save_reconstruction_artifacts(reconstruction, output)
            cloud = output / "rotational_cloud_zero_shift.ply"
            sidecar = json.loads(
                cloud.with_suffix(".json").read_text(encoding="utf-8"))
        self.assertEqual(sidecar["kind"], "rotational_point_cloud")
        self.assertEqual(sidecar["point_count"], reconstruction.point_count)
        self.assertEqual(sidecar["cleanup_history"], [])
        self.assertEqual(len(sidecar["bounds"]["minimum"]), 3)

    def test_phase3_loader_checks_exact_authoritative_slice(self):
        source = synthetic_source(np.full(12, 4.0), x_points=4)
        session = RotationScanSession(
            height=source.height.copy(),
            luminance=source.luminance.copy(),
            trigger_counts=source.trigger_counts.copy(),
            encoder_counts=source.encoder_counts.copy(),
            timer_counts=source.timer_counts.copy(),
            z_phase_flags=source.z_phase_flags.copy(),
            metadata={
                "complete": True,
                "profile_metadata": source.session_metadata["profile_metadata"],
            },
        )
        with tempfile.TemporaryDirectory() as temporary_directory:
            session_directory = session.save(Path(temporary_directory), "session")
            overlap_directory = session_directory / "phase3_overlap"
            overlap_directory.mkdir()
            np.savez_compressed(
                overlap_directory / "one_revolution.npz",
                height=source.height,
                luminance=source.luminance,
                trigger_counts=source.trigger_counts,
                encoder_counts=source.encoder_counts,
                timer_counts_0_1_ms=source.timer_counts,
                z_phase_flags=source.z_phase_flags,
            )
            metadata = {
                "artifact": "one_revolution_raw_slice",
                "source_session": str(session_directory),
                "source_raw_content_sha256": session.content_sha256(),
                "source_start_profile": 0,
                "source_stop_profile_exclusive": 12,
                "profile_count": 12,
                "raw_values_preserved": True,
                "overlap_result": {
                    "accepted": True,
                    "roi_start_x": 0,
                    "roi_stop_x_exclusive": 4,
                    "metrics": {"detailed_best_shift": {}},
                },
            }
            (overlap_directory / "one_revolution_metadata.json").write_text(
                json.dumps(metadata), encoding="utf-8")
            loaded = load_phase3_revolution(overlap_directory)
        self.assertEqual(loaded.profile_count, 12)
        self.assertFalse(loaded.height.flags.writeable)

    def test_static_review_is_created_from_display_only_sample(self):
        reconstruction = build_zero_shift_reconstruction(
            synthetic_source(10.0 + np.sin(np.linspace(0, 2 * np.pi, 80,
                                                       endpoint=False)),
                             x_points=10))
        with tempfile.TemporaryDirectory() as temporary_directory:
            output = Path(temporary_directory) / "review.png"
            render_reconstruction_review(
                reconstruction, output, maximum_preview_points=500)
            size = output.stat().st_size
        self.assertGreater(size, 1_000)


if __name__ == "__main__":
    unittest.main()
