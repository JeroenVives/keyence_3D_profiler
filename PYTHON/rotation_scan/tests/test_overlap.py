import json
import sys
import tempfile
import unittest
from dataclasses import replace
from pathlib import Path

import numpy as np


MODULE_DIR = Path(__file__).resolve().parents[1]
if str(MODULE_DIR) not in sys.path:
    sys.path.insert(0, str(MODULE_DIR))

from overlap import OverlapConfig, detect_overlap, save_overlap_artifacts
from scan_data import RotationScanSession


def synthetic_session(
        profile_count: int = 340,
        true_period: int = 200,
        pattern_period: int | None = None,
        second_turn_x_shift: int = 1,
        phase_jitter_profiles: float = 0.0,
        random_seed: int = 7,
) -> RotationScanSession:
    rng = np.random.default_rng(random_seed)
    x_points = 96
    pattern_period = pattern_period or true_period
    x = np.arange(x_points, dtype=np.float64)[None, :]
    phase = (np.arange(pattern_period, dtype=np.float64)[:, None]
             / pattern_period * 2.0 * np.pi)
    base_light = (
        420.0
        + 120.0 * np.sin(phase * 3.0 + x / 9.0)
        + 75.0 * np.cos(phase * 7.0 - x / 17.0)
        + 45.0 * np.sin(phase * phase * 0.31 + x / 5.0))
    base_z_mm = (
        2.0 * np.sin(x / 21.0)
        + 0.7 * np.cos(phase * 2.0 + x / 31.0)
        + 0.25 * np.sin(phase * 5.0 - x / 13.0))
    light = np.empty((profile_count, x_points), dtype=np.float64)
    z_mm = np.empty_like(light)
    for index in range(profile_count):
        source = index % pattern_period
        if index >= true_period and phase_jitter_profiles:
            turn_offset = index - true_period
            jitter = int(np.rint(
                phase_jitter_profiles
                * np.sin(turn_offset / true_period * 4.0 * np.pi)))
            source = (source + jitter) % pattern_period
        light[index] = base_light[source]
        z_mm[index] = base_z_mm[source]
        if index >= true_period and second_turn_x_shift:
            light[index] = np.roll(light[index], second_turn_x_shift)
            z_mm[index] = np.roll(z_mm[index], second_turn_x_shift)
    light += rng.normal(0.0, 2.0, light.shape)
    z_mm += rng.normal(0.0, 0.008, z_mm.shape)
    raw_height = np.rint(z_mm / 0.008 + 32768.0).astype(np.uint16)
    missing = rng.random(raw_height.shape) < 0.01
    raw_height[missing] = 0
    light[missing] = 0
    luminance = np.clip(np.rint(light), 0, 65535).astype(np.uint16)
    frequency = 20.0
    return RotationScanSession(
        height=raw_height,
        luminance=luminance,
        trigger_counts=np.arange(profile_count, dtype=np.uint32),
        encoder_counts=np.zeros(profile_count, dtype=np.int32),
        timer_counts=np.arange(profile_count, dtype=np.uint32) * 500,
        z_phase_flags=np.zeros(profile_count, dtype=np.bool_),
        metadata={
            "acquisition": {"frequency_hz": frequency},
            "analysis": {"actual_frequency_hz": frequency},
            "acquisition_window": {
                "start_profile_index": 0,
                "stop_profile_index_exclusive": profile_count,
            },
            "profile_metadata": {"z_unit_mm": 0.008},
        },
    ).validate()


def test_config() -> OverlapConfig:
    return OverlapConfig(
        minimum_period_seconds=9.0,
        maximum_period_seconds=11.0,
        reference_window_profiles=60,
        signature_bins=16,
        minimum_roi_width_pixels=32,
        maximum_x_shift_pixels=2,
        minimum_common_valid_points=1_000,
    )


class OverlapTests(unittest.TestCase):
    def test_periodic_data_with_noise_missing_pixels_and_x_shift_is_recovered(self):
        analysis = detect_overlap(
            synthetic_session(phase_jitter_profiles=0.55), test_config())
        self.assertTrue(analysis.result.accepted, analysis.result.reason)
        self.assertEqual(analysis.result.period_profiles, 200)
        self.assertEqual(analysis.result.best_x_shift_pixels, 1)
        self.assertGreater(
            analysis.result.metrics[
                "binned_height_error_median_to_candidate_ratio"],
            1.0,
        )
        self.assertEqual(
            analysis.height_median_absolute_errors_mm.shape,
            analysis.candidate_lags.shape,
        )

    def test_non_periodic_data_is_rejected(self):
        session = synthetic_session(true_period=10_000)
        analysis = detect_overlap(session, test_config())
        self.assertFalse(analysis.result.accepted)

    def test_direct_raw_evidence_rescues_one_weak_gradient_subwindow(self):
        session = synthetic_session(phase_jitter_profiles=0.55)
        rng = np.random.default_rng(19)
        spatial_pattern = (
            500.0
            + 180.0 * np.sin(np.arange(session.x_points) / 7.0)
            + np.linspace(-90.0, 110.0, session.x_points))
        subwindow_profiles = 15
        reference = (
            spatial_pattern[None, :]
            + rng.normal(0.0, 2.0, (subwindow_profiles, session.x_points)))
        candidate = (
            np.roll(reference, 1, axis=1)
            + rng.normal(0.0, 4.0, reference.shape))
        session.luminance[:subwindow_profiles] = np.clip(
            np.rint(reference), 0, 65535).astype(np.uint16)
        session.luminance[200:200 + subwindow_profiles] = np.clip(
            np.rint(candidate), 0, 65535).astype(np.uint16)

        analysis = detect_overlap(
            session,
            replace(test_config(), local_lag_radius_profiles=1),
        )

        self.assertTrue(analysis.result.accepted, analysis.result.reason)
        first = analysis.result.metrics["subwindows"][0]
        self.assertFalse(first["gradient_verification_passed"])
        self.assertTrue(first["direct_verification_passed"])
        self.assertEqual(first["accepted_via"], "direct")

    def test_incomplete_turn_is_rejected_without_guessing(self):
        session = synthetic_session(profile_count=220)
        analysis = detect_overlap(session, test_config())
        self.assertFalse(analysis.result.accepted)
        self.assertIsNone(analysis.result.period_profiles)
        self.assertIn("capture ended", analysis.result.reason)

    def test_repeated_symmetric_pattern_is_ambiguous(self):
        session = synthetic_session(
            profile_count=340, true_period=200, pattern_period=100,
            second_turn_x_shift=0)
        config = OverlapConfig(
            minimum_period_seconds=4.0,
            maximum_period_seconds=11.0,
            reference_window_profiles=60,
            signature_bins=16,
            minimum_roi_width_pixels=32,
            minimum_common_valid_points=1_000,
        )
        analysis = detect_overlap(session, config)
        self.assertFalse(analysis.result.accepted)
        self.assertIn("competing periods", analysis.result.reason)

    def test_accepted_trim_is_exact_and_source_stays_unchanged(self):
        session = synthetic_session()
        source_hash = session.content_sha256()
        analysis = detect_overlap(session, test_config())
        with tempfile.TemporaryDirectory() as temporary_directory:
            output = Path(temporary_directory) / "phase3"
            save_overlap_artifacts(session, analysis, output, "synthetic")
            with np.load(output / "one_revolution.npz") as arrays:
                self.assertEqual(arrays["height"].shape[0], 200)
                np.testing.assert_array_equal(arrays["height"], session.height[:200])
            metadata = json.loads(
                (output / "one_revolution_metadata.json").read_text("utf-8"))
        self.assertEqual(metadata["source_raw_content_sha256"], source_hash)
        self.assertTrue(metadata["raw_values_preserved"])
        self.assertEqual(session.content_sha256(), source_hash)

    def test_absent_luminance_is_rejected_conservatively(self):
        session = synthetic_session()
        session.luminance = None
        analysis = detect_overlap(session, test_config())
        self.assertFalse(analysis.result.accepted)
        self.assertIn("luminance is absent", analysis.result.reason)

    def test_cleaned_cloud_mask_selects_samples_but_preserves_raw_trim(self):
        session = synthetic_session(phase_jitter_profiles=0.55)
        mask = np.zeros_like(session.height, dtype=np.bool_)
        mask[:, 8:88] = session.height[:, 8:88] != 0
        provenance = {
            "mode": "cleaned_flat_cloud_sample_mask",
            "selected_point_count": int(np.count_nonzero(mask)),
            "selected_fraction_of_raw_valid": (
                np.count_nonzero(mask) / np.count_nonzero(session.height)),
            "cleanup_step_count": 1,
        }
        source_hash = session.content_sha256()
        analysis = detect_overlap(
            session, test_config(),
            selection_mask=mask,
            selection_provenance=provenance)
        self.assertTrue(analysis.result.accepted, analysis.result.reason)
        self.assertEqual(analysis.result.period_profiles, 200)
        self.assertEqual(
            analysis.result.selection_provenance["mode"],
            "cleaned_flat_cloud_sample_mask")
        with tempfile.TemporaryDirectory() as temporary_directory:
            output = Path(temporary_directory) / "phase3"
            save_overlap_artifacts(session, analysis, output, "synthetic")
            with np.load(output / "overlap_diagnostics.npz") as arrays:
                np.testing.assert_array_equal(
                    arrays["cleaned_cloud_selection_mask"], mask)
                self.assertIn(
                    "height_median_absolute_errors_mm", arrays.files)
            with np.load(output / "one_revolution.npz") as arrays:
                np.testing.assert_array_equal(
                    arrays["height"], session.height[:200])
        self.assertEqual(session.content_sha256(), source_hash)


if __name__ == "__main__":
    unittest.main()
