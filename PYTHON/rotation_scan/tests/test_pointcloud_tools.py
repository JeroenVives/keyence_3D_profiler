import sys
import tempfile
import unittest
from pathlib import Path

import numpy as np


MODULE_DIR = Path(__file__).resolve().parents[1]
if str(MODULE_DIR) not in sys.path:
    sys.path.insert(0, str(MODULE_DIR))

from pointcloud_tools import (
    build_flat_point_cloud,
    crop_box,
    flat_cloud_selection_mask,
    read_point_cloud,
    save_point_cloud,
)
from scan_data import RotationScanSession


def example_session() -> RotationScanSession:
    return RotationScanSession(
        height=np.asarray([
            [32768, 0, 32778],
            [32770, 32773, 0],
        ], dtype=np.uint16),
        luminance=np.asarray([
            [0, 500, 1023],
            [512, 256, 0],
        ], dtype=np.uint16),
        trigger_counts=np.asarray([1, 2], dtype=np.uint32),
        encoder_counts=np.asarray([0, 0], dtype=np.int32),
        timer_counts=np.asarray([100, 600], dtype=np.uint32),
        z_phase_flags=np.asarray([False, False]),
        metadata={
            "acquisition_window": {
                "start_profile_index": 0,
                "stop_profile_index_exclusive": 2,
            },
            "profile_metadata": {
                "x_start_mm": -1.0,
                "x_pitch_mm": 0.5,
                "z_unit_mm": 0.1,
            },
        },
    ).validate()


class PointCloudToolsTests(unittest.TestCase):
    def test_flat_conversion_preserves_every_valid_point(self):
        cloud = build_flat_point_cloud(example_session(), "example")
        self.assertEqual(cloud.point_count, 4)
        np.testing.assert_allclose(cloud.points, [
            [-1.0, 0.0, 0.0],
            [0.0, 0.0, 1.0],
            [-1.0, 1.0, 0.2],
            [-0.5, 1.0, 0.5],
        ])
        np.testing.assert_array_equal(cloud.colors[:, 0], [0, 255, 128, 64])
        self.assertTrue(cloud.metadata["raw_points_preserved"])
        self.assertFalse(cloud.metadata["interpolation_applied"])

    def test_cleanup_is_derived_and_records_history(self):
        source = build_flat_point_cloud(example_session(), "example")
        source_points = source.points.copy()
        cleaned = crop_box(source, [-1.1, -0.1, -0.1], [-0.9, 1.1, 0.3])
        self.assertEqual(cleaned.point_count, 2)
        self.assertEqual(cleaned.cleanup_history[-1]["operation"], "box_crop")
        self.assertEqual(cleaned.cleanup_history[-1]["input_points"], 4)
        np.testing.assert_array_equal(source.points, source_points)

    def test_preview_downsampling_does_not_change_source(self):
        source = build_flat_point_cloud(example_session(), "example")
        preview = source.preview_copy(max_points=2)
        self.assertEqual(source.point_count, 4)
        self.assertEqual(preview.point_count, 2)
        self.assertTrue(preview.metadata["preview"]["display_only_downsampling"])

    def test_cleaned_flat_cloud_maps_back_to_raw_selection(self):
        session = example_session()
        with tempfile.TemporaryDirectory() as temporary_directory:
            root = Path(temporary_directory)
            source_path = root / "flat.ply"
            save_point_cloud(
                source_path, build_flat_point_cloud(session, "example"))
            source = read_point_cloud(source_path)
            cleaned = crop_box(
                source, [-1.1, -0.1, -0.1], [-0.9, 1.1, 0.3])
            cleaned_path = root / "cleaned.ply"
            save_point_cloud(cleaned_path, cleaned)
            loaded = read_point_cloud(cleaned_path)
            mask, provenance = flat_cloud_selection_mask(session, loaded)
        np.testing.assert_array_equal(mask, [
            [True, False, False],
            [True, False, False],
        ])
        self.assertEqual(provenance["selected_point_count"], 2)
        self.assertEqual(provenance["cleanup_step_count"], 1)
        self.assertTrue(provenance["raw_measurements_used_for_detection"])

    def test_ply_and_pcd_roundtrip_preserve_geometry_and_colors(self):
        cloud = build_flat_point_cloud(example_session(), "example")
        with tempfile.TemporaryDirectory() as temporary_directory:
            for extension in (".ply", ".pcd"):
                path = Path(temporary_directory) / f"cloud{extension}"
                save_point_cloud(path, cloud, chunk_size=2)
                loaded = read_point_cloud(path)
                np.testing.assert_allclose(loaded.points, cloud.points, atol=1e-6)
                np.testing.assert_array_equal(loaded.colors, cloud.colors)
                self.assertEqual(loaded.point_count, cloud.point_count)
                self.assertEqual(
                    loaded.metadata["coordinate_convention"]["y"],
                    "profile_index_in_requested_window",
                )
                self.assertEqual(loaded.metadata["bounds"]["minimum"], [-1.0, 0.0, 0.0])


if __name__ == "__main__":
    unittest.main()
