#!/usr/bin/env python
"""Build and review a Phase 4 rotational reconstruction."""

from __future__ import annotations

import argparse
import json
import subprocess
import sys
from pathlib import Path

from cylinder_offset import (
    estimate_reference_axis_coordinate,
    scanner_plane_images,
)
from machine_calibration import load_machine_axis_calibration
from plot_reconstruction import render_reconstruction_review
from reconstruction import (
    ZeroShiftConfig,
    build_zero_shift_reconstruction,
    load_phase3_revolution,
    save_reconstruction_artifacts,
)


SCRIPT_DIR = Path(__file__).resolve().parent


def _unique_output_directory(overlap_directory: Path) -> Path:
    base = overlap_directory / "phase4_reconstruction"
    candidate = base
    suffix = 1
    while candidate.exists():
        candidate = overlap_directory / f"{base.name}_{suffix}"
        suffix += 1
    return candidate


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "source",
        type=Path,
        help=(
            "Accepted Phase 3 overlap directory or a session containing one; "
            "the newest accepted result is used"),
    )
    parser.add_argument("--output-directory", type=Path)
    parser.add_argument(
        "--surface-radial-sign",
        type=int,
        choices=(-1, 1),
        default=-1,
        help="Signed scanner-Z direction from the assumed axis toward the surface",
    )
    parser.add_argument(
        "--axis-height-sign",
        type=int,
        choices=(-1, 1),
        default=1,
        help="Scanner-X sign mapped to upward object Z (current mounting: +1)",
    )
    parser.add_argument(
        "--rotation-direction",
        choices=("clockwise", "counter-clockwise"),
        default="clockwise",
        help="Physical table direction viewed from above (validated: clockwise)",
    )
    parser.add_argument(
        "--scanner-tilt-degrees",
        type=float,
        default=0.0,
        help="Signed in-plane scanner tilt correction; current straight mount is 0",
    )
    parser.add_argument(
        "--mounting-preset",
        help="Human-readable mounting preset selected by the operator",
    )
    axis = parser.add_mutually_exclusive_group()
    axis.add_argument(
        "--axis-coordinate-mm",
        type=float,
        help=(
            "Operator-estimated turntable-axis coordinate in the processed "
            "scanner-depth frame; physical radius = coordinate - scanner depth"),
    )
    axis.add_argument(
        "--axis-reference-session",
        type=Path,
        help="Accepted reference-cylinder Phase 3 result or containing session",
    )
    axis.add_argument(
        "--physical-axis-calibration",
        type=Path,
        help=(
            "Machine calibration that converts the current repeatable "
            "scanner-housing-to-axis distance into processed axis depth"),
    )
    parser.add_argument(
        "--axis-reference-diameter-mm",
        type=float,
        help="Known outside diameter of --axis-reference-session",
    )
    parser.add_argument(
        "--axis-reference-tilt-degrees",
        type=float,
        default=0.0,
        help="Mounting tilt used for the reference-cylinder scan",
    )
    parser.add_argument(
        "--axis-reference-mounting-preset",
        help="Human-readable mounting preset used for the reference scan",
    )
    parser.add_argument(
        "--estimated-sensor-axis-distance-mm",
        type=float,
        help=(
            "Physical sensor-housing-to-turntable-centre distance; used for "
            "geometry only with --physical-axis-calibration, otherwise "
            "recorded for comparison"),
    )
    parser.add_argument(
        "--validation-reference-radius-mm",
        type=float,
        help=(
            "Comparison-only known radius; recorded but never used to alter "
            "geometry or calibration"),
    )
    parser.add_argument("--minimum-slice-coverage", type=float, default=0.90)
    parser.add_argument("--roi-start", type=int)
    parser.add_argument("--roi-stop", type=int)
    parser.add_argument("--profile-block-size", type=int, default=32)
    parser.add_argument(
        "--skip-cloud",
        action="store_true",
        help="Create metrics/review only, without the full-resolution PLY",
    )
    parser.add_argument(
        "--review-max-points", type=int, default=80_000,
        help="Maximum display-only points in the static diagnostic",
    )
    parser.add_argument(
        "--preview",
        action="store_true",
        help="Open the saved PLY in the existing isolated Open3D preview process",
    )
    parser.add_argument(
        "--preview-max-points",
        type=int,
        default=1_000_000,
        help="Display-only point limit for --preview",
    )
    parser.add_argument(
        "--preview-point-size",
        type=float,
        default=2.0,
        help="Display point size for --preview",
    )
    return parser


def run(arguments: argparse.Namespace) -> int:
    if arguments.preview_max_points < 1:
        raise ValueError("preview maximum points must be at least 1")
    if arguments.preview_point_size <= 0:
        raise ValueError("preview point size must be positive")
    source = load_phase3_revolution(arguments.source)
    if ((arguments.axis_reference_session is None)
            != (arguments.axis_reference_diameter_mm is None)):
        raise ValueError(
            "axis reference session and diameter must be supplied together")
    axis_coordinate = arguments.axis_coordinate_mm
    axis_source = "operator_estimate" if axis_coordinate is not None else "not_provided"
    axis_reference_session = None
    axis_reference_diameter = None
    calibration = None
    physical_calibration = None
    reference = None
    mounting_preset = arguments.mounting_preset
    if arguments.axis_reference_session is not None:
        reference = load_phase3_revolution(arguments.axis_reference_session)
        reference_depth, _, _, _, _ = scanner_plane_images(
            reference, arguments.axis_reference_tilt_degrees)
        calibration = estimate_reference_axis_coordinate(
            reference_depth, arguments.axis_reference_diameter_mm / 2.0)
        axis_coordinate = float(calibration["axis_coordinate_mm"])
        axis_source = "known_cylinder_reference"
        axis_reference_session = str(reference.overlap_directory)
        axis_reference_diameter = float(arguments.axis_reference_diameter_mm)
    if arguments.physical_axis_calibration is not None:
        if arguments.estimated_sensor_axis_distance_mm is None:
            raise ValueError(
                "physical-axis calibration requires the current physical "
                "housing-to-centre distance")
        physical_calibration_file = load_machine_axis_calibration(
            arguments.physical_axis_calibration)
        physical_calibration_file.validate_session_identity(
            source.session_metadata)
        geometry_settings_validation = (
            physical_calibration_file.validate_geometry_settings(
                source.session_metadata))
        if mounting_preset is None:
            mounting_preset = physical_calibration_file.mounting_preset
        axis_coordinate = physical_calibration_file.processed_axis_coordinate(
            arguments.estimated_sensor_axis_distance_mm,
            mounting_preset,
            arguments.scanner_tilt_degrees,
        )
        axis_source = "physical_distance_calibration"
        physical_calibration = physical_calibration_file.provenance(
            arguments.estimated_sensor_axis_distance_mm)
        physical_calibration["geometry_settings_validation"] = (
            geometry_settings_validation)
        physical_calibration["resolved_processed_axis_coordinate_mm"] = (
            axis_coordinate)
    config = ZeroShiftConfig(
        surface_radial_sign=arguments.surface_radial_sign,
        axis_height_sign=arguments.axis_height_sign,
        rotation_direction=arguments.rotation_direction,
        scanner_tilt_degrees=arguments.scanner_tilt_degrees,
        mounting_preset=mounting_preset,
        axis_coordinate_mm=axis_coordinate,
        axis_coordinate_source=axis_source,
        axis_reference_session=axis_reference_session,
        axis_reference_diameter_mm=axis_reference_diameter,
        axis_reference_mounting_preset=(
            arguments.axis_reference_mounting_preset),
        estimated_sensor_to_axis_distance_mm=(
            arguments.estimated_sensor_axis_distance_mm),
        physical_axis_calibration=physical_calibration,
        validation_reference_radius_mm=(
            arguments.validation_reference_radius_mm),
        minimum_slice_coverage=arguments.minimum_slice_coverage,
        roi_start_x=arguments.roi_start,
        roi_stop_x_exclusive=arguments.roi_stop,
        profile_block_size=arguments.profile_block_size,
    )
    reconstruction = build_zero_shift_reconstruction(source, config)
    output = (
        arguments.output_directory.resolve()
        if arguments.output_directory is not None
        else _unique_output_directory(source.overlap_directory))
    print(
        f"Reconstructing {source.profile_count:,} profiles and "
        f"{reconstruction.point_count:,} valid ROI points")
    save_reconstruction_artifacts(
        reconstruction, output, write_cloud=not arguments.skip_cloud)
    metadata_path = output / "reconstruction_metadata.json"
    if calibration is not None and reference is not None:
        metadata = json.loads(metadata_path.read_text(encoding="utf-8"))
        metadata["axis_calibration_evidence"] = {
            **calibration,
            "method": "known cylinder polar second-moment identity",
            "reference_overlap_directory": str(reference.overlap_directory),
            "reference_session": str(reference.source_session_directory),
            "reference_raw_content_sha256": reference.source_raw_content_sha256,
            "reference_revolution_content_sha256": (
                reference.revolution_content_sha256),
            "known_reference_diameter_mm": axis_reference_diameter,
            "reference_tilt_degrees": arguments.axis_reference_tilt_degrees,
            "reference_mounting_preset": (
                arguments.axis_reference_mounting_preset),
            "product_dimensions_used_for_target_geometry": False,
        }
        temporary = metadata_path.with_suffix(".json.tmp")
        with temporary.open("w", encoding="utf-8") as handle:
            json.dump(metadata, handle, indent=2, allow_nan=False)
            handle.write("\n")
        temporary.replace(metadata_path)
    review = render_reconstruction_review(
        reconstruction,
        output / "reconstruction_review.png",
        maximum_preview_points=arguments.review_max_points,
    )
    metadata = json.loads(metadata_path.read_text(encoding="utf-8"))
    volume = metadata["volume"]
    if axis_coordinate is None:
        print("Calibration status: ASSUMED (radial_shift_mm=0)")
    else:
        print(
            f"Calibration status: AXIS-ANCHORED PROVISIONAL; "
            f"axis coordinate {axis_coordinate:.6f} mm ({axis_source})")
        if calibration is not None:
            print(
                "Reference sections: "
                f"{calibration['eligible_section_count']}; "
                f"p10-p90 {calibration['section_p10_mm']:.6f}-"
                f"{calibration['section_p90_mm']:.6f} mm")
    if volume["provisional_volume_cm3"] is None:
        print("Provisional volume: unavailable (insufficient eligible slices)")
    else:
        print(
            f"Provisional volume: {volume['provisional_volume_cm3']:.3f} cm^3 / mL")
    print(
        f"Eligible slices: {volume['eligible_slice_count']}/"
        f"{volume['total_slice_count']} "
        f"({volume['eligible_slice_percent']:.2f}%)")
    reference = metadata.get("validation_reference")
    if reference is not None:
        observed = reference["observed_zero_shift_equivalent_radius_mm"]
        if observed is None:
            print("Reference-radius comparison: unavailable")
        else:
            print(
                "Reference-radius comparison only: "
                f"{observed:.3f} mm observed vs "
                f"{reference['provided_reference_radius_mm']:.3f} mm provided; "
                f"difference "
                f"{reference['difference_observed_minus_reference_mm']:+.3f} mm "
                f"({reference['difference_percent_of_reference']:+.2f}%)")
    print(f"Review: {review}")
    print(f"Artifacts: {output}")
    if arguments.preview:
        cloud_candidates = sorted(output.glob("rotational_cloud*.ply"))
        cloud = cloud_candidates[-1] if cloud_candidates else output / "missing.ply"
        if not cloud.is_file():
            raise ValueError("--preview cannot be combined with --skip-cloud")
        subprocess.Popen(
            [
                sys.executable,
                str(SCRIPT_DIR / "pointcloud_preview.py"),
                str(cloud),
                "--max-points", str(arguments.preview_max_points),
                "--point-size", str(arguments.preview_point_size),
            ],
            cwd=str(SCRIPT_DIR),
        )
    print(json.dumps({
        "ok": True,
        "output": str(output),
        "point_count": reconstruction.point_count,
        "calibration_status": metadata["calibration_status"],
        "rotation_direction": arguments.rotation_direction,
        "axis_coordinate_mm": axis_coordinate,
        "volume_ml": volume["provisional_volume_ml"],
        "eligible_slice_percent": volume["eligible_slice_percent"],
        "review": str(review),
    }), flush=True)
    return 0


def main() -> int:
    parser = build_parser()
    try:
        return run(parser.parse_args())
    except Exception as error:
        print(json.dumps({
            "ok": False,
            "error": f"{type(error).__name__}: {error}",
        }), flush=True)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
