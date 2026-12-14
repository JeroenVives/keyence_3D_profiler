#!/usr/bin/env python
"""Physically reconstruct and recenter an eccentric cylinder (Phase 4bis)."""

from __future__ import annotations

import argparse
import math
from dataclasses import asdict
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np

from cylinder_offset import (
    angular_unit_vectors,
    estimate_reference_axis_coordinate,
    fit_eccentric_known_cylinder,
    predicted_circle_radius,
    save_metadata,
    scanner_plane_images,
    write_recentered_measured_cloud,
)
from reconstruction import load_phase3_revolution


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("reference_session", type=Path)
    parser.add_argument("target_session", type=Path)
    parser.add_argument("--diameter-mm", type=float, required=True)
    parser.add_argument("--reference-tilt-degrees", type=float, default=0.0)
    parser.add_argument("--target-tilt-degrees", type=float, default=0.0)
    parser.add_argument(
        "--rotation-direction",
        choices=("clockwise", "counter-clockwise"),
        default="clockwise",
        help="Physical table direction viewed from above (validated: clockwise)",
    )
    parser.add_argument("--output-directory", type=Path, required=True)
    parser.add_argument("--skip-cloud", action="store_true")
    return parser


def run(arguments: argparse.Namespace) -> int:
    if arguments.diameter_mm <= 0:
        raise ValueError("diameter must be positive")
    radius_mm = arguments.diameter_mm / 2.0
    reference = load_phase3_revolution(arguments.reference_session)
    target = load_phase3_revolution(arguments.target_session)
    reference_radius, _, _, _, _ = scanner_plane_images(
        reference, arguments.reference_tilt_degrees)
    calibration = estimate_reference_axis_coordinate(reference_radius, radius_mm)
    target_radius, target_height, target_valid, _, _ = scanner_plane_images(
        target, arguments.target_tilt_degrees)
    corrected_radius = calibration["axis_coordinate_mm"] - target_radius
    lower = int(round(0.10 * (corrected_radius.shape[1] - 1)))
    upper = int(round(0.90 * (corrected_radius.shape[1] - 1))) + 1
    representative = np.nanmedian(corrected_radius[:, lower:upper], axis=1)
    fit = fit_eccentric_known_cylinder(
        representative, radius_mm,
        rotation_direction=arguments.rotation_direction)
    fit = type(fit)(
        **{**asdict(fit),
           "axis_coordinate_mm": calibration["axis_coordinate_mm"]})

    output = arguments.output_directory.resolve()
    output.mkdir(parents=True, exist_ok=False)
    finite_height = target_height[np.isfinite(target_height)]
    height_span_mm = float(np.max(finite_height) - np.min(finite_height))
    known_geometry_volume_mm3 = math.pi * radius_mm**2 * height_span_mm
    positive = target_valid & (corrected_radius > 0.0)
    positive_count = np.count_nonzero(positive, axis=0)
    polar_area_mm2 = np.divide(
        np.pi * np.where(
            positive, corrected_radius * corrected_radius, 0.0).sum(axis=0),
        positive_count,
        out=np.full(positive_count.shape, np.nan, dtype=np.float64),
        where=positive_count > 0,
    )
    core_area_mm2 = polar_area_mm2[lower:upper]
    measured_area_mm2 = float(np.nanmedian(core_area_mm2))
    measured_volume_mm3 = measured_area_mm2 * height_span_mm
    theta = 2.0 * np.pi * np.arange(target.profile_count) / target.profile_count
    predicted = predicted_circle_radius(
        theta, fit.center_x_mm, fit.center_y_mm, radius_mm,
        arguments.rotation_direction)
    residual = representative - predicted
    profile_supported = np.isfinite(residual) & (np.abs(residual) <= 1.00)

    cloud = None
    if not arguments.skip_cloud:
        cloud = write_recentered_measured_cloud(
            output / "recentered_measured_cylinder.ply",
            target, target_height, target_valid, corrected_radius, fit,
            arguments.rotation_direction)

    figure, axes = plt.subplots(2, 2, figsize=(16, 10), constrained_layout=True)
    degrees = np.degrees(theta)
    axes[0, 0].plot(degrees, representative, linewidth=1, label="measured")
    axes[0, 0].plot(degrees, predicted, linewidth=1.5, label="known-cylinder fit")
    axes[0, 0].scatter(
        degrees[profile_supported], representative[profile_supported], s=3,
        color="tab:green", label="within 1.00 mm of physical cylinder fit")
    axes[0, 0].set(xlabel="Table angle (deg)", ylabel="Radius from table axis (mm)",
                   title="Measured radial profile and fitted cylinder")
    axes[0, 0].legend()
    axes[0, 0].grid(alpha=0.25)

    measured_unit = angular_unit_vectors(theta, arguments.rotation_direction)
    measured_x = representative * measured_unit[:, 0]
    measured_y = representative * measured_unit[:, 1]
    axes[0, 1].scatter(measured_x, measured_y, s=3, color="0.75", label="all measured")
    axes[0, 1].scatter(
        measured_x[profile_supported], measured_y[profile_supported], s=5,
        color="tab:green", label="within 1 mm")
    circle = np.linspace(0, 2 * np.pi, 720)
    axes[0, 1].plot(
        fit.center_x_mm + radius_mm * np.cos(circle),
        fit.center_y_mm + radius_mm * np.sin(circle),
        color="tab:red", label="fitted 76 mm cylinder")
    axes[0, 1].plot(0, 0, "+", color="black", markersize=12, label="turntable axis")
    axes[0, 1].plot(fit.center_x_mm, fit.center_y_mm, "x", color="tab:red",
                    markersize=10, label="cylinder centre")
    axes[0, 1].set_aspect("equal", adjustable="datalim")
    axes[0, 1].set(xlabel="Turntable X (mm)", ylabel="Turntable Y (mm)",
                   title="Before product recentering")
    axes[0, 1].legend()
    axes[0, 1].grid(alpha=0.25)

    axes[1, 0].plot(degrees, residual, linewidth=1)
    axes[1, 0].axhline(1.0, color="tab:red", linestyle="--")
    axes[1, 0].axhline(-1.0, color="tab:red", linestyle="--")
    axes[1, 0].set(xlabel="Table angle (deg)", ylabel="Measured - model radius (mm)",
                   title="Physical forward-model residual (no points filled)")
    axes[1, 0].grid(alpha=0.25)

    axes[1, 1].axis("off")
    axes[1, 1].text(
        0.03, 0.95,
        "PHASE 4bis — PHYSICAL ECCENTRIC-CYLINDER FIT\n\n"
        f"Turntable: {arguments.rotation_direction} viewed from above\n"
        f"Axis coordinate in -scanner-Z frame: {fit.axis_coordinate_mm:.3f} mm\n"
        "Physical radius = axis coordinate - scanner depth\n"
        f"Estimated product offset: {fit.eccentricity_mm:.3f} mm\n"
        f"Axis clearance inside R=38 mm: {fit.axis_clearance_mm:.3f} mm\n"
        f"Centre (turntable frame): ({fit.center_x_mm:.3f}, "
        f"{fit.center_y_mm:.3f}) mm\n"
        f"Profiles within 1 mm: {np.count_nonzero(profile_supported)}/"
        f"{target.profile_count} ({100*np.mean(profile_supported):.1f}%)\n"
        f"Measured full height: {height_span_mm:.3f} mm\n"
        f"Measured robust polar volume: {measured_volume_mm3/1000:.3f} mL\n"
        f"R=38 mm reference volume: {known_geometry_volume_mm3/1000:.3f} mL\n\n"
        "All cloud points are measurements; none are synthesized.\n"
        "The known diameter calibrates the axis and constrains the centre fit.",
        va="top", family="monospace", fontsize=12)
    review = output / "cylinder_offset_review.png"
    figure.savefig(review, dpi=150)
    plt.close(figure)

    metadata = {
        "schema_version": 3,
        "phase": "4bis_physical_eccentric_cylinder",
        "calibration_status": "reference_object_estimate",
        "trusted_dimension_free_volume": False,
        "turntable_rotation": {
            "direction": arguments.rotation_direction,
            "viewpoint": "viewed from above",
            "used_in_angular_transform": True,
        },
        "reference_session": str(reference.source_session_directory),
        "target_session": str(target.source_session_directory),
        "source_raw_content_sha256": target.source_raw_content_sha256,
        "known_product_model": {
            "shape": "cylinder",
            "diameter_mm": arguments.diameter_mm,
            "radius_mm": radius_mm,
            "used_to_calibrate_axis_and_constrain_center_fit": True,
            "used_to_replace_measured_cloud_points": False,
        },
        "machine_radial_calibration": calibration,
        "eccentricity_fit": asdict(fit),
        "direct_support": {
            "profile_match_threshold_mm": 1.00,
            "profile_count": int(np.count_nonzero(profile_supported)),
            "profile_percent": float(100.0 * np.mean(profile_supported)),
            "all_cloud_points_are_measurements": True,
        },
        "volume": {
            "height_span_mm": height_span_mm,
            "measured_robust_polar_area_mm2": measured_area_mm2,
            "measured_robust_volume_mm3": measured_volume_mm3,
            "measured_robust_volume_ml": measured_volume_mm3 / 1000.0,
            "known_radius_volume_mm3": known_geometry_volume_mm3,
            "known_radius_volume_ml": known_geometry_volume_mm3 / 1000.0,
            "measured_method": (
                "median polar area over central 10-90% height times full "
                "measured height span"),
            "reference_method": "pi * known_radius_mm^2 * measured_height_span_mm",
        },
        "cloud": cloud,
        "review": str(review),
    }
    save_metadata(output / "cylinder_offset_metadata.json", metadata)
    print(f"Axis coordinate in -scanner-Z frame: {fit.axis_coordinate_mm:.3f} mm")
    print(
        f"Estimated eccentricity: {fit.eccentricity_mm:.3f} mm; "
        f"axis clearance: {fit.axis_clearance_mm:.3f} mm")
    print(
        f"Within 1 mm of fit: {np.count_nonzero(profile_supported)}/"
        f"{target.profile_count} profiles ({100*np.mean(profile_supported):.1f}%)")
    print(f"Measured robust polar volume: {measured_volume_mm3/1000.0:.3f} mL")
    print(
        f"Known-radius reference volume: "
        f"{known_geometry_volume_mm3/1000.0:.3f} mL")
    print(f"Artifacts: {output}")
    return 0


def main() -> int:
    parser = build_parser()
    try:
        return run(parser.parse_args())
    except Exception as error:
        parser.error(str(error))
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
