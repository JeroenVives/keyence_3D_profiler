"""Known-cylinder calibration and eccentricity experiment for Phase 4bis."""

from __future__ import annotations

import hashlib
import json
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import numpy as np

from reconstruction import (
    PLY_VERTEX_DTYPE,
    RevolutionSource,
    ZeroShiftConfig,
    transform_scanner_plane,
)


@dataclass(frozen=True)
class CylinderOffsetFit:
    axis_coordinate_mm: float
    center_x_mm: float
    center_y_mm: float
    eccentricity_mm: float
    axis_clearance_mm: float
    radius_mm: float
    inlier_profile_count: int
    profile_count: int
    inlier_fraction: float
    inlier_residual_median_mm: float
    inlier_residual_p95_mm: float
    angular_bins_with_inliers: int
    angular_bin_count: int


def angular_unit_vectors(
        theta: np.ndarray,
        rotation_direction: str = "clockwise",
) -> np.ndarray:
    """Return radial unit vectors for table motion viewed from above."""

    if rotation_direction not in ("clockwise", "counter-clockwise"):
        raise ValueError(
            "rotation direction must be clockwise or counter-clockwise")
    x_sign = -1.0 if rotation_direction == "clockwise" else 1.0
    return np.column_stack((x_sign * np.sin(theta), np.cos(theta)))


def scanner_plane_images(
        source: RevolutionSource,
        scanner_tilt_degrees: float = 0.0,
) -> tuple[np.ndarray, np.ndarray, np.ndarray, int, int]:
    result = source.phase3_metadata["overlap_result"]
    start = int(result["roi_start_x"])
    stop = int(result["roi_stop_x_exclusive"])
    raw = source.height[:, start:stop]
    valid = raw != 0
    profile = source.session_metadata["profile_metadata"]
    scanner_x = (
        float(profile["x_start_mm"])
        + np.arange(start, stop, dtype=np.float64)
        * float(profile["x_pitch_mm"]))
    scanner_z = (
        raw.astype(np.float64) - 32768.0) * float(profile["z_unit_mm"])
    radius, height = transform_scanner_plane(
        scanner_x[None, :], scanner_z,
        ZeroShiftConfig(scanner_tilt_degrees=scanner_tilt_degrees))
    radius[~valid] = np.nan
    height[~valid] = np.nan
    return radius, height, valid, start, stop


def estimate_reference_axis_coordinate(
        radius_image: np.ndarray,
        known_radius_mm: float,
        minimum_coverage: float = 0.90,
) -> dict[str, float | int]:
    """Locate the axis in the signed scanner-depth coordinate.

    ``radius_image`` is the existing outward-oriented scanner value ``s``.
    Physics requires the surface radius from the turntable axis to be
    ``q = axis_coordinate - s``. This subtraction is essential: adding an
    offset retains the wrong depth orientation for an eccentric object.
    """

    if known_radius_mm <= 0:
        raise ValueError("known radius must be positive")
    image = np.asarray(radius_image, dtype=np.float64)
    estimates: list[float] = []
    for column in range(image.shape[1]):
        values = image[:, column]
        values = values[np.isfinite(values)]
        if values.size < minimum_coverage * image.shape[0]:
            continue
        variance = float(np.var(values))
        if variance >= known_radius_mm**2:
            continue
        # For a circular cross-section enclosing the origin, mean(q^2) = R^2
        # and q = axis_coordinate - measured_scanner_coordinate.
        estimates.append(
            float(np.mean(values))
            + math.sqrt(known_radius_mm**2 - variance))
    if not estimates:
        raise ValueError("reference scan has no eligible cylinder sections")
    array = np.asarray(estimates)
    return {
        "axis_coordinate_mm": float(np.median(array)),
        "physical_radius_formula": (
            "axis_coordinate_mm - outward_oriented_scanner_depth_mm"),
        "section_p10_mm": float(np.percentile(array, 10.0)),
        "section_p90_mm": float(np.percentile(array, 90.0)),
        "eligible_section_count": int(array.size),
    }


def predicted_circle_radius(
        theta: np.ndarray,
        center_x_mm: float,
        center_y_mm: float,
        radius_mm: float,
        rotation_direction: str = "clockwise",
) -> np.ndarray:
    """Return the positive ray/circle intersection for each table angle."""

    unit = angular_unit_vectors(theta, rotation_direction)
    center = np.asarray([center_x_mm, center_y_mm], dtype=np.float64)
    eccentricity_squared = float(center @ center)
    if eccentricity_squared >= radius_mm**2:
        raise ValueError("fitted rotation axis is not inside the known cylinder")
    projection = unit @ center
    return projection + np.sqrt(
        radius_mm**2 - eccentricity_squared + projection**2)


def _refine_known_circle(
        points: np.ndarray,
        center: np.ndarray,
        radius_mm: float,
) -> tuple[np.ndarray, np.ndarray]:
    for _ in range(100):
        delta = points - center
        distance = np.linalg.norm(delta, axis=1)
        error = distance - radius_mm
        median = float(np.median(error))
        scale = max(
            0.02,
            1.4826 * float(np.median(np.abs(error - median))))
        weights = np.minimum(
            1.0, 1.5 * scale / np.maximum(np.abs(error), 1e-12))
        jacobian = -delta / distance[:, None]
        step = np.linalg.lstsq(
            jacobian * weights[:, None], -error * weights, rcond=None)[0]
        center = center + step
        if np.linalg.norm(step) < 1e-10:
            break
    residual = np.abs(np.linalg.norm(points - center, axis=1) - radius_mm)
    return center, residual


def fit_eccentric_known_cylinder(
        corrected_profile_radius: np.ndarray,
        radius_mm: float,
        *,
        residual_threshold_mm: float = 1.0,
        rotation_direction: str = "clockwise",
) -> CylinderOffsetFit:
    """Fit the physical polar points to one fixed-radius cylinder section."""

    q = np.asarray(corrected_profile_radius, dtype=np.float64).reshape(-1)
    theta = 2.0 * np.pi * np.arange(q.size, dtype=np.float64) / q.size
    finite = np.isfinite(q) & (q > 0.0)
    theta_used = theta[finite]
    q_used = q[finite]
    points = q_used[:, None] * angular_unit_vectors(
        theta_used, rotation_direction)
    if points.shape[0] < 3:
        raise ValueError("too few valid profiles to fit cylinder eccentricity")
    design = np.column_stack((points, np.ones(points.shape[0])))
    d, e, f = np.linalg.lstsq(
        design, -np.sum(points * points, axis=1), rcond=None)[0]
    center, residual = _refine_known_circle(
        points, np.asarray([-d / 2.0, -e / 2.0]), radius_mm)
    inliers = residual <= residual_threshold_mm
    eccentricity = float(np.linalg.norm(center))
    bins = 72
    occupied = int(np.count_nonzero(np.histogram(
        theta_used[inliers], bins=bins, range=(0.0, 2.0 * np.pi))[0]))
    return CylinderOffsetFit(
        axis_coordinate_mm=0.0,
        center_x_mm=float(center[0]),
        center_y_mm=float(center[1]),
        eccentricity_mm=eccentricity,
        axis_clearance_mm=float(radius_mm - eccentricity),
        radius_mm=float(radius_mm),
        inlier_profile_count=int(np.count_nonzero(inliers)),
        profile_count=int(points.shape[0]),
        inlier_fraction=float(np.mean(inliers)),
        inlier_residual_median_mm=float(np.median(residual[inliers])),
        inlier_residual_p95_mm=float(np.percentile(residual[inliers], 95.0)),
        angular_bins_with_inliers=occupied,
        angular_bin_count=bins,
    )


def write_recentered_measured_cloud(
        path: Path,
        source: RevolutionSource,
        height_image: np.ndarray,
        valid: np.ndarray,
        measured_corrected_radius: np.ndarray,
        fit: CylinderOffsetFit,
        rotation_direction: str = "clockwise",
) -> dict[str, Any]:
    """Write the physically transformed measured cloud, recentered by the fit."""

    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    point_count = int(np.count_nonzero(valid))
    theta = 2.0 * np.pi * np.arange(source.profile_count) / source.profile_count
    header = (
        "ply\nformat binary_little_endian 1.0\n"
        "comment measured eccentric-cylinder reconstruction; physical radius "
        "equals axis coordinate minus scanner depth; product center removed\n"
        f"element vertex {point_count}\n"
        "property float x\nproperty float y\nproperty float z\n"
        "property uchar red\nproperty uchar green\nproperty uchar blue\n"
        "end_header\n"
    ).encode("ascii")
    digest = hashlib.sha256()
    with path.open("wb") as handle:
        handle.write(header)
        digest.update(header)
        for start in range(0, source.profile_count, 32):
            stop = min(start + 32, source.profile_count)
            local_valid = valid[start:stop]
            local_profile, local_column = np.nonzero(local_valid)
            if not local_profile.size:
                continue
            profile_index = local_profile + start
            q = measured_corrected_radius[
                start:stop][local_profile, local_column]
            unit = angular_unit_vectors(
                theta[profile_index], rotation_direction)
            unit_x = unit[:, 0]
            unit_y = unit[:, 1]
            vertices = np.empty(local_profile.size, dtype=PLY_VERTEX_DTYPE)
            vertices["x"] = (
                q * unit_x - fit.center_x_mm).astype(np.float32)
            vertices["y"] = (
                q * unit_y - fit.center_y_mm).astype(np.float32)
            vertices["z"] = height_image[
                start:stop][local_profile, local_column].astype(np.float32)
            if source.luminance is not None:
                result = source.phase3_metadata["overlap_result"]
                roi_start = int(result["roi_start_x"])
                roi_stop = int(result["roi_stop_x_exclusive"])
                light = source.luminance[
                    start:stop, roi_start:roi_stop][local_profile, local_column]
                gray = np.rint(
                    np.clip(light, 0, 1023) * (255.0 / 1023.0)
                ).astype(np.uint8)
                for channel in ("red", "green", "blue"):
                    vertices[channel] = gray
            else:
                vertices["red"] = 192
                vertices["green"] = 192
                vertices["blue"] = 192
            data = vertices.tobytes()
            handle.write(data)
            digest.update(data)
    return {
        "path": str(path),
        "point_count": point_count,
        "sha256": digest.hexdigest(),
        "all_points_are_transformed_measurements": True,
        "model_filled_point_count": 0,
    }


def save_metadata(path: Path, metadata: dict[str, Any]) -> None:
    with Path(path).open("w", encoding="utf-8") as handle:
        json.dump(metadata, handle, indent=2, allow_nan=False)
