"""Static diagnostic review for a Phase 4 rotational reconstruction."""

from __future__ import annotations

from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np

from reconstruction import (
    ZeroShiftReconstruction,
    physical_radius_from_axis,
    transform_scanner_plane,
)


def select_cross_section_indices(
        eligible_slices: np.ndarray,
        fractions: tuple[float, ...] = (0.10, 0.50, 0.90),
) -> np.ndarray:
    """Select eligible slices nearest requested fractions of the full scan."""

    eligible = np.asarray(eligible_slices, dtype=np.bool_).reshape(-1)
    available = np.flatnonzero(eligible)
    if not available.size:
        return np.empty(0, dtype=np.int64)
    targets = np.asarray(fractions, dtype=np.float64) * max(eligible.size - 1, 0)
    chosen = [
        int(available[np.argmin(np.abs(available - target))])
        for target in targets
    ]
    return np.asarray(list(dict.fromkeys(chosen)), dtype=np.int64)


def render_reconstruction_review(
        reconstruction: ZeroShiftReconstruction,
        output: Path,
        maximum_preview_points: int = 80_000,
) -> Path:
    """Render the assumed geometry, cross-sections, coverage, and volume."""

    if maximum_preview_points < 1:
        raise ValueError("maximum preview points must be at least 1")
    source = reconstruction.source
    roi = slice(
        reconstruction.roi_start_x, reconstruction.roi_stop_x_exclusive)
    raw = source.height[:, roi]
    valid = raw != 0
    scanner_z = (
        raw.astype(np.float32) - 32768.0) * reconstruction.z_unit_mm
    scanner_x = (
        reconstruction.x_start_mm
        + np.arange(
            reconstruction.roi_start_x,
            reconstruction.roi_stop_x_exclusive,
            dtype=np.float32,
        ) * reconstruction.x_pitch_mm)
    scanner_depth, _corrected_height = transform_scanner_plane(
        scanner_x[None, :], scanner_z, reconstruction.config)
    signed_radius = physical_radius_from_axis(
        scanner_depth, reconstruction.config)
    signed_radius[~valid] = np.nan

    figure = plt.figure(figsize=(16, 11), constrained_layout=True)
    grid = figure.add_gridspec(2, 2, height_ratios=(1.05, 1.0))
    unwrapped_axis = figure.add_subplot(grid[0, 0])
    cloud_axis = figure.add_subplot(grid[0, 1], projection="3d")
    cross_axis = figure.add_subplot(grid[1, 0])
    coverage_axis = figure.add_subplot(grid[1, 1])

    x_values = reconstruction.volume.x_mm
    finite_radius = signed_radius[np.isfinite(signed_radius)]
    if finite_radius.size:
        radius_low, radius_high = np.percentile(finite_radius, (1.0, 99.0))
        if radius_high <= radius_low:
            radius_low, radius_high = float(radius_low - 1), float(radius_high + 1)
    else:
        radius_low, radius_high = -1.0, 1.0
    y_stride = max(1, int(np.ceil(source.profile_count / 1000)))
    x_stride = max(1, int(np.ceil(reconstruction.roi_width / 1000)))
    radius_image = unwrapped_axis.imshow(
        signed_radius[::y_stride, ::x_stride],
        aspect="auto",
        interpolation="nearest",
        extent=[x_values[0], x_values[-1], source.profile_count, 0],
        cmap="viridis",
        vmin=radius_low,
        vmax=radius_high,
    )
    figure.colorbar(
        radius_image, ax=unwrapped_axis, pad=0.01,
        label="Physical radius from selected axis (mm)")
    unwrapped_axis.set_title("Unwrapped physical radius; missing data is blank")
    unwrapped_axis.set_xlabel("Tilt-corrected approximate vertical height (mm)")
    unwrapped_axis.set_ylabel("Profile / angle index")

    points, colors = reconstruction.sampled_points(maximum_preview_points)
    if points.size:
        cloud_axis.scatter(
            points[:, 0], points[:, 1], points[:, 2],
            c=colors.astype(np.float32) / 255.0,
            s=0.35,
            depthshade=False,
        )
        radial_values = np.concatenate((points[:, 0], points[:, 1]))
        radial_extent = float(np.max(np.abs(radial_values)))
        if radial_extent > 0:
            cloud_axis.set_xlim(-radial_extent, radial_extent)
            cloud_axis.set_ylim(-radial_extent, radial_extent)
    cloud_axis.set_title(
        f"Display-only sample ({points.shape[0]:,}/{reconstruction.point_count:,} points)")
    cloud_axis.set_xlabel("Object X (mm)")
    cloud_axis.set_ylabel("Object Y (mm)")
    cloud_axis.set_zlabel("Tilt-corrected vertical (mm)")
    cloud_axis.view_init(elev=20, azim=-55)

    eligible_indices = np.flatnonzero(reconstruction.volume.eligible_slices)
    chosen = select_cross_section_indices(reconstruction.volume.eligible_slices)
    if chosen.size:
        theta = 2.0 * np.pi * np.arange(source.profile_count) / source.profile_count
        angular_x_sign = (
            -1.0
            if reconstruction.config.rotation_direction == "clockwise"
            else 1.0)
        for index in chosen:
            radii = signed_radius[:, index]
            usable = np.isfinite(radii) & (radii > 0)
            cross_axis.plot(
                angular_x_sign * radii[usable] * np.sin(theta[usable]),
                radii[usable] * np.cos(theta[usable]),
                ".",
                markersize=1.4,
                label=f"height={x_values[index]:.2f} mm",
            )
    cross_axis.axhline(0, color="gray", linewidth=0.6)
    cross_axis.axvline(0, color="gray", linewidth=0.6)
    cross_axis.set_aspect("equal", adjustable="datalim")
    cross_axis.set_title("Horizontal radial cross-sections around turntable axis")
    cross_axis.set_xlabel("Object X (mm)")
    cross_axis.set_ylabel("Object Y (mm)")
    if chosen.size:
        cross_axis.legend(loc="best")
    cross_axis.grid(alpha=0.25)

    coverage_axis.plot(
        x_values,
        reconstruction.volume.valid_coverage * 100.0,
        label="raw valid coverage",
    )
    coverage_axis.plot(
        x_values,
        reconstruction.volume.positive_radius_coverage * 100.0,
        label="positive signed-radius coverage",
    )
    coverage_axis.axhline(
        reconstruction.config.minimum_slice_coverage * 100.0,
        color="tab:red",
        linestyle="--",
        label="volume slice threshold",
    )
    coverage_axis.set_ylim(-2, 102)
    coverage_axis.set_xlabel("Tilt-corrected approximate vertical height (mm)")
    coverage_axis.set_ylabel("Angular coverage (%)")
    coverage_axis.grid(alpha=0.25)
    coverage_axis.legend(loc="upper left")
    area_axis = coverage_axis.twinx()
    area_axis.plot(
        x_values,
        reconstruction.volume.slice_area_mm2,
        color="tab:purple",
        alpha=0.7,
        label="provisional slice area",
    )
    area_axis.set_ylabel("Assumption-based slice area (mm²)", color="tab:purple")
    coverage_axis.set_title("Coverage and provisional polar slice area")

    volume = reconstruction.volume.summary()
    volume_text = (
        f"{volume['provisional_volume_cm3']:.3f} cm³ / mL"
        if volume["provisional_volume_cm3"] is not None else "unavailable")
    seam = reconstruction.seam_metrics
    seam_text = (
        f"{seam['closing_edge_distance_median_mm']:.3f} mm median"
        if seam["closing_edge_distance_median_mm"] is not None else "unavailable")
    reference = reconstruction.radius_reference_summary()
    reference_text = ""
    if reference is not None:
        observed = reference["observed_zero_shift_equivalent_radius_mm"]
        if observed is None:
            reference_text = "\nReference-radius comparison unavailable"
        else:
            reference_text = (
                "\nComparison only (not calibration): equivalent radius "
                f"{observed:.2f} mm vs provided "
                f"{reference['provided_reference_radius_mm']:.2f} mm "
                f"({reference['difference_observed_minus_reference_mm']:+.2f} mm, "
                f"{reference['difference_percent_of_reference']:+.1f}%)")
    axis = reconstruction.config.axis_coordinate_mm
    axis_text = (
        "ZERO RADIAL SHIFT ASSUMED"
        if axis is None else
        f"AXIS DEPTH {axis:.3f} mm "
        f"({reconstruction.config.axis_coordinate_source.replace('_', ' ')})")
    physical_distance = reconstruction.config.estimated_sensor_to_axis_distance_mm
    if physical_distance is None:
        distance_text = ""
    elif reconstruction.config.axis_coordinate_source == "physical_distance_calibration":
        calibration = reconstruction.config.physical_axis_calibration or {}
        distance_text = (
            f"; physical housing-centre distance {physical_distance:.2f} mm "
            f"used through {calibration.get('calibration_id', 'machine calibration')}")
    else:
        distance_text = (
            f"; physical housing-centre distance {physical_distance:.2f} mm "
            "(recorded only)")
    figure.suptitle(
        f"PHASE 4 PROVISIONAL — {axis_text}\n"
        f"Volume {volume_text}; integrated height "
        f"{volume['integrated_height_mm']:.2f}/"
        f"{volume['available_height_span_mm']:.2f} mm; closing edge {seam_text}\n"
        "Product dimensions were not used; lateral laser-plane offset is not calibrated"
        f"{distance_text}."
        f"{reference_text}",
        color="darkorange",
        fontsize=12,
    )
    output = Path(output)
    output.parent.mkdir(parents=True, exist_ok=True)
    figure.savefig(output, dpi=150)
    plt.close(figure)
    return output
