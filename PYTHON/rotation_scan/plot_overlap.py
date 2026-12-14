"""Create an intuitive visual review of a Phase 3 overlap candidate."""

from __future__ import annotations

from pathlib import Path
import textwrap

import matplotlib.pyplot as plt
import numpy as np
from matplotlib.patches import Patch

from overlap import OverlapAnalysis
from scan_data import RotationScanSession


def _display_limits(values: np.ndarray, fallback: tuple[float, float]) -> tuple[float, float]:
    finite = values[np.isfinite(values)]
    if not finite.size:
        return fallback
    low, high = np.percentile(finite, (1.0, 99.0))
    if high <= low:
        return fallback
    return float(low), float(high)


def render_overlap_review(
        session: RotationScanSession,
        analysis: OverlapAnalysis,
        output: Path,
) -> Path:
    """Render full images, matching windows, and the period score curve."""

    session.validate()
    result = analysis.result
    acquisition_start = result.acquisition_start_profile
    acquisition_stop = result.acquisition_stop_profile_exclusive
    height = session.height[acquisition_start:acquisition_stop]
    luminance = (
        session.luminance[acquisition_start:acquisition_stop]
        if session.luminance is not None else None)
    profile_info = session.metadata.get("profile_metadata", {})
    x_start_mm = float(profile_info.get("x_start_mm", 0.0))
    x_pitch_mm = float(profile_info.get("x_pitch_mm", 1.0))
    z_unit_mm = float(profile_info.get("z_unit_mm", 1.0))
    x_stop_mm = x_start_mm + (height.shape[1] - 1) * x_pitch_mm
    local_reference = result.reference_start_profile - acquisition_start
    local_candidate = (
        result.candidate_start_profile - acquisition_start
        if result.candidate_start_profile is not None else None)
    window = (
        result.reference_stop_profile_exclusive - result.reference_start_profile)
    selection_mask = analysis.selection_mask
    selection_active = selection_mask is not None

    # Keep the review responsive without changing any detector input or saved data.
    y_stride = max(1, int(np.ceil(height.shape[0] / 1300)))
    x_stride = max(1, int(np.ceil(height.shape[1] / 1600)))
    sampled_height = height[::y_stride, ::x_stride]
    sampled_valid = sampled_height != 0
    if selection_mask is not None:
        sampled_valid &= selection_mask[::y_stride, ::x_stride]
    decoded_height = np.full(sampled_height.shape, np.nan, dtype=np.float32)
    decoded_height[sampled_valid] = (
        sampled_height[sampled_valid].astype(np.float32) - 32768.0) * z_unit_mm
    height_min, height_max = _display_limits(decoded_height, (-1.0, 1.0))

    if luminance is not None:
        sampled_luminance = luminance[::y_stride, ::x_stride].astype(np.float32)
        sampled_luminance[~sampled_valid] = np.nan
        luminance_min, luminance_max = _display_limits(
            sampled_luminance, (0.0, 1023.0))
    else:
        sampled_luminance = None
        luminance_min, luminance_max = (0.0, 1023.0)

    figure = plt.figure(figsize=(16, 13), constrained_layout=True)
    grid = figure.add_gridspec(4, 2, height_ratios=(1.2, 1.2, 0.75, 0.85))
    luminance_axis = figure.add_subplot(grid[0, :])
    height_axis = figure.add_subplot(grid[1, :], sharex=luminance_axis)
    reference_axis = figure.add_subplot(grid[2, 0])
    candidate_axis = figure.add_subplot(grid[2, 1], sharex=reference_axis)
    score_axis = figure.add_subplot(grid[3, :])

    image_extent = [x_start_mm, x_stop_mm, height.shape[0], 0]
    if sampled_luminance is not None:
        luminance_image = luminance_axis.imshow(
            sampled_luminance,
            aspect="auto",
            interpolation="nearest",
            extent=image_extent,
            cmap="gray",
            vmin=luminance_min,
            vmax=luminance_max,
        )
        figure.colorbar(
            luminance_image, ax=luminance_axis, pad=0.01,
            label="Luminance (robust display range)")
    else:
        luminance_axis.text(
            0.5, 0.5, "No luminance data", transform=luminance_axis.transAxes,
            ha="center", va="center")
    height_image = height_axis.imshow(
        decoded_height,
        aspect="auto",
        interpolation="nearest",
        extent=image_extent,
        cmap="viridis",
        vmin=height_min,
        vmax=height_max,
    )
    figure.colorbar(height_image, ax=height_axis, pad=0.01, label="Z (mm)")

    def annotate_full_image(axis: plt.Axes) -> None:
        if local_candidate is not None:
            turn_color = "tab:green" if result.accepted else "tab:red"
            axis.axhspan(
                local_reference, local_candidate,
                facecolor=turn_color, alpha=0.07, zorder=2)
            axis.axhspan(
                local_candidate, local_candidate + window,
                facecolor="tab:orange", alpha=0.24, zorder=3)
            axis.axhline(local_candidate, color="tab:orange", linewidth=1.3)
        axis.axhspan(
            local_reference, local_reference + window,
            facecolor="tab:blue", alpha=0.24, zorder=3)
        axis.axhline(local_reference, color="tab:blue", linewidth=1.3)
        if result.roi_start_x is not None and result.roi_stop_x_exclusive is not None:
            roi_x_start = x_start_mm + result.roi_start_x * x_pitch_mm
            roi_x_stop = x_start_mm + (result.roi_stop_x_exclusive - 1) * x_pitch_mm
            axis.axvline(roi_x_start, color="magenta", linestyle=":", linewidth=1.1)
            axis.axvline(roi_x_stop, color="magenta", linestyle=":", linewidth=1.1)
        axis.set_ylabel("Profile index in captured window")
        axis.grid(False)

    annotate_full_image(luminance_axis)
    annotate_full_image(height_axis)
    luminance_axis.set_title(
        "Full unwrapped luminance: blue = reference, orange = possible repeat, "
        "magenta dotted = detector ROI"
        + ("; only cleaned-cloud samples are visible" if selection_active else ""))
    height_axis.set_title(
        "Full unwrapped height: shaded region is the candidate revolution"
        + (" retained in one_revolution.npz" if result.accepted
           else " (rejected; not saved)"))
    height_axis.set_xlabel("Scanner X (mm)")

    if (
            luminance is not None
            and local_candidate is not None
            and result.roi_start_x is not None
            and result.roi_stop_x_exclusive is not None):
        roi = slice(result.roi_start_x, result.roi_stop_x_exclusive)
        reference_window = luminance[
            local_reference:local_reference + window, roi].astype(np.float32)
        candidate_window = luminance[
            local_candidate:local_candidate + window, roi].astype(np.float32)
        reference_valid = height[
            local_reference:local_reference + window, roi] != 0
        candidate_valid = height[
            local_candidate:local_candidate + window, roi] != 0
        if selection_mask is not None:
            reference_valid &= selection_mask[
                local_reference:local_reference + window, roi]
            candidate_valid &= selection_mask[
                local_candidate:local_candidate + window, roi]
        reference_window[~reference_valid] = np.nan
        candidate_window[~candidate_valid] = np.nan
        roi_x_start = x_start_mm + result.roi_start_x * x_pitch_mm
        roi_x_stop = x_start_mm + (result.roi_stop_x_exclusive - 1) * x_pitch_mm
        comparison_extent = [roi_x_start, roi_x_stop, window, 0]
        comparison_stride = max(1, int(np.ceil(reference_window.shape[1] / 1600)))
        for axis, image, title, color in (
                (reference_axis, reference_window[:, ::comparison_stride],
                 f"Reference profiles {result.reference_start_profile}-"
                 f"{result.reference_stop_profile_exclusive - 1}", "tab:blue"),
                (candidate_axis, candidate_window[:, ::comparison_stride],
                 f"Candidate profiles {result.candidate_start_profile}-"
                 f"{result.candidate_stop_profile_exclusive - 1}", "tab:orange")):
            axis.imshow(
                image,
                aspect="auto",
                interpolation="nearest",
                extent=comparison_extent,
                cmap="gray",
                vmin=luminance_min,
                vmax=luminance_max,
            )
            axis.set_title(title, color=color)
            axis.set_xlabel("Scanner X (mm)")
            axis.set_ylabel("Offset inside matching window")
    else:
        reference_axis.text(0.5, 0.5, "No comparison window", ha="center", va="center")
        candidate_axis.text(0.5, 0.5, "No comparison window", ha="center", va="center")
        reference_axis.set_axis_off()
        candidate_axis.set_axis_off()

    if analysis.candidate_lags.size:
        candidate_seconds = analysis.candidate_lags / result.frequency_hz
        score_axis.plot(
            candidate_seconds,
            analysis.luminance_gradient_correlations,
            label="unique-change score (luminance temporal gradient)",
            linewidth=1.8,
        )
        distance_axis = score_axis.twinx()
        distance_axis.plot(
            candidate_seconds,
            analysis.height_median_absolute_errors_mm,
            label="distance difference (binned median; lower is better)",
            color="tab:purple",
            alpha=0.82,
        )
        distance_axis.set_ylabel("Median distance difference (mm)")
        distance_axis.grid(False)
        distance_axis.axhline(
            float(result.config["maximum_height_median_error_mm"]),
            color="tab:purple", linestyle=":", alpha=0.55,
            label="full-resolution median-error limit (reference)")
        if result.period_seconds is not None:
            score_axis.axvline(
                result.period_seconds,
                color="black",
                linestyle="--",
                label=f"proposed overlap at {result.period_seconds:.2f} s",
            )
            candidate_error = result.metrics.get(
                "binned_height_median_absolute_error_mm")
            if candidate_error is not None:
                distance_axis.scatter(
                    [result.period_seconds], [candidate_error],
                    color="tab:purple", edgecolor="white", zorder=5,
                    label=f"candidate distance error {candidate_error:.3f} mm")
        best_height_lag = result.metrics.get(
            "binned_height_error_best_lag_profiles")
        if best_height_lag is not None:
            best_height_seconds = best_height_lag / result.frequency_hz
            if (result.period_seconds is None
                    or abs(best_height_seconds - result.period_seconds) > 1e-9):
                score_axis.axvline(
                    best_height_seconds,
                    color="tab:purple", linestyle="-.", alpha=0.65,
                    label=(
                        "lowest distance error at "
                        f"{best_height_seconds:.2f} s"))
    score_axis.axhline(
        float(result.config["minimum_luminance_gradient_correlation"]),
        color="tab:red", linestyle=":", label="acceptance threshold")
    score_axis.set_xlabel("Candidate revolution period (seconds)")
    score_axis.set_ylabel("Luminance correlation")
    score_axis.grid(alpha=0.25)
    legend_handles, legend_labels = score_axis.get_legend_handles_labels()
    if analysis.candidate_lags.size:
        distance_handles, distance_labels = (
            distance_axis.get_legend_handles_labels())
        legend_handles += distance_handles
        legend_labels += distance_labels
    score_axis.legend(legend_handles, legend_labels, loc="best")

    decision = "ACCEPTED" if result.accepted else "REJECTED"
    decision_color = "darkgreen" if result.accepted else "darkred"
    period_text = (
        f"candidate {result.period_profiles} profiles / {result.period_seconds:.2f} s"
        if result.period_profiles is not None and result.period_seconds is not None
        else "no candidate")
    metric_lines: list[str] = []
    if result.metrics:
        detail = result.metrics["detailed_best_shift"]
        height_error = detail.get("height_median_absolute_error_mm")
        height_text = (
            f"{float(height_error):.3f} mm" if height_error is not None else "unavailable")
        height_p95 = detail.get("height_p95_absolute_error_mm")
        height_p95_text = (
            f"{float(height_p95):.3f} mm"
            if height_p95 is not None else "unavailable")
        binned_height_error = result.metrics.get(
            "binned_height_median_absolute_error_mm")
        height_contrast = result.metrics.get(
            "binned_height_error_median_to_candidate_ratio")
        gradient_windows = result.metrics.get("gradient_subwindows_passed")
        direct_windows = result.metrics.get("direct_subwindows_passed")
        subwindow_total = len(result.metrics.get("subwindows", []))
        distance_search_text = (
            f"binned candidate {float(binned_height_error):.3f} mm; "
            f"typical/candidate contrast {float(height_contrast):.1f}x"
            if binned_height_error is not None and height_contrast is not None
            else "binned distance search unavailable")
        metric_lines = [
            f"Unique-change score {result.metrics['luminance_gradient_correlation']:.3f} "
            f"(threshold {result.config['minimum_luminance_gradient_correlation']:.3f}); "
            f"competing-peak margin {result.metrics['peak_margin']:.3f} "
            f"(threshold {result.config['minimum_peak_margin']:.3f})",
            f"Full-resolution checks: luminance {detail['luminance_correlation']:.3f}; "
            f"valid-mask IoU {detail['valid_mask_iou']:.3f}; "
            f"distance error median {height_text}, P95 {height_p95_text}",
            f"Distance-period evidence: {distance_search_text}",
        ]
        if (gradient_windows is not None and direct_windows is not None
                and subwindow_total):
            metric_lines.append(
                f"Adjacent-window evidence: gradient "
                f"{int(gradient_windows)}/{subwindow_total}; direct raw "
                f"colour+distance {int(direct_windows)}/{subwindow_total}; "
                "each window must pass at least one")
    title_lines = [f"{decision}: {period_text}", *metric_lines]
    if result.selection_provenance is not None:
        selected = result.selection_provenance["selected_point_count"]
        fraction = result.selection_provenance["selected_fraction_of_raw_valid"]
        steps = result.selection_provenance["cleanup_step_count"]
        title_lines.append(
            f"Cleaned flat-cloud mask: {selected:,} samples "
            f"({100.0 * fraction:.2f}% of raw-valid), {steps} cleanup step(s); "
            "matching values still come from raw height/luminance")
    title_lines.append(textwrap.fill(result.reason, width=145))
    figure.suptitle(
        "\n".join(title_lines),
        color=decision_color,
        fontsize=11,
    )
    luminance_axis.legend(
        handles=[
            Patch(facecolor="tab:blue", alpha=0.35, label="reference window"),
            Patch(facecolor="tab:orange", alpha=0.35, label="possible repeat window"),
            Patch(
                facecolor="tab:green" if result.accepted else "tab:red",
                alpha=0.15,
                label=("saved one revolution" if result.accepted
                       else "rejected candidate span")),
        ],
        loc="upper right",
    )
    output = Path(output)
    output.parent.mkdir(parents=True, exist_ok=True)
    figure.savefig(output, dpi=145)
    plt.close(figure)
    return output
