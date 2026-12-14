"""Conservative offline overlap detection and one-revolution extraction.

The detector is intentionally independent from acquisition and Tkinter.  It
uses the printed luminance image as its primary signal, then verifies a
candidate with the raw valid mask and height values.  Raw session files are
never modified.
"""

from __future__ import annotations

import json
import math
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Any

import numpy as np

from scan_data import RotationScanSession


@dataclass(frozen=True)
class OverlapConfig:
    """Search bounds and deliberately conservative acceptance thresholds."""

    minimum_period_seconds: float = 115.0
    maximum_period_seconds: float = 125.0
    reference_start_profile: int = 0
    reference_window_profiles: int = 100
    signature_bins: int = 64
    roi_start_x: int | None = None
    roi_stop_x_exclusive: int | None = None
    automatic_roi_minimum_valid_fraction: float = 0.50
    minimum_roi_width_pixels: int = 128
    maximum_x_shift_pixels: int = 2
    peak_exclusion_profiles: int = 5
    local_lag_radius_profiles: int = 3
    subwindow_count: int = 4
    minimum_luminance_gradient_correlation: float = 0.50
    minimum_peak_margin: float = 0.25
    minimum_subwindow_correlation: float = 0.40
    minimum_luminance_correlation: float = 0.90
    minimum_valid_mask_iou: float = 0.90
    maximum_height_median_error_mm: float = 0.15
    minimum_common_valid_points: int = 10_000

    def validate(self) -> "OverlapConfig":
        finite_positive = (
            (self.minimum_period_seconds, "minimum period"),
            (self.maximum_period_seconds, "maximum period"),
        )
        for value, label in finite_positive:
            if not math.isfinite(value) or value <= 0:
                raise ValueError(f"{label} must be finite and greater than zero")
        if self.maximum_period_seconds <= self.minimum_period_seconds:
            raise ValueError("maximum period must be greater than minimum period")
        for value, label, minimum in (
            (self.reference_start_profile, "reference start", 0),
            (self.reference_window_profiles, "reference window", 8),
            (self.signature_bins, "signature bins", 4),
            (self.minimum_roi_width_pixels, "minimum ROI width", 4),
            (self.maximum_x_shift_pixels, "maximum X shift", 0),
            (self.peak_exclusion_profiles, "peak exclusion", 1),
            (self.local_lag_radius_profiles, "local lag radius", 1),
            (self.subwindow_count, "subwindow count", 2),
            (self.minimum_common_valid_points, "minimum common points", 1),
        ):
            if int(value) < minimum:
                raise ValueError(f"{label} must be at least {minimum}")
        if self.reference_window_profiles < self.subwindow_count * 4:
            raise ValueError("reference window is too short for the subwindows")
        for value, label in (
            (self.automatic_roi_minimum_valid_fraction, "automatic ROI fraction"),
            (self.minimum_valid_mask_iou, "valid-mask IoU threshold"),
        ):
            if not 0 < float(value) <= 1:
                raise ValueError(f"{label} must be in (0, 1]")
        for value, label in (
            (self.minimum_luminance_gradient_correlation,
             "luminance-gradient threshold"),
            (self.minimum_subwindow_correlation, "subwindow threshold"),
            (self.minimum_luminance_correlation, "luminance threshold"),
        ):
            if not -1 <= float(value) <= 1:
                raise ValueError(f"{label} must be in [-1, 1]")
        if self.minimum_peak_margin < 0:
            raise ValueError("minimum peak margin cannot be negative")
        if self.maximum_height_median_error_mm < 0:
            raise ValueError("maximum height error cannot be negative")
        if (self.roi_start_x is None) != (self.roi_stop_x_exclusive is None):
            raise ValueError("both explicit ROI boundaries must be supplied")
        return self


@dataclass
class OverlapResult:
    """Serializable decision plus the measurements supporting it."""

    accepted: bool
    reason: str
    period_profiles: int | None
    period_seconds: float | None
    frequency_hz: float
    acquisition_start_profile: int
    acquisition_stop_profile_exclusive: int
    reference_start_profile: int
    reference_stop_profile_exclusive: int
    candidate_start_profile: int | None
    candidate_stop_profile_exclusive: int | None
    roi_start_x: int | None
    roi_stop_x_exclusive: int | None
    automatic_roi: bool
    best_x_shift_pixels: int | None
    metrics: dict[str, Any]
    rejection_reasons: list[str]
    config: dict[str, Any]
    source_raw_content_sha256: str
    selection_provenance: dict[str, Any] | None

    def as_dict(self) -> dict[str, Any]:
        return asdict(self)


@dataclass
class OverlapAnalysis:
    """A decision and its replayable diagnostic arrays."""

    result: OverlapResult
    candidate_lags: np.ndarray
    luminance_gradient_correlations: np.ndarray
    luminance_correlations: np.ndarray
    height_gradient_correlations: np.ndarray
    height_median_absolute_errors_mm: np.ndarray
    luminance_signatures: np.ndarray | None
    height_signatures_mm: np.ndarray
    valid_fraction_signatures: np.ndarray
    selection_mask: np.ndarray | None


def _acquisition_window(session: RotationScanSession) -> tuple[int, int]:
    window = session.metadata.get("acquisition_window", {})
    start = int(window.get("start_profile_index", 0))
    stop = int(window.get("stop_profile_index_exclusive", session.profile_count))
    if start < 0 or stop <= start or stop > session.profile_count:
        raise ValueError("session contains an invalid acquisition window")
    return start, stop


def _frequency_hz(session: RotationScanSession) -> float:
    analysis = session.metadata.get("analysis", {})
    acquisition = session.metadata.get("acquisition", {})
    value = analysis.get("actual_frequency_hz")
    if value is None:
        value = acquisition.get("frequency_hz")
    try:
        frequency = float(value)
    except (TypeError, ValueError) as error:
        raise ValueError("session metadata has no usable acquisition frequency") from error
    if not math.isfinite(frequency) or frequency <= 0:
        raise ValueError("session acquisition frequency must be greater than zero")
    return frequency


def _largest_true_run(mask: np.ndarray) -> tuple[int, int] | None:
    indices = np.flatnonzero(mask)
    if not indices.size:
        return None
    runs = np.split(indices, np.flatnonzero(np.diff(indices) > 1) + 1)
    run = max(runs, key=len)
    return int(run[0]), int(run[-1]) + 1


def _select_roi(
        height: np.ndarray,
        config: OverlapConfig) -> tuple[int, int, bool]:
    x_points = int(height.shape[1])
    if config.roi_start_x is not None:
        start = int(config.roi_start_x)
        stop = int(config.roi_stop_x_exclusive)
        automatic = False
        if start < 0 or stop > x_points or stop <= start:
            raise ValueError("explicit X ROI is outside the profile width")
    else:
        occupancy = np.mean(height != 0, axis=0)
        run = _largest_true_run(
            occupancy >= config.automatic_roi_minimum_valid_fraction)
        if run is None:
            raise ValueError("automatic X ROI found no sufficiently valid pixels")
        start, stop = run
        automatic = True
    if stop - start < config.minimum_roi_width_pixels:
        raise ValueError(
            f"selected X ROI is only {stop - start} pixels wide; "
            f"at least {config.minimum_roi_width_pixels} are required")
    if stop - start < config.signature_bins:
        raise ValueError("selected X ROI is narrower than the signature bin count")
    if stop - start <= config.maximum_x_shift_pixels:
        raise ValueError("selected X ROI is too narrow for the configured X shift")
    return start, stop, automatic


def _pearson(first: np.ndarray, second: np.ndarray) -> float:
    first_flat = np.asarray(first, dtype=np.float64).reshape(-1)
    second_flat = np.asarray(second, dtype=np.float64).reshape(-1)
    usable = np.isfinite(first_flat) & np.isfinite(second_flat)
    if np.count_nonzero(usable) < 8:
        return float("nan")
    first_values = first_flat[usable]
    second_values = second_flat[usable]
    first_values = first_values - np.mean(first_values)
    second_values = second_values - np.mean(second_values)
    denominator = math.sqrt(
        float(np.dot(first_values, first_values))
        * float(np.dot(second_values, second_values)))
    if denominator <= 0:
        return float("nan")
    return float(np.dot(first_values, second_values) / denominator)


def _binned_signatures(
        height: np.ndarray,
        luminance: np.ndarray | None,
        z_unit_mm: float,
        roi_start: int,
        roi_stop: int,
        bins: int,
) -> tuple[np.ndarray, np.ndarray | None, np.ndarray]:
    edges = np.linspace(roi_start, roi_stop, bins + 1, dtype=np.int64)
    height_rows: list[np.ndarray] = []
    luminance_rows: list[np.ndarray] = []
    valid_rows: list[np.ndarray] = []
    for start, stop in zip(edges[:-1], edges[1:]):
        raw = height[:, start:stop]
        valid = raw != 0
        count = np.count_nonzero(valid, axis=1)
        z_sum = np.where(valid, raw.astype(np.float64) - 32768.0, 0.0).sum(axis=1)
        height_rows.append(np.divide(
            z_sum * z_unit_mm,
            count,
            out=np.full(height.shape[0], np.nan, dtype=np.float64),
            where=count > 0,
        ))
        valid_rows.append(np.mean(valid, axis=1))
        if luminance is not None:
            light = luminance[:, start:stop]
            light_sum = np.where(valid, light, 0).sum(axis=1, dtype=np.float64)
            luminance_rows.append(np.divide(
                light_sum,
                count,
                out=np.full(height.shape[0], np.nan, dtype=np.float64),
                where=count > 0,
            ))
    height_signature = np.asarray(height_rows, dtype=np.float64).T
    luminance_signature = (
        np.asarray(luminance_rows, dtype=np.float64).T
        if luminance is not None else None)
    valid_signature = np.asarray(valid_rows, dtype=np.float64).T
    return height_signature, luminance_signature, valid_signature


def _shifted_windows(
        array: np.ndarray,
        reference_start: int,
        candidate_start: int,
        window: int,
        roi_start: int,
        roi_stop: int,
        shift: int,
) -> tuple[np.ndarray, np.ndarray]:
    if shift >= 0:
        reference_x = slice(roi_start, roi_stop - shift if shift else roi_stop)
        candidate_x = slice(roi_start + shift, roi_stop)
    else:
        reference_x = slice(roi_start - shift, roi_stop)
        candidate_x = slice(roi_start, roi_stop + shift)
    return (
        array[reference_start:reference_start + window, reference_x],
        array[candidate_start:candidate_start + window, candidate_x],
    )


def _direct_window_metrics(
        height: np.ndarray,
        luminance: np.ndarray,
        reference_start: int,
        candidate_start: int,
        window: int,
        roi_start: int,
        roi_stop: int,
        shift: int,
        z_unit_mm: float,
) -> dict[str, Any]:
    """Compare one window using common raw samples, not temporal derivatives."""

    reference_raw, candidate_raw = _shifted_windows(
        height, reference_start, candidate_start,
        window, roi_start, roi_stop, shift)
    reference_light, candidate_light = _shifted_windows(
        luminance, reference_start, candidate_start,
        window, roi_start, roi_stop, shift)
    reference_valid = reference_raw != 0
    candidate_valid = candidate_raw != 0
    common = reference_valid & candidate_valid
    union = reference_valid | candidate_valid
    common_count = int(np.count_nonzero(common))
    if common_count:
        luminance_correlation = _pearson(
            np.where(common, reference_light, np.nan),
            np.where(common, candidate_light, np.nan),
        )
        height_differences_mm = np.abs(
            reference_raw[common].astype(np.float64)
            - candidate_raw[common].astype(np.float64)) * z_unit_mm
        height_error = float(np.median(height_differences_mm))
        height_error_p95 = float(np.percentile(
            height_differences_mm, 95.0))
        height_correlation = _pearson(
            reference_raw[common], candidate_raw[common])
    else:
        luminance_correlation = -1.0
        height_error = None
        height_error_p95 = None
        height_correlation = None
    if not math.isfinite(luminance_correlation):
        luminance_correlation = -1.0
    return {
        "x_shift_pixels": shift,
        "luminance_correlation": luminance_correlation,
        "valid_mask_iou": (
            float(common_count / np.count_nonzero(union))
            if np.any(union) else 0.0),
        "height_median_absolute_error_mm": height_error,
        "height_p95_absolute_error_mm": height_error_p95,
        "height_direct_correlation": height_correlation,
        "common_valid_points": common_count,
    }


def _direct_subwindow_passes(
        metrics: dict[str, Any],
        config: OverlapConfig,
) -> bool:
    minimum_points = max(
        1, int(math.ceil(
            config.minimum_common_valid_points / config.subwindow_count)))
    height_error = metrics.get("height_median_absolute_error_mm")
    return bool(
        metrics.get("luminance_correlation", -1.0)
        >= config.minimum_luminance_correlation
        and metrics.get("valid_mask_iou", 0.0)
        >= config.minimum_valid_mask_iou
        and height_error is not None
        and height_error <= config.maximum_height_median_error_mm
        and metrics.get("common_valid_points", 0) >= minimum_points)


def _rejected_without_candidate(
        session: RotationScanSession,
        config: OverlapConfig,
        frequency: float,
        acquisition_start: int,
        acquisition_stop: int,
        reason: str,
        selection_provenance: dict[str, Any] | None = None,
        selection_mask: np.ndarray | None = None,
) -> OverlapAnalysis:
    reference_start = acquisition_start + config.reference_start_profile
    result = OverlapResult(
        accepted=False,
        reason=reason,
        period_profiles=None,
        period_seconds=None,
        frequency_hz=frequency,
        acquisition_start_profile=acquisition_start,
        acquisition_stop_profile_exclusive=acquisition_stop,
        reference_start_profile=reference_start,
        reference_stop_profile_exclusive=min(
            reference_start + config.reference_window_profiles, acquisition_stop),
        candidate_start_profile=None,
        candidate_stop_profile_exclusive=None,
        roi_start_x=None,
        roi_stop_x_exclusive=None,
        automatic_roi=True,
        best_x_shift_pixels=None,
        metrics={},
        rejection_reasons=[reason],
        config=asdict(config),
        source_raw_content_sha256=session.content_sha256(),
        selection_provenance=selection_provenance,
    )
    empty = np.empty(0, dtype=np.float64)
    return OverlapAnalysis(
        result=result,
        candidate_lags=empty.astype(np.int64),
        luminance_gradient_correlations=empty,
        luminance_correlations=empty,
        height_gradient_correlations=empty,
        height_median_absolute_errors_mm=empty,
        luminance_signatures=None,
        height_signatures_mm=np.empty((0, config.signature_bins)),
        valid_fraction_signatures=np.empty((0, config.signature_bins)),
        selection_mask=selection_mask,
    )


def detect_overlap(
        session: RotationScanSession,
        config: OverlapConfig | None = None,
        selection_mask: np.ndarray | None = None,
        selection_provenance: dict[str, Any] | None = None,
) -> OverlapAnalysis:
    """Search one saved session for a unique, independently verified period."""

    session.validate()
    config = (config or OverlapConfig()).validate()
    frequency = _frequency_hz(session)
    acquisition_start, acquisition_stop = _acquisition_window(session)
    reference_start = acquisition_start + config.reference_start_profile
    reference_stop = reference_start + config.reference_window_profiles
    minimum_lag = int(math.ceil(config.minimum_period_seconds * frequency))
    maximum_lag = int(math.floor(config.maximum_period_seconds * frequency))
    maximum_lag = min(maximum_lag, acquisition_stop - reference_stop)

    if selection_mask is not None:
        selection_mask = np.asarray(selection_mask, dtype=np.bool_)
        expected_shape = (
            acquisition_stop - acquisition_start, session.x_points)
        if selection_mask.shape != expected_shape:
            raise ValueError(
                "cleaned-cloud selection mask shape does not match the raw "
                f"acquisition window: {selection_mask.shape} != {expected_shape}")
        if not np.any(selection_mask):
            raise ValueError("cleaned-cloud selection mask contains no samples")
        if not isinstance(selection_provenance, dict):
            raise ValueError(
                "cleaned-cloud selection requires provenance metadata")
    elif selection_provenance is not None:
        raise ValueError("selection provenance requires a selection mask")

    if reference_start < acquisition_start or reference_stop > acquisition_stop:
        return _rejected_without_candidate(
            session, config, frequency, acquisition_start, acquisition_stop,
            "capture is too short for the configured reference window",
            selection_provenance, selection_mask)
    if maximum_lag < minimum_lag:
        return _rejected_without_candidate(
            session, config, frequency, acquisition_start, acquisition_stop,
            "capture ended before the minimum period plus verification window",
            selection_provenance, selection_mask)
    if session.luminance is None:
        return _rejected_without_candidate(
            session, config, frequency, acquisition_start, acquisition_stop,
            "luminance is absent; the conservative printed-image detector cannot run",
            selection_provenance, selection_mask)

    height = session.height[acquisition_start:acquisition_stop]
    luminance = session.luminance[acquisition_start:acquisition_stop]
    selected_height = (
        height if selection_mask is None else np.where(selection_mask, height, 0))
    local_reference = config.reference_start_profile
    roi_start, roi_stop, automatic_roi = _select_roi(selected_height, config)
    try:
        z_unit_mm = float(session.metadata["profile_metadata"]["z_unit_mm"])
    except (KeyError, TypeError, ValueError) as error:
        raise ValueError("session profile metadata has no usable Z unit") from error
    if z_unit_mm <= 0:
        raise ValueError("session Z unit must be greater than zero")

    height_signature, luminance_signature, valid_signature = _binned_signatures(
        selected_height, luminance, z_unit_mm,
        roi_start, roi_stop, config.signature_bins)
    assert luminance_signature is not None
    reference_luminance = luminance_signature[
        local_reference:local_reference + config.reference_window_profiles]
    reference_height = height_signature[
        local_reference:local_reference + config.reference_window_profiles]

    candidate_lags = np.arange(minimum_lag, maximum_lag + 1, dtype=np.int64)
    luminance_gradient_scores = np.empty(candidate_lags.size, dtype=np.float64)
    luminance_scores = np.empty(candidate_lags.size, dtype=np.float64)
    height_gradient_scores = np.empty(candidate_lags.size, dtype=np.float64)
    height_error_scores_mm = np.empty(candidate_lags.size, dtype=np.float64)
    reference_luminance_gradient = np.diff(reference_luminance, axis=0)
    reference_height_gradient = np.diff(reference_height, axis=0)
    for index, lag_value in enumerate(candidate_lags):
        candidate_start = local_reference + int(lag_value)
        candidate_stop = candidate_start + config.reference_window_profiles
        candidate_luminance = luminance_signature[candidate_start:candidate_stop]
        candidate_height = height_signature[candidate_start:candidate_stop]
        luminance_gradient_scores[index] = _pearson(
            reference_luminance_gradient,
            np.diff(candidate_luminance, axis=0),
        )
        luminance_scores[index] = _pearson(
            reference_luminance, candidate_luminance)
        height_gradient_scores[index] = _pearson(
            reference_height_gradient, np.diff(candidate_height, axis=0))
        binned_height_difference = np.abs(
            reference_height - candidate_height)
        finite_height_difference = binned_height_difference[
            np.isfinite(binned_height_difference)]
        height_error_scores_mm[index] = (
            float(np.median(finite_height_difference))
            if finite_height_difference.size else np.nan)

    finite_primary = np.isfinite(luminance_gradient_scores)
    if not np.any(finite_primary):
        return _rejected_without_candidate(
            session, config, frequency, acquisition_start, acquisition_stop,
            "luminance signatures contain too little varying valid data",
            selection_provenance, selection_mask)
    best_index = int(np.nanargmax(luminance_gradient_scores))
    best_lag = int(candidate_lags[best_index])
    best_primary = float(luminance_gradient_scores[best_index])
    competing = luminance_gradient_scores.copy()
    competing[
        max(0, best_index - config.peak_exclusion_profiles):
        min(competing.size, best_index + config.peak_exclusion_profiles + 1)
    ] = np.nan
    second_best = (
        float(np.nanmax(competing)) if np.any(np.isfinite(competing))
        else -1.0)
    peak_margin = best_primary - second_best

    subwindow_edges = np.linspace(
        0, config.reference_window_profiles,
        config.subwindow_count + 1, dtype=np.int64)
    subwindow_metrics: list[dict[str, Any]] = []
    for sub_start, sub_stop in zip(subwindow_edges[:-1], subwindow_edges[1:]):
        sub_scores: list[float] = []
        sub_lags = range(
            max(minimum_lag, best_lag - config.local_lag_radius_profiles),
            min(maximum_lag, best_lag + config.local_lag_radius_profiles) + 1,
        )
        sub_lag_values = list(sub_lags)
        reference_subwindow = luminance_signature[
            local_reference + sub_start:local_reference + sub_stop]
        for lag in sub_lag_values:
            candidate_subwindow = luminance_signature[
                local_reference + lag + sub_start:
                local_reference + lag + sub_stop]
            sub_scores.append(_pearson(
                np.diff(reference_subwindow, axis=0),
                np.diff(candidate_subwindow, axis=0),
            ))
        finite_sub_scores = np.where(np.isfinite(sub_scores), sub_scores, -1.0)
        sub_best_index = int(np.argmax(finite_sub_scores))
        subwindow_metrics.append({
            "start_offset": int(sub_start),
            "stop_offset_exclusive": int(sub_stop),
            "best_lag_profiles": int(sub_lag_values[sub_best_index]),
            "best_correlation": float(finite_sub_scores[sub_best_index]),
            "correlation_at_global_lag": float(
                finite_sub_scores[sub_lag_values.index(best_lag)]),
        })

    local_candidate_start = local_reference + best_lag
    detailed_by_shift: list[dict[str, Any]] = []
    for shift in range(
            -config.maximum_x_shift_pixels,
            config.maximum_x_shift_pixels + 1):
        detailed_by_shift.append(_direct_window_metrics(
            selected_height, luminance,
            local_reference, local_candidate_start,
            config.reference_window_profiles,
            roi_start, roi_stop, shift, z_unit_mm))
    best_detail = max(
        detailed_by_shift, key=lambda value: value["luminance_correlation"])

    direct_subwindow_count = 0
    gradient_subwindow_count = 0
    for subwindow in subwindow_metrics:
        sub_start = int(subwindow["start_offset"])
        sub_stop = int(subwindow["stop_offset_exclusive"])
        direct = _direct_window_metrics(
            selected_height, luminance,
            local_reference + sub_start,
            local_candidate_start + sub_start,
            sub_stop - sub_start,
            roi_start, roi_stop,
            int(best_detail["x_shift_pixels"]), z_unit_mm)
        gradient_passed = bool(
            subwindow["correlation_at_global_lag"]
            >= config.minimum_subwindow_correlation)
        direct_passed = _direct_subwindow_passes(direct, config)
        gradient_subwindow_count += int(gradient_passed)
        direct_subwindow_count += int(direct_passed)
        subwindow["gradient_verification_passed"] = gradient_passed
        subwindow["direct_verification"] = direct
        subwindow["direct_verification_passed"] = direct_passed
        subwindow["accepted_via"] = (
            "both" if gradient_passed and direct_passed
            else "gradient" if gradient_passed
            else "direct" if direct_passed
            else "neither")

    adjacent_subwindows_consistent = all(
        value["gradient_verification_passed"]
        or value["direct_verification_passed"]
        for value in subwindow_metrics)

    rejection_reasons: list[str] = []
    checks = (
        (best_primary >= config.minimum_luminance_gradient_correlation,
         "luminance temporal correlation is below threshold"),
        (peak_margin >= config.minimum_peak_margin,
         "best period is not sufficiently separated from competing periods"),
        (adjacent_subwindows_consistent,
         "one or more adjacent verification subwindows lack both gradient "
         "and direct raw colour/distance evidence"),
        (all(
            abs(value["best_lag_profiles"] - best_lag) <= 1
            for value in subwindow_metrics),
         "verification subwindows disagree about the period"),
        (best_detail["luminance_correlation"]
         >= config.minimum_luminance_correlation,
         "full-resolution luminance correlation is below threshold"),
        (best_detail["valid_mask_iou"] >= config.minimum_valid_mask_iou,
         "valid-mask overlap is below threshold"),
        (best_detail["height_median_absolute_error_mm"] is not None
         and best_detail["height_median_absolute_error_mm"]
         <= config.maximum_height_median_error_mm,
         "height agreement is above the allowed error"),
        (best_detail["common_valid_points"]
         >= config.minimum_common_valid_points,
         "too few common valid height points support the match"),
    )
    for passed, message in checks:
        if not passed:
            rejection_reasons.append(message)

    accepted = not rejection_reasons
    absolute_reference_start = acquisition_start + local_reference
    absolute_candidate_start = absolute_reference_start + best_lag
    finite_height_errors = height_error_scores_mm[
        np.isfinite(height_error_scores_mm)]
    height_error_at_candidate = (
        float(height_error_scores_mm[best_index])
        if math.isfinite(height_error_scores_mm[best_index]) else None)
    height_error_search_median = (
        float(np.median(finite_height_errors))
        if finite_height_errors.size else None)
    height_error_best_index = (
        int(np.nanargmin(height_error_scores_mm))
        if finite_height_errors.size else None)
    height_error_best_lag = (
        int(candidate_lags[height_error_best_index])
        if height_error_best_index is not None else None)
    result = OverlapResult(
        accepted=accepted,
        reason=(
            "confident one-revolution overlap detected" if accepted
            else "; ".join(rejection_reasons)),
        period_profiles=best_lag,
        period_seconds=float(best_lag / frequency),
        frequency_hz=frequency,
        acquisition_start_profile=acquisition_start,
        acquisition_stop_profile_exclusive=acquisition_stop,
        reference_start_profile=absolute_reference_start,
        reference_stop_profile_exclusive=(
            absolute_reference_start + config.reference_window_profiles),
        candidate_start_profile=absolute_candidate_start,
        candidate_stop_profile_exclusive=(
            absolute_candidate_start + config.reference_window_profiles),
        roi_start_x=roi_start,
        roi_stop_x_exclusive=roi_stop,
        automatic_roi=automatic_roi,
        best_x_shift_pixels=int(best_detail["x_shift_pixels"]),
        metrics={
            "luminance_gradient_correlation": best_primary,
            "second_best_separated_correlation": second_best,
            "peak_margin": peak_margin,
            "binned_luminance_correlation": (
                float(luminance_scores[best_index])
                if math.isfinite(luminance_scores[best_index]) else None),
            "binned_height_gradient_correlation": (
                float(height_gradient_scores[best_index])
                if math.isfinite(height_gradient_scores[best_index]) else None),
            "binned_height_median_absolute_error_mm": (
                height_error_at_candidate),
            "binned_height_error_search_median_mm": (
                height_error_search_median),
            "binned_height_error_best_mm": (
                float(height_error_scores_mm[height_error_best_index])
                if height_error_best_index is not None else None),
            "binned_height_error_best_lag_profiles": height_error_best_lag,
            "binned_height_error_candidate_percentile": float(
                100.0 * np.mean(
                    finite_height_errors <= height_error_at_candidate))
                if height_error_at_candidate is not None else None,
            "binned_height_error_median_to_candidate_ratio": (
                float(height_error_search_median / max(
                    height_error_at_candidate, np.finfo(np.float64).eps))
                if (height_error_search_median is not None
                    and height_error_at_candidate is not None) else None),
            "subwindows": subwindow_metrics,
            "gradient_subwindows_passed": gradient_subwindow_count,
            "direct_subwindows_passed": direct_subwindow_count,
            "subwindow_acceptance_rule": (
                "each subwindow must pass either luminance-gradient evidence "
                "or direct raw luminance+valid-mask+median-height evidence"),
            "detailed_best_shift": best_detail,
            "detailed_all_x_shifts": detailed_by_shift,
        },
        rejection_reasons=rejection_reasons,
        config=asdict(config),
        source_raw_content_sha256=session.content_sha256(),
        selection_provenance=selection_provenance,
    )
    return OverlapAnalysis(
        result=result,
        candidate_lags=candidate_lags,
        luminance_gradient_correlations=luminance_gradient_scores,
        luminance_correlations=luminance_scores,
        height_gradient_correlations=height_gradient_scores,
        height_median_absolute_errors_mm=height_error_scores_mm,
        luminance_signatures=luminance_signature,
        height_signatures_mm=height_signature,
        valid_fraction_signatures=valid_signature,
        selection_mask=selection_mask,
    )


def save_overlap_artifacts(
        session: RotationScanSession,
        analysis: OverlapAnalysis,
        output_directory: Path,
        source_session: str | Path | None = None,
) -> Path:
    """Save diagnostics and, only after acceptance, one immutable revolution."""

    output_directory = Path(output_directory)
    output_directory.mkdir(parents=True, exist_ok=False)
    source_hash_before = session.content_sha256()
    result_document = analysis.result.as_dict()
    result_document.update({
        "schema_version": 2,
        "artifact": "phase3_overlap_result",
        "source_session": str(source_session) if source_session is not None else None,
    })
    with (output_directory / "overlap_result.json").open(
            "w", encoding="utf-8") as handle:
        json.dump(result_document, handle, indent=2, allow_nan=False)
        handle.write("\n")

    diagnostic_arrays: dict[str, np.ndarray] = {
        "candidate_lags": analysis.candidate_lags,
        "luminance_gradient_correlations": (
            analysis.luminance_gradient_correlations),
        "luminance_correlations": analysis.luminance_correlations,
        "height_gradient_correlations": analysis.height_gradient_correlations,
        "height_median_absolute_errors_mm": (
            analysis.height_median_absolute_errors_mm),
        "height_signatures_mm": analysis.height_signatures_mm,
        "valid_fraction_signatures": analysis.valid_fraction_signatures,
    }
    if analysis.luminance_signatures is not None:
        diagnostic_arrays["luminance_signatures"] = analysis.luminance_signatures
    if analysis.selection_mask is not None:
        diagnostic_arrays["cleaned_cloud_selection_mask"] = (
            analysis.selection_mask)
    np.savez_compressed(output_directory / "overlap_diagnostics.npz", **diagnostic_arrays)

    result = analysis.result
    if result.accepted:
        assert result.period_profiles is not None
        start = result.reference_start_profile
        stop = start + result.period_profiles
        arrays: dict[str, np.ndarray] = {
            "height": session.height[start:stop].copy(),
            "trigger_counts": session.trigger_counts[start:stop].copy(),
            "encoder_counts": session.encoder_counts[start:stop].copy(),
            "timer_counts_0_1_ms": session.timer_counts[start:stop].copy(),
            "z_phase_flags": session.z_phase_flags[start:stop].copy(),
        }
        if session.luminance is not None:
            arrays["luminance"] = session.luminance[start:stop].copy()
        np.savez_compressed(output_directory / "one_revolution.npz", **arrays)
        trim_metadata = {
            "schema_version": 2,
            "artifact": "one_revolution_raw_slice",
            "source_session": (
                str(source_session) if source_session is not None else None),
            "source_raw_content_sha256": source_hash_before,
            "source_start_profile": start,
            "source_stop_profile_exclusive": stop,
            "profile_count": result.period_profiles,
            "period_seconds": result.period_seconds,
            "raw_values_preserved": True,
            "interpolation": "none",
            "seam_blending": "none",
            "overlap_result": result.as_dict(),
            "selection_note": (
                "The cleaned cloud selected detector samples only. This NPZ "
                "remains an exact raw one-revolution slice; excluded samples "
                "are preserved and the mask is stored in overlap_diagnostics.npz."
                if result.selection_provenance is not None else None),
        }
        with (output_directory / "one_revolution_metadata.json").open(
                "w", encoding="utf-8") as handle:
            json.dump(trim_metadata, handle, indent=2, allow_nan=False)
            handle.write("\n")

    if session.content_sha256() != source_hash_before:
        raise RuntimeError("source raw session changed while saving derived artifacts")
    return output_directory
