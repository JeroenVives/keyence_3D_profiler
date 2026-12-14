"""Offline Phase 4 rotational reconstruction.

The accepted zero-radial-shift baseline remains available, while Phase 4bis can
provide a scalar turntable-axis coordinate in the tilt-corrected scanner plane.
The laser plane is still assumed to cross the turntable axis. Results remain
provisional until the remaining alignment terms are independently calibrated.
"""

from __future__ import annotations

import hashlib
import json
import math
import time
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Any, Iterator

import numpy as np

from scan_data import RotationScanSession


PLY_VERTEX_DTYPE = np.dtype([
    ("x", "<f4"), ("y", "<f4"), ("z", "<f4"),
    ("red", "u1"), ("green", "u1"), ("blue", "u1"),
])


@dataclass(frozen=True)
class ZeroShiftConfig:
    """Explicit assumptions and numerical controls for reconstruction."""

    radial_shift_mm: float = 0.0
    surface_radial_sign: int = -1
    axis_height_sign: int = 1
    rotation_direction: str = "clockwise"
    scanner_tilt_degrees: float = 0.0
    mounting_preset: str | None = None
    axis_coordinate_mm: float | None = None
    axis_coordinate_source: str = "not_provided"
    axis_reference_session: str | None = None
    axis_reference_diameter_mm: float | None = None
    axis_reference_mounting_preset: str | None = None
    estimated_sensor_to_axis_distance_mm: float | None = None
    physical_axis_calibration: dict[str, Any] | None = None
    validation_reference_radius_mm: float | None = None
    minimum_slice_coverage: float = 0.90
    roi_start_x: int | None = None
    roi_stop_x_exclusive: int | None = None
    profile_block_size: int = 32

    def validate(self) -> "ZeroShiftConfig":
        if float(self.radial_shift_mm) != 0.0:
            raise ValueError(
                "Phase 4 requires radial_shift_mm=0; non-zero shifts belong to "
                "Phase 4bis")
        if int(self.surface_radial_sign) not in (-1, 1):
            raise ValueError("surface radial sign must be -1 or +1")
        if int(self.axis_height_sign) not in (-1, 1):
            raise ValueError("axis height sign must be -1 or +1")
        if self.rotation_direction not in ("clockwise", "counter-clockwise"):
            raise ValueError(
                "rotation direction must be 'clockwise' or 'counter-clockwise'")
        if not math.isfinite(float(self.scanner_tilt_degrees)):
            raise ValueError("scanner tilt must be finite")
        if abs(float(self.scanner_tilt_degrees)) >= 90.0:
            raise ValueError("scanner tilt magnitude must be less than 90 degrees")
        sources = (
            "not_provided", "operator_estimate", "known_cylinder_reference",
            "physical_distance_calibration")
        if self.axis_coordinate_source not in sources:
            raise ValueError(f"axis coordinate source must be one of {sources}")
        if self.axis_coordinate_mm is None:
            if self.axis_coordinate_source != "not_provided":
                raise ValueError(
                    "an axis coordinate is required for the selected source")
        else:
            if not math.isfinite(float(self.axis_coordinate_mm)):
                raise ValueError("axis coordinate must be finite")
            if self.axis_coordinate_source == "not_provided":
                raise ValueError("an axis coordinate source must be recorded")
        if self.axis_coordinate_source == "physical_distance_calibration":
            if self.estimated_sensor_to_axis_distance_mm is None:
                raise ValueError(
                    "physical-distance calibration requires a current distance")
            if not isinstance(self.physical_axis_calibration, dict):
                raise ValueError(
                    "physical-distance calibration provenance is required")
        elif self.physical_axis_calibration is not None:
            raise ValueError(
                "physical-axis calibration provenance requires its axis source")
        if self.axis_reference_diameter_mm is not None and (
                not math.isfinite(float(self.axis_reference_diameter_mm))
                or float(self.axis_reference_diameter_mm) <= 0.0):
            raise ValueError("axis-reference diameter must be positive")
        if self.axis_coordinate_source == "known_cylinder_reference" and (
                not self.axis_reference_session
                or self.axis_reference_diameter_mm is None):
            raise ValueError(
                "known-cylinder calibration requires its session and diameter")
        if self.estimated_sensor_to_axis_distance_mm is not None and (
                not math.isfinite(float(self.estimated_sensor_to_axis_distance_mm))
                or float(self.estimated_sensor_to_axis_distance_mm) <= 0.0):
            raise ValueError("estimated physical sensor-axis distance must be positive")
        if (self.validation_reference_radius_mm is not None
                and (not math.isfinite(float(self.validation_reference_radius_mm))
                     or float(self.validation_reference_radius_mm) <= 0.0)):
            raise ValueError("validation reference radius must be positive")
        if not 0 < float(self.minimum_slice_coverage) <= 1:
            raise ValueError("minimum slice coverage must be in (0, 1]")
        if int(self.profile_block_size) < 1:
            raise ValueError("profile block size must be at least 1")
        if (self.roi_start_x is None) != (self.roi_stop_x_exclusive is None):
            raise ValueError("both ROI boundaries must be supplied together")
        return self


def transform_scanner_plane(
        scanner_x_mm: np.ndarray,
        scanner_z_mm: np.ndarray,
        config: ZeroShiftConfig,
) -> tuple[np.ndarray, np.ndarray]:
    """Return corrected scanner-depth coordinate and vertical height."""

    outward = config.surface_radial_sign * np.asarray(scanner_z_mm)
    height = config.axis_height_sign * np.asarray(scanner_x_mm)
    angle = math.radians(float(config.scanner_tilt_degrees))
    cosine = math.cos(angle)
    sine = math.sin(angle)
    corrected_radius = cosine * outward - sine * height
    corrected_height = sine * outward + cosine * height
    return corrected_radius, corrected_height


def physical_radius_from_axis(
        corrected_scanner_depth_mm: np.ndarray,
        config: ZeroShiftConfig,
) -> np.ndarray:
    """Return surface radius from the turntable axis.

    Without an axis anchor this preserves the accepted Phase 4 zero-shift
    baseline. With an anchor it applies the corrected Phase 4bis depth sign:
    ``q = axis_coordinate - corrected_scanner_depth``.
    """

    coordinate = np.asarray(corrected_scanner_depth_mm)
    if config.axis_coordinate_mm is None:
        return coordinate
    return float(config.axis_coordinate_mm) - coordinate


@dataclass
class RevolutionSource:
    """Validated, read-only Phase 3 one-revolution artifact."""

    height: np.ndarray
    luminance: np.ndarray | None
    trigger_counts: np.ndarray
    encoder_counts: np.ndarray
    timer_counts: np.ndarray
    z_phase_flags: np.ndarray
    overlap_directory: Path
    source_session_directory: Path
    phase3_metadata: dict[str, Any]
    session_metadata: dict[str, Any]
    source_raw_content_sha256: str
    revolution_content_sha256: str

    @property
    def profile_count(self) -> int:
        return int(self.height.shape[0])

    @property
    def x_points(self) -> int:
        return int(self.height.shape[1])


@dataclass
class VolumeAnalysis:
    """Per-height radial coverage and assumption-based volume estimate."""

    x_mm: np.ndarray
    valid_coverage: np.ndarray
    positive_radius_coverage: np.ndarray
    slice_area_mm2: np.ndarray
    eligible_slices: np.ndarray
    provisional_volume_mm3: float | None
    integrated_height_mm: float
    available_height_span_mm: float
    valid_point_count: int
    positive_radius_point_count: int
    nonpositive_radius_point_count: int
    scanner_tilt_degrees: float
    axis_coordinate_mm: float | None
    axis_coordinate_source: str

    def summary(self) -> dict[str, Any]:
        valid_count = self.valid_point_count
        eligible_count = int(np.count_nonzero(self.eligible_slices))
        return {
            "method": (
                "coverage-normalized polar slice integration"
                if self.scanner_tilt_degrees == 0.0
                else "tilt-corrected mean-height column polar integration"),
            "calibration_status": (
                "assumed_zero_shift"
                if self.axis_coordinate_mm is None
                else "axis_anchored_provisional"),
            "radial_shift_mm": 0.0 if self.axis_coordinate_mm is None else None,
            "axis_coordinate_mm": self.axis_coordinate_mm,
            "axis_coordinate_source": self.axis_coordinate_source,
            "scanner_tilt_degrees": self.scanner_tilt_degrees,
            "provisional_volume_mm3": self.provisional_volume_mm3,
            "provisional_volume_cm3": (
                self.provisional_volume_mm3 / 1000.0
                if self.provisional_volume_mm3 is not None else None),
            "provisional_volume_ml": (
                self.provisional_volume_mm3 / 1000.0
                if self.provisional_volume_mm3 is not None else None),
            "eligible_slice_count": eligible_count,
            "total_slice_count": int(self.x_mm.size),
            "eligible_slice_percent": (
                100.0 * eligible_count / self.x_mm.size if self.x_mm.size else 0.0),
            "integrated_height_mm": self.integrated_height_mm,
            "available_height_span_mm": self.available_height_span_mm,
            "integrated_height_percent": (
                100.0 * self.integrated_height_mm / self.available_height_span_mm
                if self.available_height_span_mm > 0 else 0.0),
            "valid_point_count": valid_count,
            "positive_radius_point_count": self.positive_radius_point_count,
            "nonpositive_radius_point_count": self.nonpositive_radius_point_count,
            "nonpositive_radius_percent_of_valid": (
                100.0 * self.nonpositive_radius_point_count / valid_count
                if valid_count else 0.0),
            "missing_values_interpolated": False,
            "warning": (
                "Assumption-based result: radial_shift_mm=0 is not calibrated. "
                "Provide an axis anchor before interpreting metric size or volume. "
                "The selected scanner-X ROI must contain product surface only."
                if self.axis_coordinate_mm is None else
                "Axis-depth compensation was applied, but laser-plane lateral "
                "offset and full alignment are not calibrated; volume remains "
                "provisional. The selected scanner-X ROI must contain product "
                "surface only."
            ),
        }


@dataclass
class ZeroShiftReconstruction:
    """Validated source plus deterministic zero-shift geometry operations."""

    source: RevolutionSource
    config: ZeroShiftConfig
    roi_start_x: int
    roi_stop_x_exclusive: int
    x_start_mm: float
    x_pitch_mm: float
    z_unit_mm: float
    volume: VolumeAnalysis
    point_count: int
    seam_metrics: dict[str, Any]

    @property
    def roi_width(self) -> int:
        return self.roi_stop_x_exclusive - self.roi_start_x

    def iter_point_blocks(self) -> Iterator[tuple[np.ndarray, np.ndarray]]:
        """Yield supported object-frame XYZ/RGB blocks without retaining them."""

        height = self.source.height
        luminance = self.source.luminance
        profile_count = self.source.profile_count
        roi = slice(self.roi_start_x, self.roi_stop_x_exclusive)
        x_coordinates = (
            self.x_start_mm
            + np.arange(self.source.x_points, dtype=np.float64) * self.x_pitch_mm)
        for profile_start in range(
                0, profile_count, self.config.profile_block_size):
            profile_stop = min(
                profile_start + self.config.profile_block_size, profile_count)
            raw = height[profile_start:profile_stop, roi]
            scanner_z_image = (
                raw.astype(np.float64) - 32768.0) * self.z_unit_mm
            # Preserve every valid measurement in this derived cloud. Signed
            # radii at/across the provisional axis remain explicit so the
            # operator can trim them later with the existing cleanup workflow.
            supported = raw != 0
            local_profiles, local_x = np.nonzero(supported)
            if not local_profiles.size:
                continue
            absolute_profiles = local_profiles + profile_start
            absolute_x = local_x + self.roi_start_x
            theta = (
                2.0 * np.pi * absolute_profiles.astype(np.float64) / profile_count)
            scanner_z = scanner_z_image[local_profiles, local_x]
            scanner_x = x_coordinates[absolute_x]
            scanner_depth, vertical = transform_scanner_plane(
                scanner_x, scanner_z, self.config)
            radius = physical_radius_from_axis(scanner_depth, self.config)
            points = np.empty((local_profiles.size, 3), dtype=np.float32)
            # Conventional object frame: Z is vertical. At theta=0 the
            # outward surface radius points along +Y. A clockwise table motion
            # is Rz(-theta), so its inverse Rz(+theta) gives X=-r*sin(theta).
            angular_x_sign = (
                -1.0 if self.config.rotation_direction == "clockwise" else 1.0)
            points[:, 0] = angular_x_sign * radius * np.sin(theta)
            points[:, 1] = radius * np.cos(theta)
            points[:, 2] = vertical
            if luminance is None:
                grayscale = np.full(local_profiles.size, 192, dtype=np.uint8)
            else:
                light = luminance[
                    profile_start:profile_stop, roi][local_profiles, local_x]
                grayscale = np.rint(
                    np.clip(light, 0, 1023) * (255.0 / 1023.0)
                ).astype(np.uint8)
            colors = np.repeat(grayscale[:, None], 3, axis=1)
            yield points, colors

    def sampled_points(
            self, maximum_points: int = 100_000) -> tuple[np.ndarray, np.ndarray]:
        """Return a deterministic display-only sample of emitted points."""

        if maximum_points < 1:
            raise ValueError("maximum sample points must be at least 1")
        stride = max(1, int(math.ceil(self.point_count / maximum_points)))
        point_blocks: list[np.ndarray] = []
        color_blocks: list[np.ndarray] = []
        offset = 0
        for points, colors in self.iter_point_blocks():
            first = (-offset) % stride
            point_blocks.append(points[first::stride])
            color_blocks.append(colors[first::stride])
            offset += points.shape[0]
        if not point_blocks:
            return (
                np.empty((0, 3), dtype=np.float32),
                np.empty((0, 3), dtype=np.uint8),
            )
        return np.concatenate(point_blocks), np.concatenate(color_blocks)

    def metadata(self) -> dict[str, Any]:
        axis_relation = (
            "-scanner X" if self.config.axis_height_sign == -1 else "+scanner X")
        axis_token = (
            "-scanner_x_mm" if self.config.axis_height_sign == -1
            else "+scanner_x_mm")
        if self.config.scanner_tilt_degrees == 0.0:
            ply_vertical = f"z={axis_token}"
        else:
            ply_vertical = (
                f"z=tilt_corrected_scanner_xz_"
                f"{self.config.scanner_tilt_degrees:+g}deg")
        tilt_radians = math.radians(float(self.config.scanner_tilt_degrees))
        axis_direction = [
            float(self.config.axis_height_sign * math.cos(tilt_radians)),
            0.0,
            float(self.config.surface_radial_sign * math.sin(tilt_radians)),
        ]
        reference = self.radius_reference_summary()
        axis_coordinate = self.config.axis_coordinate_mm
        calibration_status = (
            "assumed_zero_shift" if axis_coordinate is None
            else "axis_anchored_provisional")
        axis_source_label = {
            "not_provided": "zero shift assumed",
            "operator_estimate": "operator-supplied processed-axis estimate",
            "known_cylinder_reference": "known-cylinder reference",
            "physical_distance_calibration": (
                "calibrated scanner-housing-to-axis distance"),
        }[self.config.axis_coordinate_source]
        return {
            "schema_version": 7,
            "kind": "rotational_point_cloud",
            "phase": 4,
            "calibration_status": calibration_status,
            "trusted_metric_volume": False,
            "source_overlap_directory": str(self.source.overlap_directory),
            "source_session": str(self.source.source_session_directory),
            "source_raw_content_sha256": self.source.source_raw_content_sha256,
            "source_revolution_content_sha256": (
                self.source.revolution_content_sha256),
            "source_profile_count": self.source.profile_count,
            "source_x_roi": {
                "start_x_index": self.roi_start_x,
                "stop_x_index_exclusive": self.roi_stop_x_exclusive,
                "width": self.roi_width,
            },
            "configuration": asdict(self.config),
            "assumptions": {
                "radial_shift_mm": 0.0 if axis_coordinate is None else None,
                "axis_coordinate_corrected_scanner_depth_mm": axis_coordinate,
                "axis_coordinate_source": self.config.axis_coordinate_source,
                "axis_coordinate_source_description": axis_source_label,
                "axis_direction_scanner_xyz": axis_direction,
                "axis_point_scanner_xyz_mm": (
                    [0.0, 0.0, 0.0] if axis_coordinate is None else None),
                "scanner_plane_tilt_correction_degrees": (
                    self.config.scanner_tilt_degrees),
                "laser_plane_lateral_shift_mm": 0.0,
                "laser_plane_lateral_shift_status": "assumed_not_calibrated",
                "estimated_physical_sensor_to_axis_distance_mm": (
                    self.config.estimated_sensor_to_axis_distance_mm),
                "estimated_physical_distance_used_for_geometry": (
                    self.config.axis_coordinate_source
                    == "physical_distance_calibration"),
                "table_rotation": (
                    f"{self.config.rotation_direction} viewed from above"),
                "object_frame_transform": (
                    "signed outward radius, then inverse table rotation"),
                "product_dimensions_used": False,
                "validation_reference_used_for_geometry": False,
            },
            "coordinate_convention": {
                "x": "object horizontal coordinate (mm)",
                "y": "object horizontal coordinate; +Y at profile zero (mm)",
                "z": (
                    f"tilt-corrected vertical coordinate from {axis_relation} "
                    "and scanner Z (mm)"),
                "units": "mm",
                "ply_comment": (
                    "x=object_horizontal_x_mm y=object_horizontal_y_mm "
                    f"{ply_vertical}; outward signed radius; "
                    + (
                        "zero radial shift assumed"
                        if axis_coordinate is None else
                        "axis depth compensated; lateral shift assumed zero")),
            },
            "point_count": self.point_count,
            "seam_metrics": self.seam_metrics,
            "volume": self.volume.summary(),
            "validation_reference": reference,
            "raw_points_preserved": True,
            "interpolation_applied_to_cloud": False,
            "cloud_filter": {
                "rule": "all raw-valid ROI height samples",
                "excluded_nonpositive_radius_points": 0,
                "retained_nonpositive_radius_points": (
                    self.volume.nonpositive_radius_point_count),
                "operator_cleanup_required": True,
            },
        }

    def radius_reference_summary(self) -> dict[str, Any] | None:
        """Compare, but never fit, the reconstructed radius to a supplied value."""

        reference = self.config.validation_reference_radius_mm
        if reference is None:
            return None
        usable = (
            self.volume.eligible_slices
            & np.isfinite(self.volume.slice_area_mm2)
            & (self.volume.slice_area_mm2 > 0.0))
        equivalent = np.sqrt(self.volume.slice_area_mm2[usable] / np.pi)
        if not equivalent.size:
            observed = lower = upper = None
            error = error_percent = None
        else:
            observed = float(np.median(equivalent))
            lower, upper = (
                float(value) for value in np.percentile(equivalent, (10.0, 90.0)))
            error = observed - float(reference)
            error_percent = 100.0 * error / float(reference)
        return {
            "role": "comparison_only_not_used_for_calibration_or_geometry",
            "provided_reference_radius_mm": float(reference),
            "observed_equivalent_radius_mm": observed,
            "observed_zero_shift_equivalent_radius_mm": observed,
            "observed_slice_p10_mm": lower,
            "observed_slice_p90_mm": upper,
            "difference_observed_minus_reference_mm": error,
            "difference_percent_of_reference": error_percent,
        }


def _hash_named_arrays(arrays: dict[str, np.ndarray | None]) -> str:
    digest = hashlib.sha256()
    for name in sorted(arrays):
        digest.update(name.encode("utf-8"))
        array = arrays[name]
        if array is None:
            digest.update(b"NONE")
            continue
        contiguous = np.ascontiguousarray(array)
        digest.update(str(contiguous.dtype).encode("ascii"))
        digest.update(str(contiguous.shape).encode("ascii"))
        digest.update(contiguous.tobytes())
    return digest.hexdigest()


def _resolve_overlap_directory(path: Path) -> Path:
    path = Path(path).resolve()
    if ((path / "one_revolution.npz").is_file()
            and (path / "one_revolution_metadata.json").is_file()):
        return path
    if not path.is_dir():
        raise FileNotFoundError(f"Phase 3 result/session does not exist: {path}")
    candidates = [
        directory for directory in path.iterdir()
        if directory.is_dir()
        and (directory / "one_revolution.npz").is_file()
        and (directory / "one_revolution_metadata.json").is_file()
    ]
    if not candidates:
        raise FileNotFoundError(
            f"no accepted Phase 3 one-revolution result found below {path}")
    return max(candidates, key=lambda value: value.stat().st_mtime)


def load_phase3_revolution(path: Path) -> RevolutionSource:
    """Load and cross-check an accepted one-revolution result against raw data."""

    overlap_directory = _resolve_overlap_directory(path)
    with (overlap_directory / "one_revolution_metadata.json").open(
            "r", encoding="utf-8") as handle:
        phase3_metadata = json.load(handle)
    overlap_result = phase3_metadata.get("overlap_result", {})
    if not overlap_result.get("accepted"):
        raise ValueError("Phase 3 overlap result is not accepted")
    if not phase3_metadata.get("raw_values_preserved"):
        raise ValueError("Phase 3 result does not assert preserved raw values")

    with np.load(overlap_directory / "one_revolution.npz") as arrays:
        required = (
            "height", "trigger_counts", "encoder_counts",
            "timer_counts_0_1_ms", "z_phase_flags")
        missing = [name for name in required if name not in arrays.files]
        if missing:
            raise ValueError(
                "one-revolution artifact is missing: " + ", ".join(missing))
        height = arrays["height"].copy()
        luminance = arrays["luminance"].copy() if "luminance" in arrays.files else None
        trigger_counts = arrays["trigger_counts"].copy()
        encoder_counts = arrays["encoder_counts"].copy()
        timer_counts = arrays["timer_counts_0_1_ms"].copy()
        z_phase_flags = arrays["z_phase_flags"].copy()
    if height.ndim != 2 or height.dtype != np.uint16:
        raise ValueError("one-revolution height must be a 2D uint16 array")
    profile_count = height.shape[0]
    if profile_count != int(phase3_metadata.get("profile_count", -1)):
        raise ValueError("one-revolution profile count disagrees with metadata")
    if luminance is not None and luminance.shape != height.shape:
        raise ValueError("one-revolution luminance shape does not match height")
    for name, array in (
            ("trigger counts", trigger_counts),
            ("encoder counts", encoder_counts),
            ("timer counts", timer_counts),
            ("Z-phase flags", z_phase_flags)):
        if np.asarray(array).reshape(-1).size != profile_count:
            raise ValueError(f"one-revolution {name} length is invalid")

    # Standard Phase 3 outputs are nested immediately below their source session.
    session_directory = overlap_directory.parent
    if not ((session_directory / "metadata.json").is_file()
            and (session_directory / "raw_scan.npz").is_file()):
        source_text = phase3_metadata.get("source_session")
        if not source_text:
            raise FileNotFoundError("Phase 3 metadata does not locate its source session")
        source_path = Path(source_text)
        session_directory = (
            source_path.resolve() if source_path.is_absolute()
            else (Path(__file__).resolve().parent / source_path).resolve())
    source_session = RotationScanSession.load(session_directory)
    expected_source_hash = str(phase3_metadata["source_raw_content_sha256"])
    actual_source_hash = source_session.content_sha256()
    if actual_source_hash != expected_source_hash:
        raise ValueError("Phase 3 source raw hash does not match its source session")
    source_start = int(phase3_metadata["source_start_profile"])
    source_stop = int(phase3_metadata["source_stop_profile_exclusive"])
    if source_stop - source_start != profile_count:
        raise ValueError("Phase 3 source slice bounds do not match profile count")
    comparisons: tuple[tuple[str, np.ndarray, np.ndarray], ...] = (
        ("height", height, source_session.height[source_start:source_stop]),
        ("trigger counts", trigger_counts,
         source_session.trigger_counts[source_start:source_stop]),
        ("encoder counts", encoder_counts,
         source_session.encoder_counts[source_start:source_stop]),
        ("timer counts", timer_counts,
         source_session.timer_counts[source_start:source_stop]),
        ("Z-phase flags", z_phase_flags,
         source_session.z_phase_flags[source_start:source_stop]),
    )
    for name, derived, original in comparisons:
        if not np.array_equal(derived, original):
            raise ValueError(f"Phase 3 {name} differs from the authoritative source")
    source_luminance = (
        source_session.luminance[source_start:source_stop]
        if source_session.luminance is not None else None)
    if ((luminance is None) != (source_luminance is None)
            or (luminance is not None
                and not np.array_equal(luminance, source_luminance))):
        raise ValueError("Phase 3 luminance differs from the authoritative source")

    named_arrays = {
        "height": height,
        "luminance": luminance,
        "trigger_counts": trigger_counts,
        "encoder_counts": encoder_counts,
        "timer_counts_0_1_ms": timer_counts,
        "z_phase_flags": z_phase_flags,
    }
    for array in named_arrays.values():
        if array is not None:
            array.setflags(write=False)
    return RevolutionSource(
        height=height,
        luminance=luminance,
        trigger_counts=trigger_counts,
        encoder_counts=encoder_counts,
        timer_counts=timer_counts,
        z_phase_flags=z_phase_flags,
        overlap_directory=overlap_directory,
        source_session_directory=session_directory,
        phase3_metadata=phase3_metadata,
        session_metadata=source_session.metadata,
        source_raw_content_sha256=actual_source_hash,
        revolution_content_sha256=_hash_named_arrays(named_arrays),
    )


def _roi_from_source(
        source: RevolutionSource,
        config: ZeroShiftConfig) -> tuple[int, int]:
    if config.roi_start_x is None:
        result = source.phase3_metadata.get("overlap_result", {})
        start = int(result.get("roi_start_x", 0))
        stop = int(result.get("roi_stop_x_exclusive", source.x_points))
    else:
        start = int(config.roi_start_x)
        stop = int(config.roi_stop_x_exclusive)
    if start < 0 or stop > source.x_points or stop <= start:
        raise ValueError("reconstruction X ROI is outside the scanner profile")
    if stop - start < 2:
        raise ValueError("reconstruction X ROI must contain at least two samples")
    return start, stop


def _volume_analysis(
        source: RevolutionSource,
        config: ZeroShiftConfig,
        roi_start: int,
        roi_stop: int,
        x_start_mm: float,
        x_pitch_mm: float,
        z_unit_mm: float,
) -> VolumeAnalysis:
    raw = source.height[:, roi_start:roi_stop]
    valid = raw != 0
    scanner_z = (
        raw.astype(np.float64) - 32768.0) * z_unit_mm
    scanner_x = (
        x_start_mm + np.arange(roi_start, roi_stop, dtype=np.float64) * x_pitch_mm)
    scanner_depth, corrected_height = transform_scanner_plane(
        scanner_x[None, :], scanner_z, config)
    signed_radius = physical_radius_from_axis(scanner_depth, config)
    positive = valid & (signed_radius > 0.0)
    valid_counts = np.count_nonzero(valid, axis=0)
    positive_counts = np.count_nonzero(positive, axis=0)
    valid_coverage = valid_counts.astype(np.float64) / source.profile_count
    positive_coverage = positive_counts.astype(np.float64) / source.profile_count
    squared_sum = np.where(positive, signed_radius * signed_radius, 0.0).sum(axis=0)
    slice_area = np.divide(
        np.pi * squared_sum,
        positive_counts,
        out=np.full(positive_counts.shape, np.nan, dtype=np.float64),
        where=positive_counts > 0,
    )
    eligible = positive_coverage >= config.minimum_slice_coverage
    height_sum = np.where(positive, corrected_height, 0.0).sum(axis=0)
    x_mm = np.divide(
        height_sum,
        positive_counts,
        out=(
            math.cos(math.radians(config.scanner_tilt_degrees))
            * config.axis_height_sign * scanner_x),
        where=positive_counts > 0,
    )
    adjacent = eligible[:-1] & eligible[1:]
    segment_height = np.abs(np.diff(x_mm))
    segment_volumes = (
        0.5 * (slice_area[:-1] + slice_area[1:]) * segment_height)
    provisional_volume = (
        float(np.sum(segment_volumes[adjacent])) if np.any(adjacent) else None)
    return VolumeAnalysis(
        x_mm=x_mm.astype(np.float64),
        valid_coverage=valid_coverage,
        positive_radius_coverage=positive_coverage,
        slice_area_mm2=slice_area,
        eligible_slices=eligible,
        provisional_volume_mm3=provisional_volume,
        integrated_height_mm=float(np.sum(segment_height[adjacent])),
        available_height_span_mm=(
            float(np.max(x_mm) - np.min(x_mm)) if x_mm.size else 0.0),
        valid_point_count=int(np.count_nonzero(valid)),
        positive_radius_point_count=int(np.count_nonzero(positive)),
        nonpositive_radius_point_count=int(np.count_nonzero(valid & ~positive)),
        scanner_tilt_degrees=float(config.scanner_tilt_degrees),
        axis_coordinate_mm=(
            None if config.axis_coordinate_mm is None
            else float(config.axis_coordinate_mm)),
        axis_coordinate_source=config.axis_coordinate_source,
    )


def _seam_metrics(
        source: RevolutionSource,
        config: ZeroShiftConfig,
        roi_start: int,
        roi_stop: int,
        x_start_mm: float,
        x_pitch_mm: float,
        z_unit_mm: float,
) -> dict[str, Any]:
    first = source.height[0, roi_start:roi_stop]
    last = source.height[-1, roi_start:roi_stop]
    common = (first != 0) & (last != 0)
    if not np.any(common):
        closing_median = None
        closing_p95 = None
        common_count = 0
    else:
        scanner_x = (
            x_start_mm
            + np.arange(roi_start, roi_stop, dtype=np.float64)[common]
            * x_pitch_mm)
        first_z = (first[common].astype(np.float64) - 32768.0) * z_unit_mm
        last_z = (last[common].astype(np.float64) - 32768.0) * z_unit_mm
        first_depth, first_height = transform_scanner_plane(
            scanner_x, first_z, config)
        last_depth, last_height = transform_scanner_plane(
            scanner_x, last_z, config)
        first_radius = physical_radius_from_axis(first_depth, config)
        last_radius = physical_radius_from_axis(last_depth, config)
        theta_last = 2.0 * np.pi * (source.profile_count - 1) / source.profile_count
        angular_x_sign = (
            -1.0 if config.rotation_direction == "clockwise" else 1.0)
        last_x = angular_x_sign * last_radius * np.sin(theta_last)
        last_y = last_radius * np.cos(theta_last)
        distances = np.sqrt(
            last_x * last_x
            + (last_y - first_radius) ** 2
            + (last_height - first_height) ** 2)
        closing_median = float(np.median(distances))
        closing_p95 = float(np.percentile(distances, 95.0))
        common_count = int(distances.size)
    phase3_metrics = source.phase3_metadata.get(
        "overlap_result", {}).get("metrics", {}).get("detailed_best_shift", {})
    return {
        "closing_edge_common_x_samples": common_count,
        "closing_edge_distance_median_mm": closing_median,
        "closing_edge_distance_p95_mm": closing_p95,
        "closing_edge_compares_adjacent_angles_not_duplicate_profiles": True,
        "phase3_repeat_height_median_absolute_error_mm": (
            phase3_metrics.get("height_median_absolute_error_mm")),
        "phase3_repeat_luminance_correlation": (
            phase3_metrics.get("luminance_correlation")),
        "phase3_repeat_valid_mask_iou": phase3_metrics.get("valid_mask_iou"),
    }


def build_zero_shift_reconstruction(
        source: RevolutionSource,
        config: ZeroShiftConfig | None = None,
) -> ZeroShiftReconstruction:
    config = (config or ZeroShiftConfig()).validate()
    profile_info = source.session_metadata.get("profile_metadata", {})
    try:
        x_start_mm = float(profile_info["x_start_mm"])
        x_pitch_mm = float(profile_info["x_pitch_mm"])
        z_unit_mm = float(profile_info["z_unit_mm"])
    except (KeyError, TypeError, ValueError) as error:
        raise ValueError("source session is missing metric profile metadata") from error
    if x_pitch_mm <= 0 or z_unit_mm <= 0:
        raise ValueError("source X pitch and Z unit must be positive")
    roi_start, roi_stop = _roi_from_source(source, config)
    volume = _volume_analysis(
        source, config, roi_start, roi_stop,
        x_start_mm, x_pitch_mm, z_unit_mm)
    # The cloud preserves all valid measurements. The provisional volume still
    # uses only positive signed radii and reports the rest separately.
    point_count = volume.valid_point_count
    if point_count == 0:
        raise ValueError("reconstruction ROI contains no valid height measurements")
    seam = _seam_metrics(
        source, config, roi_start, roi_stop,
        x_start_mm, x_pitch_mm, z_unit_mm)
    return ZeroShiftReconstruction(
        source=source,
        config=config,
        roi_start_x=roi_start,
        roi_stop_x_exclusive=roi_stop,
        x_start_mm=x_start_mm,
        x_pitch_mm=x_pitch_mm,
        z_unit_mm=z_unit_mm,
        volume=volume,
        point_count=point_count,
        seam_metrics=seam,
    )


def _combined_cloud_hash(point_sha256: str, color_sha256: str) -> str:
    digest = hashlib.sha256()
    digest.update(b"float32-xyz")
    digest.update(point_sha256.encode("ascii"))
    digest.update(b"uint8-rgb")
    digest.update(color_sha256.encode("ascii"))
    return digest.hexdigest()


def write_rotational_ply(
        path: Path,
        reconstruction: ZeroShiftReconstruction,
) -> dict[str, Any]:
    """Write a binary PLY in profile blocks and return verifiable hashes."""

    path = Path(path)
    if path.suffix.lower() != ".ply":
        raise ValueError("Phase 4 rotational cloud output must use .ply")
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_name(path.name + ".tmp")
    comment = reconstruction.metadata()["coordinate_convention"]["ply_comment"]
    header = (
        "ply\n"
        "format binary_little_endian 1.0\n"
        f"comment {comment}\n"
        f"element vertex {reconstruction.point_count}\n"
        "property float x\nproperty float y\nproperty float z\n"
        "property uchar red\nproperty uchar green\nproperty uchar blue\n"
        "end_header\n"
    ).encode("ascii")
    point_digest = hashlib.sha256()
    color_digest = hashlib.sha256()
    written = 0
    minimum = np.full(3, np.inf, dtype=np.float64)
    maximum = np.full(3, -np.inf, dtype=np.float64)
    try:
        with temporary.open("wb") as handle:
            handle.write(header)
            for points, colors in reconstruction.iter_point_blocks():
                block = np.empty(points.shape[0], dtype=PLY_VERTEX_DTYPE)
                block["x"], block["y"], block["z"] = points.T
                block["red"], block["green"], block["blue"] = colors.T
                handle.write(block.tobytes())
                point_digest.update(np.ascontiguousarray(points).tobytes())
                color_digest.update(np.ascontiguousarray(colors).tobytes())
                minimum = np.minimum(minimum, np.min(points, axis=0))
                maximum = np.maximum(maximum, np.max(points, axis=0))
                written += points.shape[0]
        if written != reconstruction.point_count:
            raise RuntimeError(
                f"rotational writer expected {reconstruction.point_count} points, "
                f"wrote {written}")
        temporary.replace(path)
    except Exception:
        temporary.unlink(missing_ok=True)
        raise
    point_hash = point_digest.hexdigest()
    color_hash = color_digest.hexdigest()
    return {
        "point_count": written,
        "point_sha256": point_hash,
        "color_sha256": color_hash,
        "content_sha256": _combined_cloud_hash(point_hash, color_hash),
        "record_size_bytes": PLY_VERTEX_DTYPE.itemsize,
        "file_size_bytes": path.stat().st_size,
        "bounds": {
            "minimum": minimum.astype(float).tolist(),
            "maximum": maximum.astype(float).tolist(),
        },
    }


def verify_rotational_ply(
        path: Path,
        expected: dict[str, Any],
        read_block_points: int = 250_000,
) -> dict[str, Any]:
    """Stream-reload the binary PLY and verify point/color hashes."""

    path = Path(path)
    if read_block_points < 1:
        raise ValueError("verification block size must be at least 1")
    point_digest = hashlib.sha256()
    color_digest = hashlib.sha256()
    with path.open("rb") as handle:
        vertex_count = None
        while True:
            line = handle.readline()
            if not line:
                raise ValueError("PLY header ended before end_header")
            decoded = line.decode("ascii").strip()
            if decoded.startswith("element vertex "):
                vertex_count = int(decoded.rsplit(" ", 1)[1])
            if decoded == "end_header":
                break
        if vertex_count is None:
            raise ValueError("PLY header has no vertex count")
        read_count = 0
        while read_count < vertex_count:
            count = min(read_block_points, vertex_count - read_count)
            payload = handle.read(count * PLY_VERTEX_DTYPE.itemsize)
            if len(payload) != count * PLY_VERTEX_DTYPE.itemsize:
                raise ValueError("PLY vertex payload is truncated")
            block = np.frombuffer(payload, dtype=PLY_VERTEX_DTYPE)
            points = np.column_stack((block["x"], block["y"], block["z"])).astype(
                np.float32, copy=False)
            colors = np.column_stack(
                (block["red"], block["green"], block["blue"])).astype(
                    np.uint8, copy=False)
            if not np.all(np.isfinite(points)):
                raise ValueError("PLY contains non-finite coordinates")
            point_digest.update(np.ascontiguousarray(points).tobytes())
            color_digest.update(np.ascontiguousarray(colors).tobytes())
            read_count += count
        if handle.read(1):
            raise ValueError("PLY contains unexpected trailing data")
    actual = {
        "point_count": read_count,
        "point_sha256": point_digest.hexdigest(),
        "color_sha256": color_digest.hexdigest(),
    }
    actual["content_sha256"] = _combined_cloud_hash(
        actual["point_sha256"], actual["color_sha256"])
    for key in ("point_count", "point_sha256", "color_sha256", "content_sha256"):
        if actual[key] != expected[key]:
            raise ValueError(f"PLY reload verification failed for {key}")
    actual["verified"] = True
    return actual


def save_reconstruction_artifacts(
        reconstruction: ZeroShiftReconstruction,
        output_directory: Path,
        write_cloud: bool = True,
) -> Path:
    """Save a new derived result directory without modifying any source."""

    output_directory = Path(output_directory)
    output_directory.mkdir(parents=True, exist_ok=False)
    source_hash_before = reconstruction.source.revolution_content_sha256
    cloud_report = None
    cloud_path = output_directory / (
        "rotational_cloud_zero_shift.ply"
        if reconstruction.config.axis_coordinate_mm is None
        else "rotational_cloud_axis_compensated.ply")
    if write_cloud:
        cloud_report = write_rotational_ply(cloud_path, reconstruction)
        cloud_report["reload_verification"] = verify_rotational_ply(
            cloud_path, cloud_report)

    np.savez_compressed(
        output_directory / "reconstruction_diagnostics.npz",
        x_mm=reconstruction.volume.x_mm,
        valid_coverage=reconstruction.volume.valid_coverage,
        positive_radius_coverage=reconstruction.volume.positive_radius_coverage,
        slice_area_mm2=reconstruction.volume.slice_area_mm2,
        eligible_slices=reconstruction.volume.eligible_slices,
    )
    metadata = reconstruction.metadata()
    metadata.update({
        "created_local_time": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
        "cloud": cloud_report,
    })
    metadata_path = output_directory / "reconstruction_metadata.json"
    with metadata_path.open("w", encoding="utf-8") as handle:
        json.dump(metadata, handle, indent=2, allow_nan=False)
        handle.write("\n")
    if cloud_report is not None:
        cloud_sidecar = {
            "schema_version": 1,
            "kind": "rotational_point_cloud",
            "display_name": "Rotational 3D cloud",
            "source_reconstruction": str(output_directory),
            "source_reconstruction_metadata": str(metadata_path),
            "source_session": str(reconstruction.source.source_session_directory),
            "source_raw_content_sha256": (
                reconstruction.source.source_raw_content_sha256),
            "source_revolution_content_sha256": (
                reconstruction.source.revolution_content_sha256),
            "coordinate_convention": metadata["coordinate_convention"],
            "calibration_status": metadata["calibration_status"],
            "trusted_metric_volume": False,
            "export_file": cloud_path.name,
            "export_format": "ply",
            "point_count": cloud_report["point_count"],
            "point_dtype": "float32",
            "color_dtype": "uint8",
            "streamed_content_sha256": cloud_report["content_sha256"],
            "cleanup_history": [],
            "bounds": cloud_report["bounds"],
            "created_local_time": metadata["created_local_time"],
            "raw_points_preserved": True,
            "interpolation_applied": False,
        }
        with cloud_path.with_suffix(".json").open("w", encoding="utf-8") as handle:
            json.dump(cloud_sidecar, handle, indent=2, allow_nan=False)
            handle.write("\n")
    if reconstruction.source.revolution_content_sha256 != source_hash_before:
        raise RuntimeError("source one-revolution artifact changed during reconstruction")
    return output_directory
