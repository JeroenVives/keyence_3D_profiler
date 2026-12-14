"""Flat point-cloud conversion, export, preview, and derived cleanup tools."""

from __future__ import annotations

import hashlib
import json
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Iterable

import numpy as np

from scan_data import RotationScanSession


COORDINATE_CONVENTION = {
    "x": "scanner_x_mm",
    "y": "profile_index_in_requested_window",
    "z": "scanner_z_mm",
    "units": {"x": "mm", "y": "index", "z": "mm"},
    "missing_data": "omitted; raw height value 0 is invalid",
    "interpolation": "none",
}


def _load_open3d() -> Any:
    try:
        import open3d as o3d
    except ImportError as error:
        raise RuntimeError(
            "Open3D is required for interactive preview and cleanup; install "
            "the dependencies from requirements.txt") from error
    return o3d


@dataclass
class FlatPointCloud:
    """A flat scan with explicit mixed coordinate units and grayscale colors."""

    points: np.ndarray
    colors: np.ndarray
    metadata: dict[str, Any]
    cleanup_history: list[dict[str, Any]] = field(default_factory=list)

    def validate(self) -> "FlatPointCloud":
        self.points = np.asarray(self.points, dtype=np.float32)
        self.colors = np.asarray(self.colors, dtype=np.uint8)
        if self.points.ndim != 2 or self.points.shape[1:] != (3,):
            raise ValueError("points must have shape (N, 3)")
        if self.colors.shape != self.points.shape:
            raise ValueError("colors must have shape (N, 3) and match points")
        if self.points.shape[0] == 0:
            raise ValueError("point cloud contains no points")
        if not np.all(np.isfinite(self.points)):
            raise ValueError("point cloud contains non-finite coordinates")
        self.cleanup_history = [dict(value) for value in self.cleanup_history]
        return self

    @property
    def point_count(self) -> int:
        return int(self.points.shape[0])

    def content_sha256(self) -> str:
        self.validate()
        digest = hashlib.sha256()
        for array in (self.points, self.colors):
            contiguous = np.ascontiguousarray(array)
            digest.update(str(contiguous.dtype).encode("ascii"))
            digest.update(str(contiguous.shape).encode("ascii"))
            digest.update(contiguous.tobytes())
        return digest.hexdigest()

    def preview_copy(self, max_points: int = 300_000) -> "FlatPointCloud":
        if max_points < 1:
            raise ValueError("preview max points must be at least 1")
        stride = max(1, int(np.ceil(self.point_count / max_points)))
        metadata = dict(self.metadata)
        metadata["preview"] = {
            "source_point_count": self.point_count,
            "stride": stride,
            "display_only_downsampling": True,
        }
        return FlatPointCloud(
            points=self.points[::stride].copy(),
            colors=self.colors[::stride].copy(),
            metadata=metadata,
            cleanup_history=list(self.cleanup_history),
        ).validate()

    def to_open3d(self, max_points: int | None = None) -> Any:
        cloud = self.preview_copy(max_points) if max_points else self
        o3d = _load_open3d()
        geometry = o3d.geometry.PointCloud()
        geometry.points = o3d.utility.Vector3dVector(
            cloud.points.astype(np.float64, copy=False))
        geometry.colors = o3d.utility.Vector3dVector(
            cloud.colors.astype(np.float64) / 255.0)
        return geometry

    def derived(
            self,
            keep_mask: np.ndarray,
            operation: dict[str, Any]) -> "FlatPointCloud":
        """Create a new cloud and history entry without modifying this cloud."""

        keep_mask = np.asarray(keep_mask, dtype=np.bool_).reshape(-1)
        if keep_mask.size != self.point_count:
            raise ValueError("cleanup mask length must match point count")
        kept = int(np.count_nonzero(keep_mask))
        if kept == 0:
            raise ValueError("cleanup operation would remove every point")
        entry = dict(operation)
        entry.update({
            "input_points": self.point_count,
            "output_points": kept,
            "removed_points": self.point_count - kept,
            "parent_content_sha256": self.content_sha256(),
        })
        metadata = dict(self.metadata)
        metadata["derived_from_content_sha256"] = self.content_sha256()
        metadata["raw_points_preserved"] = False
        metadata["derived_cleanup"] = True
        return FlatPointCloud(
            points=self.points[keep_mask].copy(),
            colors=self.colors[keep_mask].copy(),
            metadata=metadata,
            cleanup_history=[*self.cleanup_history, entry],
        ).validate()


def _session_window(session: RotationScanSession) -> tuple[int, int]:
    window = session.metadata.get("acquisition_window", {})
    start = int(window.get("start_profile_index", 0))
    stop = int(window.get("stop_profile_index_exclusive", session.profile_count))
    if start < 0 or stop <= start or stop > session.profile_count:
        raise ValueError("session contains an invalid or empty acquisition window")
    return start, stop


def build_flat_point_cloud(
        session: RotationScanSession,
        source_session: str | Path | None = None) -> FlatPointCloud:
    """Convert every valid requested-window sample without interpolation."""

    session.validate()
    start, stop = _session_window(session)
    height = session.height[start:stop]
    luminance = session.luminance[start:stop] if session.luminance is not None else None
    profile_info = session.metadata.get("profile_metadata", {})
    try:
        x_start_mm = float(profile_info["x_start_mm"])
        x_pitch_mm = float(profile_info["x_pitch_mm"])
        z_unit_mm = float(profile_info["z_unit_mm"])
    except KeyError as error:
        raise ValueError(f"session profile metadata is missing {error.args[0]}") from error
    if x_pitch_mm <= 0 or z_unit_mm <= 0:
        raise ValueError("session X pitch and Z unit must be greater than zero")

    valid = height != 0
    valid_per_profile = np.count_nonzero(valid, axis=1)
    point_count = int(valid_per_profile.sum())
    if point_count == 0:
        raise ValueError("requested acquisition window contains no valid height points")
    points = np.empty((point_count, 3), dtype=np.float32)
    colors = np.empty((point_count, 3), dtype=np.uint8)
    x_coordinates = (
        x_start_mm + np.arange(height.shape[1], dtype=np.float64) * x_pitch_mm)

    cursor = 0
    for profile_index, row_count in enumerate(valid_per_profile):
        row_count = int(row_count)
        if row_count == 0:
            continue
        x_indices = np.flatnonzero(valid[profile_index])
        row_slice = slice(cursor, cursor + row_count)
        points[row_slice, 0] = x_coordinates[x_indices]
        points[row_slice, 1] = profile_index
        points[row_slice, 2] = (
            height[profile_index, x_indices].astype(np.float64) - 32768.0
        ) * z_unit_mm
        if luminance is None:
            grayscale = np.full(row_count, 192, dtype=np.uint8)
        else:
            grayscale = np.rint(
                np.clip(luminance[profile_index, x_indices], 0, 1023)
                * (255.0 / 1023.0)
            ).astype(np.uint8)
        colors[row_slice] = grayscale[:, None]
        cursor += row_count

    metadata = {
        "schema_version": 1,
        "kind": "flat_unwrapped_point_cloud",
        "source_session": str(source_session) if source_session is not None else None,
        "source_raw_content_sha256": session.content_sha256(),
        "source_window": {
            "start_profile_index": start,
            "stop_profile_index_exclusive": stop,
            "profile_count": stop - start,
            "valid_point_count": point_count,
        },
        "coordinate_convention": COORDINATE_CONVENTION,
        "color_mapping": {
            "source": "LJ-X luminance" if luminance is not None else "neutral fallback",
            "source_range": [0, 1023] if luminance is not None else None,
            "export_range": [0, 255],
            "mapping": "round(clip(luminance, 0, 1023) * 255 / 1023)",
            "channels": "grayscale RGB",
        },
        "raw_points_preserved": True,
        "interpolation_applied": False,
    }
    return FlatPointCloud(points, colors, metadata).validate()


def flat_cloud_selection_mask(
        session: RotationScanSession,
        cloud: FlatPointCloud,
) -> tuple[np.ndarray, dict[str, Any]]:
    """Map a provenance-linked flat cloud back to raw profile/X samples.

    Cleaned cloud coordinates select samples only. The overlap detector still
    reads height and luminance from the immutable raw session.
    """

    session.validate()
    cloud.validate()
    metadata = cloud.metadata
    if metadata.get("kind") != "flat_unwrapped_point_cloud":
        raise ValueError(
            "overlap selection requires a flat/unwrapped cloud created from "
            "a raw session; imported and rotational clouds are not supported")
    expected_cloud_hash = metadata.get("content_sha256")
    actual_cloud_hash = cloud.content_sha256()
    if expected_cloud_hash != actual_cloud_hash:
        raise ValueError(
            "selected cloud content does not match its provenance sidecar")
    raw_hash = session.content_sha256()
    if metadata.get("source_raw_content_sha256") != raw_hash:
        raise ValueError(
            "selected cloud was not created from this raw scan revision")

    window_start, window_stop = _session_window(session)
    source_window = metadata.get("source_window", {})
    expected_window = (
        int(source_window.get("start_profile_index", -1)),
        int(source_window.get("stop_profile_index_exclusive", -1)),
    )
    if expected_window != (window_start, window_stop):
        raise ValueError(
            "selected cloud acquisition window does not match the raw scan")

    profile_info = session.metadata.get("profile_metadata", {})
    try:
        x_start_mm = float(profile_info["x_start_mm"])
        x_pitch_mm = float(profile_info["x_pitch_mm"])
        z_unit_mm = float(profile_info["z_unit_mm"])
    except (KeyError, TypeError, ValueError) as error:
        raise ValueError(
            "raw session lacks the profile calibration needed to map the cloud") \
            from error
    if x_pitch_mm <= 0 or z_unit_mm <= 0:
        raise ValueError("raw session profile calibration must be positive")

    local_profile_float = cloud.points[:, 1].astype(np.float64)
    local_profiles = np.rint(local_profile_float).astype(np.int64)
    if np.any(np.abs(local_profile_float - local_profiles) > 1e-4):
        raise ValueError(
            "selected cloud Y coordinates are no longer integer profile indices")
    x_float = (
        cloud.points[:, 0].astype(np.float64) - x_start_mm) / x_pitch_mm
    x_indices = np.rint(x_float).astype(np.int64)
    if np.any(np.abs(x_float - x_indices) > 1e-3):
        raise ValueError(
            "selected cloud X coordinates no longer match raw scanner pixels")

    profile_count = window_stop - window_start
    x_points = session.x_points
    if (np.any(local_profiles < 0) or np.any(local_profiles >= profile_count)
            or np.any(x_indices < 0) or np.any(x_indices >= x_points)):
        raise ValueError("selected cloud contains coordinates outside the raw scan")
    flat_indices = local_profiles * x_points + x_indices
    if np.unique(flat_indices).size != cloud.point_count:
        raise ValueError("selected cloud maps multiple points to the same raw sample")

    absolute_profiles = local_profiles + window_start
    raw_values = session.height[absolute_profiles, x_indices]
    if np.any(raw_values == 0):
        raise ValueError("selected cloud maps to invalid raw height samples")
    expected_z = (
        raw_values.astype(np.float64) - 32768.0) * z_unit_mm
    z_tolerance_mm = max(1e-4, z_unit_mm * 0.25)
    if np.any(np.abs(cloud.points[:, 2].astype(np.float64) - expected_z)
              > z_tolerance_mm):
        raise ValueError(
            "selected cloud Z coordinates do not match the authoritative raw scan")

    mask = np.zeros((profile_count, x_points), dtype=np.bool_)
    mask[local_profiles, x_indices] = True
    raw_valid_count = int(np.count_nonzero(
        session.height[window_start:window_stop] != 0))
    selected_profiles = np.flatnonzero(np.any(mask, axis=1))
    selected_x = np.flatnonzero(np.any(mask, axis=0))
    provenance = {
        "mode": "cleaned_flat_cloud_sample_mask",
        "source_cloud_content_sha256": actual_cloud_hash,
        "source_raw_content_sha256": raw_hash,
        "cleanup_history": cloud.cleanup_history,
        "cleanup_step_count": len(cloud.cleanup_history),
        "selected_point_count": cloud.point_count,
        "raw_valid_point_count": raw_valid_count,
        "selected_fraction_of_raw_valid": (
            cloud.point_count / raw_valid_count if raw_valid_count else 0.0),
        "selected_profile_start": int(selected_profiles[0]),
        "selected_profile_stop_exclusive": int(selected_profiles[-1] + 1),
        "selected_x_start": int(selected_x[0]),
        "selected_x_stop_exclusive": int(selected_x[-1] + 1),
        "raw_measurements_used_for_detection": True,
        "cloud_coordinates_used_as_measurements": False,
    }
    return mask, provenance


def crop_box(
        cloud: FlatPointCloud,
        minimum: Iterable[float],
        maximum: Iterable[float],
        keep_inside: bool = True) -> FlatPointCloud:
    minimum_array = np.asarray(tuple(minimum), dtype=np.float64)
    maximum_array = np.asarray(tuple(maximum), dtype=np.float64)
    if minimum_array.shape != (3,) or maximum_array.shape != (3,):
        raise ValueError("box bounds must each contain three coordinates")
    if np.any(maximum_array <= minimum_array):
        raise ValueError("every box maximum must be greater than its minimum")
    inside = np.all(
        (cloud.points >= minimum_array) & (cloud.points <= maximum_array), axis=1)
    keep = inside if keep_inside else ~inside
    return cloud.derived(keep, {
        "operation": "box_crop",
        "minimum": minimum_array.tolist(),
        "maximum": maximum_array.tolist(),
        "keep_inside": bool(keep_inside),
    })


def remove_statistical_outliers(
        cloud: FlatPointCloud,
        neighbors: int = 20,
        std_ratio: float = 2.0) -> FlatPointCloud:
    if neighbors < 2:
        raise ValueError("statistical neighbors must be at least 2")
    if std_ratio <= 0:
        raise ValueError("statistical standard-deviation ratio must be positive")
    geometry = cloud.to_open3d()
    _filtered, kept_indices = geometry.remove_statistical_outlier(
        nb_neighbors=int(neighbors), std_ratio=float(std_ratio))
    keep = np.zeros(cloud.point_count, dtype=np.bool_)
    keep[np.asarray(kept_indices, dtype=np.int64)] = True
    return cloud.derived(keep, {
        "operation": "statistical_outlier_removal",
        "neighbors": int(neighbors),
        "std_ratio": float(std_ratio),
    })


def remove_radius_outliers(
        cloud: FlatPointCloud,
        neighbors: int = 8,
        radius: float = 1.0) -> FlatPointCloud:
    if neighbors < 1:
        raise ValueError("radius neighbors must be at least 1")
    if radius <= 0:
        raise ValueError("radius must be positive in the cloud's mixed coordinates")
    geometry = cloud.to_open3d()
    _filtered, kept_indices = geometry.remove_radius_outlier(
        nb_points=int(neighbors), radius=float(radius))
    keep = np.zeros(cloud.point_count, dtype=np.bool_)
    keep[np.asarray(kept_indices, dtype=np.int64)] = True
    return cloud.derived(keep, {
        "operation": "radius_outlier_removal",
        "neighbors": int(neighbors),
        "radius_mixed_units": float(radius),
    })


def keep_largest_component(
        cloud: FlatPointCloud,
        eps: float,
        min_points: int = 20) -> FlatPointCloud:
    if eps <= 0:
        raise ValueError("DBSCAN eps must be positive in the cloud's mixed coordinates")
    if min_points < 1:
        raise ValueError("DBSCAN minimum points must be at least 1")
    labels = np.asarray(cloud.to_open3d().cluster_dbscan(
        eps=float(eps), min_points=int(min_points), print_progress=False))
    clustered = labels >= 0
    if not np.any(clustered):
        raise ValueError("DBSCAN found no point-cloud components")
    counts = np.bincount(labels[clustered])
    largest = int(np.argmax(counts))
    return cloud.derived(labels == largest, {
        "operation": "keep_largest_component",
        "eps_mixed_units": float(eps),
        "min_points": int(min_points),
        "component_count": int(len(counts)),
    })


def _write_binary_ply(path: Path, cloud: FlatPointCloud, chunk_size: int) -> None:
    header = (
        "ply\n"
        "format binary_little_endian 1.0\n"
        "comment x=scanner_x_mm y=profile_index z=scanner_z_mm\n"
        f"element vertex {cloud.point_count}\n"
        "property float x\nproperty float y\nproperty float z\n"
        "property uchar red\nproperty uchar green\nproperty uchar blue\n"
        "end_header\n"
    ).encode("ascii")
    dtype = np.dtype([
        ("x", "<f4"), ("y", "<f4"), ("z", "<f4"),
        ("red", "u1"), ("green", "u1"), ("blue", "u1"),
    ])
    with path.open("wb") as handle:
        handle.write(header)
        for start in range(0, cloud.point_count, chunk_size):
            stop = min(start + chunk_size, cloud.point_count)
            block = np.empty(stop - start, dtype=dtype)
            block["x"] = cloud.points[start:stop, 0]
            block["y"] = cloud.points[start:stop, 1]
            block["z"] = cloud.points[start:stop, 2]
            block["red"] = cloud.colors[start:stop, 0]
            block["green"] = cloud.colors[start:stop, 1]
            block["blue"] = cloud.colors[start:stop, 2]
            handle.write(block.tobytes())


def _write_binary_pcd(path: Path, cloud: FlatPointCloud, chunk_size: int) -> None:
    header = (
        "# .PCD v0.7 - Point Cloud Data file format\n"
        "VERSION 0.7\nFIELDS x y z rgb\nSIZE 4 4 4 4\n"
        "TYPE F F F F\nCOUNT 1 1 1 1\n"
        f"WIDTH {cloud.point_count}\nHEIGHT 1\n"
        "VIEWPOINT 0 0 0 1 0 0 0\n"
        f"POINTS {cloud.point_count}\nDATA binary\n"
    ).encode("ascii")
    dtype = np.dtype([
        ("x", "<f4"), ("y", "<f4"), ("z", "<f4"), ("rgb", "<f4")])
    with path.open("wb") as handle:
        handle.write(header)
        for start in range(0, cloud.point_count, chunk_size):
            stop = min(start + chunk_size, cloud.point_count)
            block = np.empty(stop - start, dtype=dtype)
            block["x"] = cloud.points[start:stop, 0]
            block["y"] = cloud.points[start:stop, 1]
            block["z"] = cloud.points[start:stop, 2]
            packed_rgb = (
                cloud.colors[start:stop, 0].astype(np.uint32) << 16
                | cloud.colors[start:stop, 1].astype(np.uint32) << 8
                | cloud.colors[start:stop, 2].astype(np.uint32))
            block["rgb"] = packed_rgb.view(np.float32)
            handle.write(block.tobytes())


def save_point_cloud(
        path: Path,
        cloud: FlatPointCloud,
        chunk_size: int = 250_000) -> Path:
    """Save full-resolution geometry/colors and an auditable JSON sidecar."""

    cloud.validate()
    path = Path(path)
    if path.suffix.lower() not in (".ply", ".pcd"):
        raise ValueError("point-cloud output must use .ply or .pcd")
    if chunk_size < 1:
        raise ValueError("export chunk size must be at least 1")
    path.parent.mkdir(parents=True, exist_ok=True)
    if path.suffix.lower() == ".ply":
        _write_binary_ply(path, cloud, chunk_size)
    else:
        _write_binary_pcd(path, cloud, chunk_size)

    sidecar = dict(cloud.metadata)
    sidecar.update({
        "export_file": path.name,
        "export_format": path.suffix.lower().lstrip("."),
        "point_count": cloud.point_count,
        "point_dtype": "float32",
        "color_dtype": "uint8",
        "content_sha256": cloud.content_sha256(),
        "cleanup_history": cloud.cleanup_history,
        "bounds": {
            "minimum": cloud.points.min(axis=0).astype(float).tolist(),
            "maximum": cloud.points.max(axis=0).astype(float).tolist(),
        },
        "created_local_time": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
    })
    with path.with_suffix(".json").open("w", encoding="utf-8") as handle:
        json.dump(sidecar, handle, indent=2, allow_nan=False)
        handle.write("\n")
    return path


def read_point_cloud(path: Path) -> FlatPointCloud:
    """Reload PLY/PCD geometry and colors through Open3D for verification."""

    path = Path(path)
    o3d = _load_open3d()
    geometry = o3d.io.read_point_cloud(str(path))
    if not geometry.has_points():
        raise ValueError(f"point-cloud file contains no points: {path}")
    points = np.asarray(geometry.points, dtype=np.float32).copy()
    if geometry.has_colors():
        colors = np.rint(
            np.clip(np.asarray(geometry.colors), 0.0, 1.0) * 255.0
        ).astype(np.uint8)
    else:
        colors = np.full(points.shape, 192, dtype=np.uint8)
    sidecar_path = path.with_suffix(".json")
    metadata: dict[str, Any] = {}
    history: list[dict[str, Any]] = []
    if sidecar_path.is_file():
        with sidecar_path.open("r", encoding="utf-8") as handle:
            metadata = json.load(handle)
        history = list(metadata.get("cleanup_history", []))
    return FlatPointCloud(points, colors, metadata, history).validate()


def show_point_cloud(
        cloud: FlatPointCloud,
        window_name: str = "Flat LJ-X point cloud",
        max_points: int = 300_000,
        point_size: float = 1.0) -> None:
    """Open a display-only downsampled Open3D preview."""

    if point_size <= 0:
        raise ValueError("preview point size must be positive")
    o3d = _load_open3d()
    geometry = cloud.to_open3d(max_points=max_points)
    visualizer = o3d.visualization.Visualizer()
    visualizer.create_window(window_name=window_name, width=1280, height=800)
    try:
        visualizer.add_geometry(geometry)
        options = visualizer.get_render_option()
        options.background_color = np.asarray([0.0, 0.0, 0.0])
        options.point_size = float(point_size)
        options.show_coordinate_frame = True
        visualizer.run()
    finally:
        visualizer.destroy_window()
