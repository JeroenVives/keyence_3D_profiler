#!/usr/bin/env python
"""Build, clean, export, verify, and preview a flat Phase 2 point cloud."""

from __future__ import annotations

import argparse
import time
from pathlib import Path

from pointcloud_tools import (
    FlatPointCloud,
    build_flat_point_cloud,
    crop_box,
    keep_largest_component,
    read_point_cloud,
    remove_radius_outliers,
    remove_statistical_outliers,
    save_point_cloud,
    show_point_cloud,
)
from scan_data import RotationScanSession


SCRIPT_DIR = Path(__file__).resolve().parent


def log(message: str) -> None:
    print(f"[{time.strftime('%H:%M:%S')}] {message}", flush=True)


def latest_session() -> Path:
    root = SCRIPT_DIR / "sessions"
    candidates = []
    if root.is_dir():
        for directory in root.iterdir():
            if ((directory / "metadata.json").is_file()
                    and (directory / "raw_scan.npz").is_file()):
                candidates.append(directory)
    if not candidates:
        raise FileNotFoundError("no saved raw scan session was found")
    return max(candidates, key=lambda value: value.stat().st_mtime)


def unique_output_path(path: Path) -> Path:
    if not path.exists() and not path.with_suffix(".json").exists():
        return path
    stem = path.stem
    for suffix in range(1, 10_000):
        candidate = path.with_name(f"{stem}_{suffix}{path.suffix}")
        if not candidate.exists() and not candidate.with_suffix(".json").exists():
            return candidate
    raise RuntimeError(f"could not select a unique output name beside {path}")


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "session",
        nargs="?",
        type=Path,
        help="Raw session directory; defaults to the newest session.")
    parser.add_argument(
        "--output",
        type=Path,
        help="Output .ply or .pcd; default is flat_cloud.ply in the session.")
    parser.add_argument(
        "--allow-incomplete",
        action="store_true",
        help="Allow conversion of a session whose metadata says complete=false.")
    parser.add_argument(
        "--crop-min",
        type=float,
        nargs=3,
        metavar=("X", "PROFILE", "Z"),
        help="Derived box-crop minimum in (X mm, profile index, Z mm).")
    parser.add_argument(
        "--crop-max",
        type=float,
        nargs=3,
        metavar=("X", "PROFILE", "Z"),
        help="Derived box-crop maximum in (X mm, profile index, Z mm).")
    parser.add_argument(
        "--keep-outside",
        action="store_true",
        help="With box crop, keep points outside rather than inside the box.")
    parser.add_argument(
        "--statistical-outlier",
        type=float,
        nargs=2,
        metavar=("NEIGHBORS", "STD_RATIO"),
        help="Apply derived Open3D statistical outlier removal.")
    parser.add_argument(
        "--radius-outlier",
        type=float,
        nargs=2,
        metavar=("NEIGHBORS", "RADIUS"),
        help="Apply derived Open3D radius outlier removal.")
    parser.add_argument(
        "--largest-component",
        type=float,
        nargs=2,
        metavar=("EPS", "MIN_POINTS"),
        help="Keep the largest derived DBSCAN component.")
    parser.add_argument("--preview", action="store_true")
    parser.add_argument("--preview-max-points", type=int, default=300_000)
    parser.add_argument(
        "--skip-reload-verification",
        action="store_true",
        help="Skip the potentially memory-heavy Open3D export reload check.")
    return parser


def apply_cleanup(args: argparse.Namespace, cloud: FlatPointCloud) -> FlatPointCloud:
    if (args.crop_min is None) != (args.crop_max is None):
        raise ValueError("--crop-min and --crop-max must be provided together")
    if args.crop_min is not None:
        log("Applying non-destructive box crop")
        cloud = crop_box(
            cloud, args.crop_min, args.crop_max,
            keep_inside=not args.keep_outside)
    if args.statistical_outlier is not None:
        neighbors, ratio = args.statistical_outlier
        if not float(neighbors).is_integer():
            raise ValueError("statistical neighbor count must be an integer")
        log("Applying non-destructive statistical outlier removal")
        cloud = remove_statistical_outliers(cloud, int(neighbors), ratio)
    if args.radius_outlier is not None:
        neighbors, radius = args.radius_outlier
        if not float(neighbors).is_integer():
            raise ValueError("radius neighbor count must be an integer")
        log("Applying non-destructive radius outlier removal")
        cloud = remove_radius_outliers(cloud, int(neighbors), radius)
    if args.largest_component is not None:
        eps, min_points = args.largest_component
        if not float(min_points).is_integer():
            raise ValueError("DBSCAN minimum points must be an integer")
        log("Keeping the largest DBSCAN component as a derived result")
        cloud = keep_largest_component(cloud, eps, int(min_points))
    return cloud


def run(args: argparse.Namespace) -> int:
    session_directory = (args.session or latest_session()).resolve()
    log(f"Loading raw session {session_directory}")
    session = RotationScanSession.load(session_directory)
    if not session.metadata.get("complete", False) and not args.allow_incomplete:
        raise ValueError(
            "session is marked incomplete; use --allow-incomplete to convert it")

    started = time.monotonic()
    cloud = build_flat_point_cloud(session, source_session=session_directory)
    log(
        f"Converted {cloud.point_count:,} valid raw samples with no interpolation "
        f"in {time.monotonic() - started:.2f} s")
    cloud = apply_cleanup(args, cloud)
    if cloud.cleanup_history:
        log(
            f"Derived cleanup result contains {cloud.point_count:,} points after "
            f"{len(cloud.cleanup_history)} operation(s)")

    default_name = "flat_cloud_cleaned.ply" if cloud.cleanup_history else "flat_cloud.ply"
    output = args.output.resolve() if args.output else session_directory / default_name
    if output.suffix.lower() not in (".ply", ".pcd"):
        raise ValueError("output must use the .ply or .pcd extension")
    output = unique_output_path(output)
    save_started = time.monotonic()
    save_point_cloud(output, cloud)
    log(
        f"Saved {cloud.point_count:,} points to {output} in "
        f"{time.monotonic() - save_started:.2f} s")

    if not args.skip_reload_verification:
        verify_started = time.monotonic()
        loaded = read_point_cloud(output)
        if loaded.point_count != cloud.point_count:
            raise RuntimeError(
                f"reload point-count mismatch: wrote {cloud.point_count}, "
                f"read {loaded.point_count}")
        if loaded.content_sha256() != cloud.content_sha256():
            raise RuntimeError(
                "reloaded point-cloud geometry or luminance colors differ from export")
        log(
            f"Reload verification passed in "
            f"{time.monotonic() - verify_started:.2f} s")

    if args.preview:
        log(
            f"Opening display-only preview limited to "
            f"{args.preview_max_points:,} points")
        show_point_cloud(
            cloud, window_name=output.name,
            max_points=args.preview_max_points)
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
