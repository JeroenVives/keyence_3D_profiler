#!/usr/bin/env python
"""Isolated Open3D worker used by the Tk application."""

from __future__ import annotations

import argparse
import json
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
)
from scan_data import RotationScanSession


def verify(saved_path: Path, expected: FlatPointCloud) -> FlatPointCloud:
    loaded = read_point_cloud(saved_path)
    if loaded.point_count != expected.point_count:
        raise RuntimeError(
            f"reload count differs: {loaded.point_count} != {expected.point_count}")
    if loaded.content_sha256() != expected.content_sha256():
        raise RuntimeError("reload geometry or colors differ from the saved cloud")
    return loaded


def apply_operation(cloud: FlatPointCloud, operation: dict) -> FlatPointCloud:
    kind = operation.get("kind")
    if kind == "box":
        return crop_box(
            cloud,
            operation["minimum"],
            operation["maximum"],
            keep_inside=bool(operation.get("keep_inside", True)),
        )
    if kind == "statistical":
        return remove_statistical_outliers(
            cloud, int(operation["neighbors"]), float(operation["std_ratio"]))
    if kind == "radius":
        return remove_radius_outliers(
            cloud, int(operation["neighbors"]), float(operation["radius"]))
    if kind == "component":
        return keep_largest_component(
            cloud, float(operation["eps"]), int(operation["min_points"]))
    raise ValueError(f"unknown cleanup operation: {kind}")


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__)
    subparsers = parser.add_subparsers(dest="command", required=True)

    build = subparsers.add_parser("build")
    build.add_argument("session", type=Path)
    build.add_argument("output", type=Path)

    cleanup = subparsers.add_parser("cleanup")
    cleanup.add_argument("source", type=Path)
    cleanup.add_argument("output", type=Path)
    cleanup.add_argument("operation_json")

    imported = subparsers.add_parser("import")
    imported.add_argument("source", type=Path)
    imported.add_argument("output", type=Path)

    export = subparsers.add_parser("export")
    export.add_argument("source", type=Path)
    export.add_argument("output", type=Path)
    return parser


def run(args: argparse.Namespace) -> dict:
    if args.command == "build":
        session = RotationScanSession.load(args.session)
        if not session.metadata.get("complete", False):
            raise ValueError("GUI conversion requires a complete raw session")
        cloud = build_flat_point_cloud(session, source_session=args.session)
        save_point_cloud(args.output, cloud)
        verify(args.output, cloud)
        return {
            "action": "built",
            "output": str(args.output),
            "point_count": cloud.point_count,
        }

    if args.command == "cleanup":
        source = read_point_cloud(args.source)
        operation = json.loads(args.operation_json)
        source.metadata["cleanup_source_export"] = args.source.name
        result = apply_operation(source, operation)
        save_point_cloud(args.output, result)
        verify(args.output, result)
        return {
            "action": "cleaned",
            "output": str(args.output),
            "input_points": source.point_count,
            "point_count": result.point_count,
            "history_count": len(result.cleanup_history),
        }

    if args.command == "import":
        cloud = read_point_cloud(args.source)
        cloud.metadata = {
            "schema_version": 1,
            "kind": "imported_point_cloud",
            "source_file": str(args.source.resolve()),
            "coordinate_convention": cloud.metadata.get(
                "coordinate_convention",
                {
                    "x": "unknown",
                    "y": "unknown",
                    "z": "unknown",
                    "units": "unknown",
                },
            ),
            "raw_points_preserved": True,
            "interpolation_applied": False,
        }
        save_point_cloud(args.output, cloud)
        verify(args.output, cloud)
        return {
            "action": "imported",
            "output": str(args.output),
            "point_count": cloud.point_count,
        }

    if args.command == "export":
        cloud = read_point_cloud(args.source)
        save_point_cloud(args.output, cloud)
        verify(args.output, cloud)
        return {
            "action": "exported",
            "output": str(args.output),
            "point_count": cloud.point_count,
        }

    raise ValueError(f"unknown worker command {args.command}")


def main() -> int:
    args = build_parser().parse_args()
    try:
        print(json.dumps({"ok": True, **run(args)}), flush=True)
        return 0
    except Exception as error:
        print(json.dumps({
            "ok": False,
            "error": f"{type(error).__name__}: {error}",
        }), flush=True)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
