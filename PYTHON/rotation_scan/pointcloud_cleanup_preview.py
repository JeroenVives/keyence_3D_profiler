#!/usr/bin/env python
"""Live Open3D cleanup preview process controlled through a JSON file."""

from __future__ import annotations

import argparse
import json
import time
from pathlib import Path

import numpy as np

from pointcloud_tools import read_point_cloud


def box_lines(minimum: np.ndarray, maximum: np.ndarray, o3d: object) -> object:
    x0, y0, z0 = minimum
    x1, y1, z1 = maximum
    corners = np.asarray([
        [x0, y0, z0], [x1, y0, z0], [x1, y1, z0], [x0, y1, z0],
        [x0, y0, z1], [x1, y0, z1], [x1, y1, z1], [x0, y1, z1],
    ])
    lines = np.asarray([
        [0, 1], [1, 2], [2, 3], [3, 0],
        [4, 5], [5, 6], [6, 7], [7, 4],
        [0, 4], [1, 5], [2, 6], [3, 7],
    ], dtype=np.int32)
    result = o3d.geometry.LineSet()
    result.points = o3d.utility.Vector3dVector(corners)
    result.lines = o3d.utility.Vector2iVector(lines)
    result.colors = o3d.utility.Vector3dVector(
        np.tile(np.asarray([[1.0, 0.25, 0.1]]), (len(lines), 1)))
    return result


def apply_preview_operation(
        source_points: np.ndarray,
        source_colors: np.ndarray,
        operation: dict,
        o3d: object) -> tuple[np.ndarray, np.ndarray, object | None]:
    kind = operation.get("kind")
    overlay = None
    if kind == "box":
        minimum = np.asarray(operation["minimum"], dtype=np.float64)
        maximum = np.asarray(operation["maximum"], dtype=np.float64)
        inside = np.all(
            (source_points >= minimum) & (source_points <= maximum), axis=1)
        keep = inside if operation.get("keep_inside", True) else ~inside
        overlay = box_lines(minimum, maximum, o3d)
        return source_points[keep], source_colors[keep], overlay

    geometry = o3d.geometry.PointCloud()
    geometry.points = o3d.utility.Vector3dVector(source_points)
    geometry.colors = o3d.utility.Vector3dVector(source_colors)
    if kind == "statistical":
        filtered, _ = geometry.remove_statistical_outlier(
            nb_neighbors=int(operation["neighbors"]),
            std_ratio=float(operation["std_ratio"]),
        )
        return np.asarray(filtered.points), np.asarray(filtered.colors), None
    if kind == "radius":
        filtered, _ = geometry.remove_radius_outlier(
            nb_points=int(operation["neighbors"]),
            radius=float(operation["radius"]),
        )
        return np.asarray(filtered.points), np.asarray(filtered.colors), None
    if kind == "component":
        labels = np.asarray(geometry.cluster_dbscan(
            eps=float(operation["eps"]),
            min_points=int(operation["min_points"]),
            print_progress=False,
        ))
        clustered = labels >= 0
        if not np.any(clustered):
            return source_points[:0], source_colors[:0], None
        largest = int(np.argmax(np.bincount(labels[clustered])))
        keep = labels == largest
        return source_points[keep], source_colors[keep], None
    return source_points, source_colors, None


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    parser.add_argument("command_file", type=Path)
    parser.add_argument("--max-points", type=int, default=300_000)
    args = parser.parse_args()

    import open3d as o3d

    cloud = read_point_cloud(args.source).preview_copy(args.max_points)
    source_points = cloud.points.astype(np.float64)
    source_colors = cloud.colors.astype(np.float64) / 255.0
    geometry = o3d.geometry.PointCloud()
    geometry.points = o3d.utility.Vector3dVector(source_points)
    geometry.colors = o3d.utility.Vector3dVector(source_colors)

    visualizer = o3d.visualization.Visualizer()
    visualizer.create_window(
        window_name=f"Live cleanup preview - {args.source.name}",
        width=1280,
        height=800,
    )
    visualizer.add_geometry(geometry)
    options = visualizer.get_render_option()
    options.background_color = np.asarray([0.0, 0.0, 0.0])
    options.point_size = 1.0
    options.show_coordinate_frame = True
    last_sequence = -1
    overlay = None
    try:
        while visualizer.poll_events():
            if args.command_file.is_file():
                try:
                    with args.command_file.open("r", encoding="utf-8") as handle:
                        command = json.load(handle)
                    sequence = int(command.get("sequence", 0))
                    if sequence != last_sequence:
                        points, colors, new_overlay = apply_preview_operation(
                            source_points,
                            source_colors,
                            command.get("operation", {}),
                            o3d,
                        )
                        geometry.points = o3d.utility.Vector3dVector(points)
                        geometry.colors = o3d.utility.Vector3dVector(colors)
                        visualizer.update_geometry(geometry)
                        if overlay is not None:
                            visualizer.remove_geometry(
                                overlay, reset_bounding_box=False)
                        overlay = new_overlay
                        if overlay is not None:
                            visualizer.add_geometry(
                                overlay, reset_bounding_box=False)
                        last_sequence = sequence
                except (OSError, ValueError, KeyError, TypeError):
                    pass
            visualizer.update_renderer()
            time.sleep(0.03)
    finally:
        visualizer.destroy_window()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
