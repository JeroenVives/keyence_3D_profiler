#!/usr/bin/env python
"""Open a display-only preview of an exported Phase 2 point cloud."""

from __future__ import annotations

import argparse
from pathlib import Path

from pointcloud_tools import read_point_cloud, show_point_cloud


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("point_cloud", type=Path)
    parser.add_argument("--max-points", type=int, default=300_000)
    parser.add_argument("--point-size", type=float, default=1.0)
    args = parser.parse_args()
    cloud = read_point_cloud(args.point_cloud)
    show_point_cloud(
        cloud,
        window_name=args.point_cloud.name,
        max_points=args.max_points,
        point_size=args.point_size,
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
