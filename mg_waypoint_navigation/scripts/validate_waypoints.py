#!/usr/bin/env python3
"""ウェイポイントのファイルを、走行前に検証する。

シーケンサの読み込みと同じ検証と、load_map の地図の確認を行う。誤りがあれば終了コード 1。

使用方法:
  python3 validate_waypoints.py <waypoint.yaml> [--map-dir <dir>]
"""
import argparse
import sys

import yaml

from mg_waypoint_navigation.map_check import check_waypoint_maps
from mg_waypoint_navigation.waypoint import (
    WaypointFileError,
    WaypointList,
    WaypointsLoader,
)


def main():
    parser = argparse.ArgumentParser(
        description="Validate a v2.0 waypoint YAML file")
    parser.add_argument("file", help="Path to waypoint YAML file")
    parser.add_argument(
        "--map-dir",
        help="Look up load_map files by name in this directory")
    args = parser.parse_args()

    waypoints = WaypointList()
    errors = []
    try:
        waypoints = WaypointsLoader(args.file).load()
    except WaypointFileError as e:
        waypoints = e.waypoints
        errors = list(e.errors)
    except (OSError, ValueError, yaml.YAMLError) as e:
        errors = [str(e)]
    errors += check_waypoint_maps(waypoints, args.map_dir)

    for warning in waypoints.warnings:
        print(f"WARN  {warning}")
    for error in errors:
        print(f"ERROR {error}")
    print(f"{args.file}: {waypoints.get_size()} waypoints, "
          f"{len(errors)} errors, {len(waypoints.warnings)} warnings")
    sys.exit(1 if errors else 0)


if __name__ == "__main__":
    main()
