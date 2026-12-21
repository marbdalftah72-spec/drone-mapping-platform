"""Command-line interface for the Drone Mapping Platform."""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path
from typing import Any

from .api import DroneMappingAPI
from .elevation import synthetic_dem
from .exporters import export_mission
from .flight_planner import plan_survey
from .mission import Mission
from .models import CAMERA_PRESETS, LatLon, get_camera_preset
from .orthomosaic import mosaic_from_plan
from .point_cloud import synthetic_terrain_cloud, voxel_downsample
from .reporting import (comparison_table, mission_report_markdown,
                        survey_report_markdown)
from .telemetry import parse_telemetry_csv, synthetic_telemetry
from .tiles import latlon_to_tile


def _print_json(data: Any) -> None:
    print(json.dumps(data, indent=2, default=str))


def _add_plan_args(parser: argparse.ArgumentParser) -> None:
    parser.add_argument("--lat", type=float, default=30.0)
    parser.add_argument("--lon", type=float, default=31.0)
    parser.add_argument("--width", type=float, default=400.0)
    parser.add_argument("--height", type=float, default=300.0)
    parser.add_argument("--altitude", type=float, default=80.0)
    parser.add_argument("--camera", default="generic20",
                        choices=sorted(CAMERA_PRESETS))
    parser.add_argument("--front-overlap", type=float, default=0.75)
    parser.add_argument("--side-overlap", type=float, default=0.65)
    parser.add_argument("--speed", type=float, default=8.0)
    parser.add_argument("--rotation", type=float, default=0.0)
    parser.add_argument("--margin", type=float, default=0.0)


def _plan_from_args(args: argparse.Namespace):
    return plan_survey(center=LatLon(args.lat, args.lon), width_m=args.width,
                       height_m=args.height, altitude_m=args.altitude,
                       camera=get_camera_preset(args.camera),
                       front_overlap=args.front_overlap,
                       side_overlap=args.side_overlap, speed_mps=args.speed,
                       rotation_deg=args.rotation, margin_m=args.margin)


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="drone-mapping",
        description="Drone Mapping Platform: plan surveys, analyse telemetry, "
                    "export missions and generate reports.")
    sub = parser.add_subparsers(dest="command")

    plan = sub.add_parser("plan", help="plan a lawnmower survey")
    _add_plan_args(plan)
    plan.add_argument("--waypoints", action="store_true")
    plan.add_argument("--mosaic", action="store_true")

    report = sub.add_parser("report", help="Markdown survey report")
    _add_plan_args(report)
    report.add_argument("--output", help="write report to this file")

    compare = sub.add_parser("compare", help="compare altitudes for an area")
    _add_plan_args(compare)
    compare.add_argument("--altitudes", default="40,60,80,100,120")

    gsd = sub.add_parser("gsd", help="GSD / footprint calculator")
    gsd.add_argument("--altitude", type=float, default=100.0)
    gsd.add_argument("--camera", default="generic20", choices=sorted(CAMERA_PRESETS))
    gsd.add_argument("--target-gsd", type=float, default=None)

    sub.add_parser("cameras", help="list camera presets")

    tiles = sub.add_parser("tiles", help="tile containing a coordinate")
    tiles.add_argument("--lat", type=float, default=30.0)
    tiles.add_argument("--lon", type=float, default=31.0)
    tiles.add_argument("--zoom", type=int, default=16)

    export = sub.add_parser("export", help="plan and export a mission")
    _add_plan_args(export)
    export.add_argument("--format", default="geojson",
                        choices=["geojson", "kml", "csv", "gpx", "plan", "json"])
    export.add_argument("--name", default="Survey mission")
    export.add_argument("--output", help="write export to this file")

    telemetry = sub.add_parser("telemetry", help="analyse a telemetry CSV")
    telemetry.add_argument("--file", help="CSV file (omit for synthetic demo)")

    sub.add_parser("demo", help="run an end-to-end synthetic demonstration")
    sub.add_parser("routes", help="list API-like routes")
    return parser


def cmd_demo() -> int:
    print("=== Drone Mapping Platform demo ===\n")
    api = DroneMappingAPI()
    status, project = api.dispatch("POST", "/projects",
                                   {"name": "Demo survey", "tags": ["demo"]})
    print(f"Project created ({status}): {project['name']} [{project['id']}]")
    plan = plan_survey(LatLon(30.0, 31.0), 400, 300, altitude_m=80)
    print("\n" + survey_report_markdown(plan, "Demo Survey"))
    mission = Mission.from_plan("Demo mission", plan, project["id"])
    print(mission_report_markdown(mission, synthetic_telemetry(LatLon(30.0, 31.0))))
    mosaic = mosaic_from_plan("demo mosaic", plan)
    print("Mosaic:", json.dumps(mosaic.metadata()["output"]))
    cloud = synthetic_terrain_cloud()
    print(f"Point cloud: {len(cloud)} points -> "
          f"{len(voxel_downsample(cloud, 10))} after 10 m voxel downsample")
    dem = synthetic_dem()
    print(f"DEM: {dem.statistics()} mean slope {dem.mean_slope_deg()} deg")
    tile = latlon_to_tile(LatLon(30.0, 31.0), 16)
    print(f"Tile z16: x={tile.x} y={tile.y} quadkey={tile.quadkey}")
    return 0


def main(argv: list[str] | None = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)
    if args.command is None:
        parser.print_help()
        return 0
    try:
        if args.command == "plan":
            plan = _plan_from_args(args)
            body = plan.summary()
            if args.waypoints:
                body["waypoints"] = [w.to_dict() for w in plan.waypoints]
            if args.mosaic:
                body["mosaic"] = mosaic_from_plan("mosaic", plan).metadata()
            _print_json(body)
        elif args.command == "report":
            text = survey_report_markdown(_plan_from_args(args))
            if args.output:
                Path(args.output).write_text(text, encoding="utf-8")
                print(f"Report written to {args.output}")
            else:
                print(text)
        elif args.command == "compare":
            plans = []
            for altitude in args.altitudes.split(","):
                args.altitude = float(altitude)
                plans.append(_plan_from_args(args))
            print(comparison_table(plans))
        elif args.command == "gsd":
            api = DroneMappingAPI()
            payload: dict[str, Any] = {"camera": args.camera,
                                       "altitude_m": args.altitude}
            if args.target_gsd is not None:
                payload["target_gsd_cm"] = args.target_gsd
            _, body = api.dispatch("POST", "/gsd", payload)
            _print_json(body)
        elif args.command == "cameras":
            _print_json({name: cam.to_dict() for name, cam in CAMERA_PRESETS.items()})
        elif args.command == "tiles":
            _print_json(latlon_to_tile(LatLon(args.lat, args.lon), args.zoom).to_dict())
        elif args.command == "export":
            mission = Mission.from_plan(args.name, _plan_from_args(args))
            content = export_mission(mission, args.format)
            if args.output:
                Path(args.output).write_text(content, encoding="utf-8")
                print(f"Exported {args.format} to {args.output}")
            else:
                print(content)
        elif args.command == "telemetry":
            if args.file:
                log = parse_telemetry_csv(Path(args.file).read_text(encoding="utf-8"),
                                          source=args.file)
            else:
                log = synthetic_telemetry(LatLon(30.0, 31.0))
            _print_json({"statistics": log.statistics(), "anomalies": log.anomalies()})
        elif args.command == "demo":
            return cmd_demo()
        elif args.command == "routes":
            for route in DroneMappingAPI().routes():
                print(route)
    except (ValueError, KeyError) as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 2
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
