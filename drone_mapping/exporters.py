"""Exporters: GeoJSON, KML, CSV, GPX and a QGroundControl-style plan."""
from __future__ import annotations

import csv
import io
import json
import xml.etree.ElementTree as ET
from typing import Any
from xml.sax.saxutils import escape

from .mission import Mission
from .models import LatLon
from .telemetry import TelemetryLog


def mission_to_geojson(mission: Mission) -> dict[str, Any]:
    features: list[dict[str, Any]] = []
    if mission.waypoints:
        features.append({
            "type": "Feature",
            "properties": {"name": mission.name, "kind": "flight_path",
                           **mission.summary()},
            "geometry": {"type": "LineString",
                         "coordinates": [[w.lon, w.lat, w.alt_m] for w in mission.waypoints]},
        })
    for wp in mission.waypoints:
        features.append({
            "type": "Feature",
            "properties": {"kind": "waypoint", **wp.to_dict()},
            "geometry": {"type": "Point", "coordinates": [wp.lon, wp.lat, wp.alt_m]},
        })
    return {"type": "FeatureCollection", "features": features}


def polygon_to_geojson(polygon: list[LatLon], name: str = "area",
                       properties: dict[str, Any] | None = None) -> dict[str, Any]:
    ring = [[p.lon, p.lat] for p in polygon]
    if ring and ring[0] != ring[-1]:
        ring.append(ring[0])
    return {"type": "Feature",
            "properties": {"name": name, **(properties or {})},
            "geometry": {"type": "Polygon", "coordinates": [ring]}}


def points_to_geojson(points: list[LatLon], name: str = "points") -> dict[str, Any]:
    return {"type": "FeatureCollection", "features": [
        {"type": "Feature", "properties": {"name": name, "index": i},
         "geometry": {"type": "Point", "coordinates": [p.lon, p.lat]}}
        for i, p in enumerate(points)]}


def mission_to_kml(mission: Mission) -> str:
    coords = " ".join(f"{w.lon},{w.lat},{w.alt_m}" for w in mission.waypoints)
    placemarks = []
    for wp in mission.waypoints:
        placemarks.append(
            f"<Placemark><name>WP {wp.index}</name>"
            f"<description>{escape(wp.action.value)} at {wp.alt_m} m</description>"
            f"<Point><altitudeMode>relativeToGround</altitudeMode>"
            f"<coordinates>{wp.lon},{wp.lat},{wp.alt_m}</coordinates></Point></Placemark>")
    return (
        '<?xml version="1.0" encoding="UTF-8"?>\n'
        '<kml xmlns="http://www.opengis.net/kml/2.2"><Document>'
        f"<name>{escape(mission.name)}</name>"
        "<Placemark><name>Flight path</name><LineString>"
        "<altitudeMode>relativeToGround</altitudeMode>"
        f"<coordinates>{coords}</coordinates></LineString></Placemark>"
        + "".join(placemarks)
        + "</Document></kml>\n")


def mission_to_csv(mission: Mission) -> str:
    buffer = io.StringIO()
    writer = csv.writer(buffer)
    writer.writerow(["index", "lat", "lon", "alt_m", "speed_mps", "action", "heading_deg"])
    for wp in mission.waypoints:
        writer.writerow([wp.index, wp.lat, wp.lon, wp.alt_m, wp.speed_mps,
                         wp.action.value, wp.heading_deg])
    return buffer.getvalue()


def mission_to_gpx(mission: Mission) -> str:
    gpx = ET.Element("gpx", {"version": "1.1", "creator": "Drone Mapping Platform",
                             "xmlns": "http://www.topografix.com/GPX/1/1"})
    track = ET.SubElement(gpx, "trk")
    ET.SubElement(track, "name").text = mission.name
    segment = ET.SubElement(track, "trkseg")
    for wp in mission.waypoints:
        point = ET.SubElement(segment, "trkpt",
                              {"lat": str(wp.lat), "lon": str(wp.lon)})
        ET.SubElement(point, "ele").text = str(wp.alt_m)
        ET.SubElement(point, "name").text = f"WP {wp.index}"
    return ET.tostring(gpx, encoding="unicode", xml_declaration=True)


def mission_to_qgc_plan(mission: Mission) -> dict[str, Any]:
    """QGroundControl .plan-like JSON (MAVLink mission items)."""
    items = []
    for wp in mission.waypoints:
        items.append({
            "AMSLAltAboveTerrain": None,
            "Altitude": wp.alt_m,
            "AltitudeMode": 1,
            "autoContinue": True,
            "command": 16,  # MAV_CMD_NAV_WAYPOINT
            "doJumpId": wp.index + 1,
            "frame": 3,  # MAV_FRAME_GLOBAL_RELATIVE_ALT
            "params": [0, 0, 0, wp.heading_deg, wp.lat, wp.lon, wp.alt_m],
            "type": "SimpleItem",
        })
    home = mission.home or (LatLon(mission.waypoints[0].lat, mission.waypoints[0].lon)
                            if mission.waypoints else LatLon(0, 0))
    return {"fileType": "Plan", "version": 1,
            "mission": {"cruiseSpeed": 8, "firmwareType": 12,
                        "globalPlanAltitudeMode": 1, "hoverSpeed": 5,
                        "items": items,
                        "plannedHomePosition": [home.lat, home.lon, 0],
                        "vehicleType": 2, "version": 2},
            "geoFence": {"circles": [], "polygons": [], "version": 2},
            "rallyPoints": {"points": [], "version": 2}}


def telemetry_to_geojson(log: TelemetryLog) -> dict[str, Any]:
    return {"type": "Feature",
            "properties": {"kind": "telemetry_track", **log.statistics()},
            "geometry": {"type": "LineString",
                         "coordinates": [[s.lon, s.lat, s.alt_m] for s in log.samples]}}


def export_mission(mission: Mission, fmt: str) -> str:
    fmt = fmt.lower().lstrip(".")
    if fmt == "geojson":
        return json.dumps(mission_to_geojson(mission), indent=2)
    if fmt == "kml":
        return mission_to_kml(mission)
    if fmt == "csv":
        return mission_to_csv(mission)
    if fmt == "gpx":
        return mission_to_gpx(mission)
    if fmt in ("plan", "qgc"):
        return json.dumps(mission_to_qgc_plan(mission), indent=2)
    if fmt == "json":
        return json.dumps(mission.to_dict(), indent=2)
    raise ValueError(f"unsupported export format: {fmt!r} "
                     "(use geojson, kml, csv, gpx, plan, json)")
