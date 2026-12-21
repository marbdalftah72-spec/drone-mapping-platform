"""API-like interface: REST-style dispatch without a web server.

Example:
    api = DroneMappingAPI()
    status, body = api.dispatch("POST", "/plan", {...})
    status, body = api.dispatch("GET", "/projects")
"""
from __future__ import annotations

import re
from typing import Any, Callable

from .elevation import synthetic_dem
from .exporters import export_mission
from .flight_planner import plan_survey, recommended_altitude
from .geofence import CircularFence, GeofenceSet, NoFlyZone
from .mission import Mission, orbit_mission
from .models import CAMERA_PRESETS, LatLon, Project, get_camera_preset
from .orthomosaic import mosaic_from_plan
from .point_cloud import synthetic_terrain_cloud, voxel_downsample
from .reporting import mission_report_markdown, survey_report_data, survey_report_markdown
from .storage import ProjectStore
from .telemetry import parse_telemetry_csv, synthetic_telemetry
from .tiles import latlon_to_tile, tiles_for_bbox
from .models import BoundingBox
from .validation import validate_plan_payload

Handler = Callable[[dict[str, Any], dict[str, str]], tuple[int, dict[str, Any]]]


class DroneMappingAPI:
    def __init__(self, store: ProjectStore | None = None) -> None:
        self.store = store or ProjectStore(":memory:")
        self._routes: list[tuple[str, re.Pattern, Handler]] = []
        self._register_routes()

    # -- routing ----------------------------------------------------------
    def _route(self, method: str, pattern: str, handler: Handler) -> None:
        regex = re.compile("^" + re.sub(r"\{(\w+)\}", r"(?P<\1>[^/]+)", pattern) + "$")
        self._routes.append((method, regex, handler))

    def _register_routes(self) -> None:
        self._route("GET", "/health", self._health)
        self._route("GET", "/cameras", self._cameras)
        self._route("POST", "/plan", self._plan)
        self._route("POST", "/gsd", self._gsd)
        self._route("GET", "/projects", self._list_projects)
        self._route("POST", "/projects", self._create_project)
        self._route("GET", "/projects/{id}", self._get_project)
        self._route("DELETE", "/projects/{id}", self._delete_project)
        self._route("GET", "/missions", self._list_missions)
        self._route("POST", "/missions/from-plan", self._mission_from_plan)
        self._route("POST", "/missions/orbit", self._orbit)
        self._route("GET", "/missions/{id}", self._get_mission)
        self._route("DELETE", "/missions/{id}", self._delete_mission)
        self._route("POST", "/missions/{id}/validate", self._validate_mission)
        self._route("POST", "/missions/{id}/export", self._export_mission)
        self._route("POST", "/missions/{id}/geofence", self._geofence_check)
        self._route("GET", "/missions/{id}/report", self._mission_report)
        self._route("POST", "/tiles", self._tiles)
        self._route("POST", "/telemetry/analyse", self._telemetry)
        self._route("GET", "/demo/terrain", self._demo_terrain)
        self._route("GET", "/demo/dem", self._demo_dem)
        self._route("GET", "/stats", self._stats)

    def dispatch(self, method: str, path: str,
                 payload: dict[str, Any] | None = None) -> tuple[int, dict[str, Any]]:
        payload = payload or {}
        path = "/" + path.strip("/") if path.strip("/") else "/"
        allowed_methods = []
        for route_method, regex, handler in self._routes:
            match = regex.match(path)
            if match:
                if route_method == method.upper():
                    try:
                        return handler(payload, match.groupdict())
                    except KeyError as exc:
                        return 400, {"error": f"missing field: {exc}"}
                    except (ValueError, TypeError) as exc:
                        return 400, {"error": str(exc)}
                allowed_methods.append(route_method)
        if allowed_methods:
            return 405, {"error": "method not allowed", "allowed": allowed_methods}
        return 404, {"error": f"no route for {method.upper()} {path}"}

    def routes(self) -> list[str]:
        return [f"{m} {r.pattern}" for m, r, _ in self._routes]

    # -- handlers ---------------------------------------------------------
    def _health(self, payload: dict, params: dict) -> tuple[int, dict]:
        return 200, {"status": "ok", "service": "drone-mapping-platform",
                     "version": "1.0.0"}

    def _cameras(self, payload: dict, params: dict) -> tuple[int, dict]:
        return 200, {"cameras": {name: cam.to_dict()
                                 for name, cam in CAMERA_PRESETS.items()}}

    def _make_plan(self, payload: dict):
        validation = validate_plan_payload(payload)
        validation.raise_if_invalid()
        camera = get_camera_preset(payload.get("camera", "generic20"))
        return plan_survey(
            center=LatLon(float(payload["lat"]), float(payload["lon"])),
            width_m=float(payload["width_m"]), height_m=float(payload["height_m"]),
            altitude_m=float(payload.get("altitude_m", 80)),
            camera=camera,
            front_overlap=float(payload.get("front_overlap", 0.75)),
            side_overlap=float(payload.get("side_overlap", 0.65)),
            speed_mps=float(payload.get("speed_mps", 8)),
            rotation_deg=float(payload.get("rotation_deg", 0)),
            margin_m=float(payload.get("margin_m", 0)))

    def _plan(self, payload: dict, params: dict) -> tuple[int, dict]:
        plan = self._make_plan(payload)
        body = plan.summary()
        if payload.get("include_waypoints"):
            body["waypoints"] = [w.to_dict() for w in plan.waypoints]
        if payload.get("include_report"):
            body["report"] = survey_report_data(plan)
            body["report_markdown"] = survey_report_markdown(plan)
        if payload.get("include_mosaic"):
            body["mosaic"] = mosaic_from_plan("mosaic", plan).metadata()
        return 200, body

    def _gsd(self, payload: dict, params: dict) -> tuple[int, dict]:
        camera = get_camera_preset(payload.get("camera", "generic20"))
        if "target_gsd_cm" in payload:
            return 200, recommended_altitude(camera, float(payload["target_gsd_cm"]))
        altitude = float(payload.get("altitude_m", 100))
        width, height = camera.footprint_m(altitude)
        return 200, {"camera": camera.name, "altitude_m": altitude,
                     "gsd_cm_per_px": round(camera.gsd_cm_per_px(altitude), 3),
                     "footprint_width_m": round(width, 2),
                     "footprint_height_m": round(height, 2)}

    def _list_projects(self, payload: dict, params: dict) -> tuple[int, dict]:
        projects = self.store.list_projects(payload.get("search"))
        return 200, {"projects": [p.to_dict() for p in projects],
                     "count": len(projects)}

    def _create_project(self, payload: dict, params: dict) -> tuple[int, dict]:
        project = Project(name=str(payload.get("name", "")),
                          description=str(payload.get("description", "")),
                          tags=list(payload.get("tags", [])))
        self.store.save_project(project)
        return 201, project.to_dict()

    def _get_project(self, payload: dict, params: dict) -> tuple[int, dict]:
        project = self.store.get_project(params["id"])
        if project is None:
            return 404, {"error": "project not found"}
        missions = self.store.list_missions(project.id)
        body = project.to_dict()
        body["missions"] = [m.summary() for m in missions]
        return 200, body

    def _delete_project(self, payload: dict, params: dict) -> tuple[int, dict]:
        deleted = self.store.delete_project(params["id"], cascade=True)
        return (200, {"deleted": True}) if deleted else (404, {"error": "project not found"})

    def _list_missions(self, payload: dict, params: dict) -> tuple[int, dict]:
        missions = self.store.list_missions(payload.get("project_id"))
        return 200, {"missions": [m.summary() for m in missions], "count": len(missions)}

    def _mission_from_plan(self, payload: dict, params: dict) -> tuple[int, dict]:
        plan = self._make_plan(payload)
        mission = Mission.from_plan(str(payload.get("name", "Survey mission")),
                                    plan, payload.get("project_id"))
        self.store.save_mission(mission)
        return 201, mission.to_dict()

    def _orbit(self, payload: dict, params: dict) -> tuple[int, dict]:
        mission = orbit_mission(
            name=str(payload.get("name", "Orbit inspection")),
            center=LatLon(float(payload["lat"]), float(payload["lon"])),
            radius_m=float(payload.get("radius_m", 50)),
            altitude_m=float(payload.get("altitude_m", 60)),
            points=int(payload.get("points", 24)),
            speed_mps=float(payload.get("speed_mps", 5)))
        mission.project_id = payload.get("project_id")
        self.store.save_mission(mission)
        return 201, mission.to_dict()

    def _get_mission(self, payload: dict, params: dict) -> tuple[int, dict]:
        mission = self.store.get_mission(params["id"])
        if mission is None:
            return 404, {"error": "mission not found"}
        return 200, mission.to_dict()

    def _delete_mission(self, payload: dict, params: dict) -> tuple[int, dict]:
        deleted = self.store.delete_mission(params["id"])
        return (200, {"deleted": True}) if deleted else (404, {"error": "mission not found"})

    def _validate_mission(self, payload: dict, params: dict) -> tuple[int, dict]:
        mission = self.store.get_mission(params["id"])
        if mission is None:
            return 404, {"error": "mission not found"}
        result = mission.validate(ceiling_m=float(payload.get("ceiling_m", 120)))
        return 200, result.to_dict()

    def _export_mission(self, payload: dict, params: dict) -> tuple[int, dict]:
        mission = self.store.get_mission(params["id"])
        if mission is None:
            return 404, {"error": "mission not found"}
        fmt = str(payload.get("format", "geojson"))
        return 200, {"format": fmt, "content": export_mission(mission, fmt)}

    def _geofence_check(self, payload: dict, params: dict) -> tuple[int, dict]:
        mission = self.store.get_mission(params["id"])
        if mission is None:
            return 404, {"error": "mission not found"}
        fences = GeofenceSet(global_ceiling_m=float(payload.get("ceiling_m", 120)))
        if "radius_m" in payload and mission.home is not None:
            fences.inclusion.append(CircularFence(
                "home radius", mission.home, float(payload["radius_m"]),
                fences.global_ceiling_m))
        for zone in payload.get("no_fly_zones", []):
            fences.no_fly.append(NoFlyZone(
                name=str(zone.get("name", "zone")),
                center=LatLon(float(zone["lat"]), float(zone["lon"])),
                radius_m=float(zone["radius_m"])))
        return 200, fences.check_mission(mission)

    def _mission_report(self, payload: dict, params: dict) -> tuple[int, dict]:
        mission = self.store.get_mission(params["id"])
        if mission is None:
            return 404, {"error": "mission not found"}
        return 200, {"report_markdown": mission_report_markdown(mission)}

    def _tiles(self, payload: dict, params: dict) -> tuple[int, dict]:
        zoom = int(payload.get("zoom", 16))
        if "bbox" in payload:
            box = payload["bbox"]
            bbox = BoundingBox(float(box["min_lat"]), float(box["min_lon"]),
                               float(box["max_lat"]), float(box["max_lon"]))
            tiles = tiles_for_bbox(bbox, zoom)
            return 200, {"zoom": zoom, "tile_count": len(tiles),
                         "tiles": [t.to_dict() for t in tiles[:100]]}
        tile = latlon_to_tile(LatLon(float(payload["lat"]), float(payload["lon"])), zoom)
        return 200, tile.to_dict()

    def _telemetry(self, payload: dict, params: dict) -> tuple[int, dict]:
        if "csv" in payload:
            log = parse_telemetry_csv(str(payload["csv"]))
        else:
            log = synthetic_telemetry(
                LatLon(float(payload.get("lat", 30.0)), float(payload.get("lon", 31.0))))
        return 200, {"statistics": log.statistics(), "anomalies": log.anomalies()}

    def _demo_terrain(self, payload: dict, params: dict) -> tuple[int, dict]:
        cloud = synthetic_terrain_cloud()
        downsampled = voxel_downsample(cloud, 10.0)
        return 200, {"original": cloud.summary(),
                     "downsampled_point_count": len(downsampled)}

    def _demo_dem(self, payload: dict, params: dict) -> tuple[int, dict]:
        dem = synthetic_dem()
        return 200, {"statistics": dem.statistics(),
                     "mean_slope_deg": dem.mean_slope_deg(),
                     "contour_levels_2m": dem.contour_levels(2.0),
                     "cut_fill_at_5m": dem.cut_fill(5.0)}

    def _stats(self, payload: dict, params: dict) -> tuple[int, dict]:
        return 200, self.store.statistics()
