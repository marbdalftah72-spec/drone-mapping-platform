"""Survey flight planning: lawnmower grids, overlap, batteries."""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Any

from .geometry import ENU, from_enu, haversine_m, path_length_m, polygon_area_m2, rectangle_polygon
from .models import Camera, LatLon, Waypoint, WaypointAction
from .validation import ValidationResult, validate_altitude, validate_overlap


@dataclass
class SurveyPlan:
    center: LatLon
    width_m: float
    height_m: float
    altitude_m: float
    camera: Camera
    front_overlap: float
    side_overlap: float
    speed_mps: float
    waypoints: list[Waypoint] = field(default_factory=list)
    photo_positions: list[LatLon] = field(default_factory=list)
    transect_count: int = 0
    warnings: list[str] = field(default_factory=list)

    @property
    def gsd_cm_per_px(self) -> float:
        return self.camera.gsd_cm_per_px(self.altitude_m)

    @property
    def footprint_m(self) -> tuple[float, float]:
        return self.camera.footprint_m(self.altitude_m)

    @property
    def area_m2(self) -> float:
        return self.width_m * self.height_m

    @property
    def area_hectares(self) -> float:
        return self.area_m2 / 10_000.0

    @property
    def photo_count(self) -> int:
        return len(self.photo_positions)

    @property
    def flight_distance_m(self) -> float:
        return path_length_m([LatLon(w.lat, w.lon) for w in self.waypoints])

    @property
    def flight_time_s(self) -> float:
        if self.speed_mps <= 0:
            return 0.0
        # 15% overhead for turns, climb and acceleration.
        return self.flight_distance_m / self.speed_mps * 1.15

    def battery_count(self, endurance_min: float = 25.0, reserve_fraction: float = 0.25) -> int:
        usable_s = endurance_min * 60 * (1 - reserve_fraction)
        if usable_s <= 0:
            raise ValueError("endurance/reserve leaves no usable flight time")
        return max(1, math.ceil(self.flight_time_s / usable_s))

    def summary(self) -> dict[str, Any]:
        foot_w, foot_h = self.footprint_m
        return {
            "center": self.center.to_dict(),
            "width_m": self.width_m, "height_m": self.height_m,
            "altitude_m": self.altitude_m,
            "camera": self.camera.name,
            "front_overlap": self.front_overlap,
            "side_overlap": self.side_overlap,
            "speed_mps": self.speed_mps,
            "gsd_cm_per_px": round(self.gsd_cm_per_px, 3),
            "footprint_width_m": round(foot_w, 2),
            "footprint_height_m": round(foot_h, 2),
            "area_m2": round(self.area_m2, 1),
            "area_hectares": round(self.area_hectares, 3),
            "transect_count": self.transect_count,
            "photo_count": self.photo_count,
            "waypoint_count": len(self.waypoints),
            "flight_distance_m": round(self.flight_distance_m, 1),
            "flight_time_s": round(self.flight_time_s, 1),
            "flight_time_min": round(self.flight_time_s / 60, 2),
            "batteries_25min": self.battery_count(),
            "warnings": self.warnings,
        }


def transect_spacing_m(camera: Camera, altitude_m: float, side_overlap: float) -> float:
    validate_overlap(side_overlap, "side_overlap").raise_if_invalid()
    footprint_w, _ = camera.footprint_m(altitude_m)
    return footprint_w * (1 - side_overlap)


def photo_spacing_m(camera: Camera, altitude_m: float, front_overlap: float) -> float:
    validate_overlap(front_overlap, "front_overlap").raise_if_invalid()
    _, footprint_h = camera.footprint_m(altitude_m)
    return footprint_h * (1 - front_overlap)


def max_speed_for_blur(gsd_cm_per_px: float, shutter_s: float = 1 / 1000,
                       max_blur_px: float = 1.0) -> float:
    """Speed at which ground motion during exposure equals max_blur_px."""
    if shutter_s <= 0 or gsd_cm_per_px <= 0:
        raise ValueError("gsd and shutter must be positive")
    return (gsd_cm_per_px / 100.0) * max_blur_px / shutter_s


def plan_survey(center: LatLon, width_m: float, height_m: float,
                altitude_m: float = 80.0, camera: Camera | None = None,
                front_overlap: float = 0.75, side_overlap: float = 0.65,
                speed_mps: float = 8.0, rotation_deg: float = 0.0,
                margin_m: float = 0.0) -> SurveyPlan:
    camera = camera or Camera()
    result = ValidationResult()
    if width_m <= 0 or height_m <= 0:
        result.add_error("width_m/height_m must be positive")
    if speed_mps <= 0:
        result.add_error("speed_mps must be positive")
    result.merge(validate_altitude(altitude_m))
    result.merge(validate_overlap(front_overlap, "front_overlap"))
    result.merge(validate_overlap(side_overlap, "side_overlap"))
    result.raise_if_invalid()

    effective_w = width_m + 2 * margin_m
    effective_h = height_m + 2 * margin_m
    line_spacing = transect_spacing_m(camera, altitude_m, side_overlap)
    shot_spacing = photo_spacing_m(camera, altitude_m, front_overlap)

    # Transects run along the height (north) direction, spaced across width.
    transect_offsets: list[float] = []
    x = -effective_w / 2
    while x <= effective_w / 2 + 1e-6:
        transect_offsets.append(min(x, effective_w / 2))
        x += line_spacing
    if len(transect_offsets) == 1:
        transect_offsets.append(effective_w / 2)

    theta = math.radians(rotation_deg)

    def place(east: float, north: float) -> LatLon:
        re = east * math.cos(theta) - north * math.sin(theta)
        rn = east * math.sin(theta) + north * math.cos(theta)
        return from_enu(ENU(re, rn), center)

    waypoints: list[Waypoint] = []
    photos: list[LatLon] = []
    index = 0
    for line_no, east in enumerate(transect_offsets):
        north_start, north_end = -effective_h / 2, effective_h / 2
        if line_no % 2 == 1:  # boustrophedon: alternate direction
            north_start, north_end = north_end, north_start
        start = place(east, north_start)
        end = place(east, north_end)
        heading = (rotation_deg + (0 if north_end > north_start else 180)) % 360
        for point in (start, end):
            waypoints.append(Waypoint(point.lat, point.lon, altitude_m,
                                      speed_mps=speed_mps,
                                      action=WaypointAction.NONE,
                                      heading_deg=heading, index=index))
            index += 1
        # Photo positions along this transect.
        steps = max(1, math.ceil(effective_h / shot_spacing))
        for step in range(steps + 1):
            north = north_start + (north_end - north_start) * step / steps
            photos.append(place(east, north))

    plan = SurveyPlan(center=center, width_m=width_m, height_m=height_m,
                      altitude_m=altitude_m, camera=camera,
                      front_overlap=front_overlap, side_overlap=side_overlap,
                      speed_mps=speed_mps, waypoints=waypoints,
                      photo_positions=photos,
                      transect_count=len(transect_offsets),
                      warnings=result.warnings)
    blur_limit = max_speed_for_blur(plan.gsd_cm_per_px)
    if speed_mps > blur_limit:
        plan.warnings.append(
            f"speed {speed_mps} m/s may blur at 1/1000s (limit ~{blur_limit:.1f} m/s)")
    return plan


def plan_polygon_survey(polygon: list[LatLon], altitude_m: float = 80.0,
                        camera: Camera | None = None, front_overlap: float = 0.75,
                        side_overlap: float = 0.65, speed_mps: float = 8.0) -> SurveyPlan:
    """Plan over the polygon's bounding rectangle, reporting true area too."""
    from .geometry import bbox_dimensions_m, polygon_centroid
    from .models import BoundingBox
    if len(polygon) < 3:
        raise ValueError("polygon needs at least 3 points")
    bbox = BoundingBox.from_points(polygon)
    width, height = bbox_dimensions_m(bbox)
    plan = plan_survey(polygon_centroid(polygon), width, height, altitude_m,
                       camera, front_overlap, side_overlap, speed_mps)
    true_area = polygon_area_m2(polygon)
    plan.warnings.append(
        f"polygon area {true_area:.0f} m2 vs bounding rectangle {plan.area_m2:.0f} m2")
    return plan


def split_into_batteries(plan: SurveyPlan, endurance_min: float = 25.0,
                         reserve_fraction: float = 0.25) -> list[list[Waypoint]]:
    """Split waypoints into chunks each flyable on one battery."""
    usable_s = endurance_min * 60 * (1 - reserve_fraction)
    max_distance = usable_s * plan.speed_mps / 1.15
    chunks: list[list[Waypoint]] = []
    current: list[Waypoint] = []
    travelled = 0.0
    previous: Waypoint | None = None
    for wp in plan.waypoints:
        if previous is not None:
            leg = haversine_m(LatLon(previous.lat, previous.lon), LatLon(wp.lat, wp.lon))
            if current and travelled + leg > max_distance:
                chunks.append(current)
                current, travelled = [], 0.0
            else:
                travelled += leg
        current.append(wp)
        previous = wp
    if current:
        chunks.append(current)
    return chunks or [[]]


def estimate_data_volume_gb(photo_count: int, megapixels: float,
                            bytes_per_pixel: float = 0.35) -> float:
    """Rough JPEG volume estimate for a survey."""
    if photo_count < 0 or megapixels <= 0:
        raise ValueError("invalid photo count / megapixels")
    return photo_count * megapixels * 1_000_000 * bytes_per_pixel / 1e9


def recommended_altitude(camera: Camera, target_gsd_cm: float,
                         ceiling_m: float = 120.0) -> dict[str, Any]:
    altitude = camera.altitude_for_gsd(target_gsd_cm)
    return {"target_gsd_cm_per_px": target_gsd_cm,
            "altitude_m": round(altitude, 2),
            "within_ceiling": altitude <= ceiling_m,
            "footprint_m": [round(v, 2) for v in camera.footprint_m(altitude)]}
