"""Geofencing: inclusion fences, no-fly zones, altitude ceilings."""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Any

from .geometry import distance_to_polygon_m, haversine_m, point_in_polygon
from .mission import Mission
from .models import LatLon
from .validation import ValidationResult


@dataclass
class PolygonFence:
    name: str
    polygon: list[LatLon]
    max_altitude_m: float = 120.0
    min_altitude_m: float = 0.0

    def __post_init__(self) -> None:
        if len(self.polygon) < 3:
            raise ValueError("fence polygon needs at least 3 points")
        if self.min_altitude_m > self.max_altitude_m:
            raise ValueError("min altitude exceeds max altitude")

    def contains(self, point: LatLon, alt_m: float | None = None) -> bool:
        if not point_in_polygon(point, self.polygon):
            return False
        if alt_m is not None and not self.min_altitude_m <= alt_m <= self.max_altitude_m:
            return False
        return True

    def distance_outside_m(self, point: LatLon) -> float:
        return distance_to_polygon_m(point, self.polygon)


@dataclass
class CircularFence:
    name: str
    center: LatLon
    radius_m: float
    max_altitude_m: float = 120.0

    def __post_init__(self) -> None:
        if self.radius_m <= 0:
            raise ValueError("radius must be positive")

    def contains(self, point: LatLon, alt_m: float | None = None) -> bool:
        if haversine_m(self.center, point) > self.radius_m:
            return False
        if alt_m is not None and alt_m > self.max_altitude_m:
            return False
        return True


@dataclass
class NoFlyZone:
    name: str
    polygon: list[LatLon] | None = None
    center: LatLon | None = None
    radius_m: float | None = None
    ceiling_m: float | None = None  # zone applies below this altitude

    def __post_init__(self) -> None:
        if self.polygon is None and (self.center is None or self.radius_m is None):
            raise ValueError("no-fly zone needs a polygon or center+radius")
        if self.polygon is not None and len(self.polygon) < 3:
            raise ValueError("no-fly polygon needs at least 3 points")

    def violates(self, point: LatLon, alt_m: float) -> bool:
        if self.ceiling_m is not None and alt_m > self.ceiling_m:
            return False
        if self.polygon is not None:
            return point_in_polygon(point, self.polygon)
        assert self.center is not None and self.radius_m is not None
        return haversine_m(self.center, point) <= self.radius_m


@dataclass
class GeofenceSet:
    inclusion: list[PolygonFence | CircularFence] = field(default_factory=list)
    no_fly: list[NoFlyZone] = field(default_factory=list)
    global_ceiling_m: float = 120.0
    max_distance_from_home_m: float | None = None
    home: LatLon | None = None

    def check_point(self, point: LatLon, alt_m: float) -> ValidationResult:
        result = ValidationResult()
        if alt_m > self.global_ceiling_m:
            result.add_error(f"altitude {alt_m} m exceeds ceiling {self.global_ceiling_m} m")
        if self.inclusion and not any(f.contains(point, alt_m) for f in self.inclusion):
            result.add_error("point is outside all inclusion fences")
        for zone in self.no_fly:
            if zone.violates(point, alt_m):
                result.add_error(f"point is inside no-fly zone {zone.name!r}")
        if self.home is not None and self.max_distance_from_home_m is not None:
            distance = haversine_m(self.home, point)
            if distance > self.max_distance_from_home_m:
                result.add_error(
                    f"point is {distance:.0f} m from home, limit {self.max_distance_from_home_m:.0f} m")
        return result

    def check_mission(self, mission: Mission, sample_legs: bool = True) -> dict[str, Any]:
        """Check every waypoint (and interpolated leg samples)."""
        from .geometry import interpolate
        violations: list[dict[str, Any]] = []
        checked = 0
        points: list[tuple[int, LatLon, float]] = []
        for wp in mission.waypoints:
            points.append((wp.index, LatLon(wp.lat, wp.lon), wp.alt_m))
        if sample_legs:
            for a, b in zip(mission.waypoints, mission.waypoints[1:]):
                pa, pb = LatLon(a.lat, a.lon), LatLon(b.lat, b.lon)
                for fraction in (0.25, 0.5, 0.75):
                    points.append((a.index, interpolate(pa, pb, fraction),
                                   a.alt_m + (b.alt_m - a.alt_m) * fraction))
        for index, point, alt in points:
            checked += 1
            result = self.check_point(point, alt)
            for error in result.errors:
                violations.append({"waypoint_index": index, "lat": point.lat,
                                   "lon": point.lon, "alt_m": alt, "error": error})
        return {"ok": not violations, "checked_points": checked,
                "violation_count": len(violations), "violations": violations}

    def to_dict(self) -> dict[str, Any]:
        return {
            "global_ceiling_m": self.global_ceiling_m,
            "max_distance_from_home_m": self.max_distance_from_home_m,
            "inclusion_fences": [f.name for f in self.inclusion],
            "no_fly_zones": [z.name for z in self.no_fly],
        }
