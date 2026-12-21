"""Waypoint missions: construction, statistics, validation, conversion."""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Any

from .flight_planner import SurveyPlan
from .geometry import bearing_deg, haversine_m
from .models import (LatLon, MissionStatus, Waypoint, WaypointAction, _now, _uid)
from .validation import ValidationResult


@dataclass
class Mission:
    name: str
    waypoints: list[Waypoint] = field(default_factory=list)
    id: str = field(default_factory=lambda: _uid("msn"))
    project_id: str | None = None
    status: MissionStatus = MissionStatus.DRAFT
    home: LatLon | None = None
    created_at: str = field(default_factory=_now)
    notes: str = ""

    def __post_init__(self) -> None:
        if not self.name.strip():
            raise ValueError("mission name must not be empty")
        self.reindex()

    def reindex(self) -> None:
        for i, wp in enumerate(self.waypoints):
            wp.index = i

    def add_waypoint(self, waypoint: Waypoint) -> Waypoint:
        waypoint.index = len(self.waypoints)
        self.waypoints.append(waypoint)
        return waypoint

    def add_point(self, lat: float, lon: float, alt_m: float, **kwargs: Any) -> Waypoint:
        return self.add_waypoint(Waypoint(lat, lon, alt_m, **kwargs))

    def remove_waypoint(self, index: int) -> Waypoint:
        removed = self.waypoints.pop(index)
        self.reindex()
        return removed

    def insert_waypoint(self, index: int, waypoint: Waypoint) -> None:
        self.waypoints.insert(index, waypoint)
        self.reindex()

    def legs(self) -> list[dict[str, Any]]:
        legs = []
        for a, b in zip(self.waypoints, self.waypoints[1:]):
            pa, pb = LatLon(a.lat, a.lon), LatLon(b.lat, b.lon)
            distance = haversine_m(pa, pb)
            climb = b.alt_m - a.alt_m
            speed = (a.speed_mps + b.speed_mps) / 2
            legs.append({
                "from": a.index, "to": b.index,
                "distance_m": round(distance, 2),
                "bearing_deg": round(bearing_deg(pa, pb), 2),
                "climb_m": round(climb, 2),
                "duration_s": round(distance / speed + b.hover_s, 2) if speed else 0.0,
            })
        return legs

    @property
    def total_distance_m(self) -> float:
        return sum(leg["distance_m"] for leg in self.legs())

    @property
    def total_duration_s(self) -> float:
        return sum(leg["duration_s"] for leg in self.legs())

    @property
    def max_altitude_m(self) -> float:
        return max((w.alt_m for w in self.waypoints), default=0.0)

    @property
    def min_altitude_m(self) -> float:
        return min((w.alt_m for w in self.waypoints), default=0.0)

    @property
    def photo_count(self) -> int:
        return sum(1 for w in self.waypoints if w.action == WaypointAction.TAKE_PHOTO)

    def validate(self, ceiling_m: float = 120.0, max_leg_m: float = 5000.0,
                 min_altitude_m: float = 5.0) -> ValidationResult:
        result = ValidationResult()
        if len(self.waypoints) < 2:
            result.add_error("mission needs at least 2 waypoints")
        for wp in self.waypoints:
            if wp.alt_m > ceiling_m:
                result.add_error(f"waypoint {wp.index} altitude {wp.alt_m} exceeds ceiling {ceiling_m}")
            if wp.alt_m < min_altitude_m and wp.action != WaypointAction.LAND:
                result.add_warning(f"waypoint {wp.index} very low ({wp.alt_m} m)")
            if wp.speed_mps > 20:
                result.add_warning(f"waypoint {wp.index} speed {wp.speed_mps} m/s is high for mapping")
        for leg in self.legs():
            if leg["distance_m"] > max_leg_m:
                result.add_warning(f"leg {leg['from']}->{leg['to']} is {leg['distance_m']:.0f} m")
            if abs(leg["climb_m"]) > 50:
                result.add_warning(f"leg {leg['from']}->{leg['to']} climbs {leg['climb_m']:.0f} m")
        return result

    def summary(self) -> dict[str, Any]:
        return {
            "id": self.id, "name": self.name, "status": self.status.value,
            "project_id": self.project_id,
            "waypoint_count": len(self.waypoints),
            "photo_count": self.photo_count,
            "total_distance_m": round(self.total_distance_m, 1),
            "total_duration_s": round(self.total_duration_s, 1),
            "max_altitude_m": self.max_altitude_m,
            "min_altitude_m": self.min_altitude_m,
            "home": self.home.to_dict() if self.home else None,
            "created_at": self.created_at,
        }

    def to_dict(self) -> dict[str, Any]:
        return {**self.summary(), "notes": self.notes,
                "waypoints": [w.to_dict() for w in self.waypoints]}

    @classmethod
    def from_dict(cls, data: dict[str, Any]) -> "Mission":
        home = data.get("home")
        mission = cls(name=data["name"],
                      waypoints=[Waypoint.from_dict(w) for w in data.get("waypoints", [])],
                      id=data.get("id") or _uid("msn"),
                      project_id=data.get("project_id"),
                      status=MissionStatus(data.get("status", "draft")),
                      home=LatLon.from_dict(home) if home else None,
                      notes=data.get("notes", ""))
        return mission

    @classmethod
    def from_plan(cls, name: str, plan: SurveyPlan,
                  project_id: str | None = None) -> "Mission":
        waypoints = []
        for wp in plan.waypoints:
            waypoints.append(Waypoint(wp.lat, wp.lon, wp.alt_m, wp.speed_mps,
                                      wp.action, wp.heading_deg, wp.hover_s, wp.index))
        # Mark photo positions as photo waypoints appended after the grid path
        # is not desirable; instead flag grid endpoints for capture.
        for wp in waypoints:
            wp.action = WaypointAction.TAKE_PHOTO
        return cls(name=name, waypoints=waypoints, project_id=project_id,
                   status=MissionStatus.PLANNED, home=plan.center,
                   notes=(f"Survey {plan.width_m:.0f}x{plan.height_m:.0f} m at "
                          f"{plan.altitude_m:.0f} m, GSD {plan.gsd_cm_per_px:.2f} cm/px, "
                          f"{plan.photo_count} photos planned"))

    def reversed(self) -> "Mission":
        clone = Mission.from_dict(self.to_dict())
        clone.waypoints.reverse()
        clone.reindex()
        clone.name = self.name + " (reversed)"
        return clone

    def with_altitude(self, alt_m: float) -> "Mission":
        clone = Mission.from_dict(self.to_dict())
        for wp in clone.waypoints:
            wp.alt_m = alt_m
        return clone


def orbit_mission(name: str, center: LatLon, radius_m: float, altitude_m: float,
                  points: int = 24, speed_mps: float = 5.0) -> Mission:
    """Circular inspection orbit around a point of interest."""
    from .geometry import destination
    if radius_m <= 0 or points < 4:
        raise ValueError("radius must be positive and points >= 4")
    mission = Mission(name=name, home=center, status=MissionStatus.PLANNED)
    for i in range(points):
        bearing = 360.0 * i / points
        point = destination(center, bearing, radius_m)
        heading = (bearing + 180) % 360  # face the centre
        mission.add_point(point.lat, point.lon, altitude_m,
                          speed_mps=speed_mps, heading_deg=heading)
    first = mission.waypoints[0]
    mission.add_point(first.lat, first.lon, altitude_m, speed_mps=speed_mps,
                      heading_deg=first.heading_deg)
    return mission


def corridor_mission(name: str, path: list[LatLon], altitude_m: float,
                     speed_mps: float = 10.0) -> Mission:
    if len(path) < 2:
        raise ValueError("corridor needs at least 2 points")
    mission = Mission(name=name, home=path[0], status=MissionStatus.PLANNED)
    for point in path:
        mission.add_point(point.lat, point.lon, altitude_m, speed_mps=speed_mps)
    return mission


def estimate_energy_wh(mission: Mission, hover_power_w: float = 180.0,
                       cruise_power_w: float = 220.0) -> float:
    hover_s = sum(w.hover_s for w in mission.waypoints)
    cruise_s = max(0.0, mission.total_duration_s - hover_s)
    return (hover_s * hover_power_w + cruise_s * cruise_power_w) / 3600.0
