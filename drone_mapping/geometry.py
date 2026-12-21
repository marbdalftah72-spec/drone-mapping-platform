"""Geodesy and planar geometry helpers (WGS-84 sphere approximation)."""
from __future__ import annotations

import math
from dataclasses import dataclass

from .models import BoundingBox, LatLon

EARTH_RADIUS_M = 6_371_008.8


def haversine_m(a: LatLon, b: LatLon) -> float:
    phi1, phi2 = math.radians(a.lat), math.radians(b.lat)
    dphi = math.radians(b.lat - a.lat)
    dlambda = math.radians(b.lon - a.lon)
    h = math.sin(dphi / 2) ** 2 + math.cos(phi1) * math.cos(phi2) * math.sin(dlambda / 2) ** 2
    return 2 * EARTH_RADIUS_M * math.asin(min(1.0, math.sqrt(h)))


def bearing_deg(a: LatLon, b: LatLon) -> float:
    phi1, phi2 = math.radians(a.lat), math.radians(b.lat)
    dlambda = math.radians(b.lon - a.lon)
    y = math.sin(dlambda) * math.cos(phi2)
    x = math.cos(phi1) * math.sin(phi2) - math.sin(phi1) * math.cos(phi2) * math.cos(dlambda)
    return (math.degrees(math.atan2(y, x)) + 360.0) % 360.0


def destination(start: LatLon, bearing: float, distance_m: float) -> LatLon:
    delta = distance_m / EARTH_RADIUS_M
    theta = math.radians(bearing)
    phi1, lambda1 = math.radians(start.lat), math.radians(start.lon)
    phi2 = math.asin(math.sin(phi1) * math.cos(delta)
                     + math.cos(phi1) * math.sin(delta) * math.cos(theta))
    lambda2 = lambda1 + math.atan2(math.sin(theta) * math.sin(delta) * math.cos(phi1),
                                   math.cos(delta) - math.sin(phi1) * math.sin(phi2))
    lon = (math.degrees(lambda2) + 540.0) % 360.0 - 180.0
    return LatLon(math.degrees(phi2), lon)


def midpoint(a: LatLon, b: LatLon) -> LatLon:
    phi1, phi2 = math.radians(a.lat), math.radians(b.lat)
    lambda1 = math.radians(a.lon)
    dlambda = math.radians(b.lon - a.lon)
    bx = math.cos(phi2) * math.cos(dlambda)
    by = math.cos(phi2) * math.sin(dlambda)
    phi3 = math.atan2(math.sin(phi1) + math.sin(phi2),
                      math.sqrt((math.cos(phi1) + bx) ** 2 + by ** 2))
    lambda3 = lambda1 + math.atan2(by, math.cos(phi1) + bx)
    return LatLon(math.degrees(phi3), (math.degrees(lambda3) + 540) % 360 - 180)


def path_length_m(points: list[LatLon]) -> float:
    return sum(haversine_m(points[i], points[i + 1]) for i in range(len(points) - 1))


def interpolate(a: LatLon, b: LatLon, fraction: float) -> LatLon:
    if not 0.0 <= fraction <= 1.0:
        raise ValueError("fraction must be in [0, 1]")
    total = haversine_m(a, b)
    if total == 0:
        return a
    return destination(a, bearing_deg(a, b), total * fraction)


def densify(points: list[LatLon], max_segment_m: float) -> list[LatLon]:
    if max_segment_m <= 0:
        raise ValueError("max_segment_m must be positive")
    if len(points) < 2:
        return list(points)
    out: list[LatLon] = [points[0]]
    for a, b in zip(points, points[1:]):
        dist = haversine_m(a, b)
        steps = max(1, math.ceil(dist / max_segment_m))
        for i in range(1, steps + 1):
            out.append(interpolate(a, b, i / steps))
    return out


@dataclass(frozen=True)
class ENU:
    """Local tangent-plane coordinates in metres (east, north, up)."""
    east_m: float
    north_m: float
    up_m: float = 0.0


def to_enu(point: LatLon, origin: LatLon, alt_m: float = 0.0) -> ENU:
    east = math.radians(point.lon - origin.lon) * EARTH_RADIUS_M * math.cos(math.radians(origin.lat))
    north = math.radians(point.lat - origin.lat) * EARTH_RADIUS_M
    return ENU(east, north, alt_m)


def from_enu(enu: ENU, origin: LatLon) -> LatLon:
    lat = origin.lat + math.degrees(enu.north_m / EARTH_RADIUS_M)
    lon = origin.lon + math.degrees(
        enu.east_m / (EARTH_RADIUS_M * math.cos(math.radians(origin.lat))))
    return LatLon(lat, (lon + 540) % 360 - 180)


def polygon_area_m2(polygon: list[LatLon]) -> float:
    if len(polygon) < 3:
        return 0.0
    origin = polygon[0]
    pts = [to_enu(p, origin) for p in polygon]
    area = 0.0
    for i in range(len(pts)):
        j = (i + 1) % len(pts)
        area += pts[i].east_m * pts[j].north_m - pts[j].east_m * pts[i].north_m
    return abs(area) / 2.0


def polygon_perimeter_m(polygon: list[LatLon]) -> float:
    if len(polygon) < 2:
        return 0.0
    return path_length_m(polygon + [polygon[0]])


def polygon_centroid(polygon: list[LatLon]) -> LatLon:
    if not polygon:
        raise ValueError("empty polygon")
    origin = polygon[0]
    pts = [to_enu(p, origin) for p in polygon]
    cross_sum = cx = cy = 0.0
    for i in range(len(pts)):
        j = (i + 1) % len(pts)
        cross = pts[i].east_m * pts[j].north_m - pts[j].east_m * pts[i].north_m
        cross_sum += cross
        cx += (pts[i].east_m + pts[j].east_m) * cross
        cy += (pts[i].north_m + pts[j].north_m) * cross
    if abs(cross_sum) < 1e-9:
        return LatLon(sum(p.lat for p in polygon) / len(polygon),
                      sum(p.lon for p in polygon) / len(polygon))
    factor = 1.0 / (3.0 * cross_sum)
    return from_enu(ENU(cx * factor, cy * factor), origin)


def point_in_polygon(point: LatLon, polygon: list[LatLon]) -> bool:
    if len(polygon) < 3:
        return False
    inside = False
    x, y = point.lon, point.lat
    for i in range(len(polygon)):
        xi, yi = polygon[i].lon, polygon[i].lat
        xj, yj = polygon[(i + 1) % len(polygon)].lon, polygon[(i + 1) % len(polygon)].lat
        if (yi > y) != (yj > y):
            x_intersect = xi + (y - yi) * (xj - xi) / (yj - yi)
            if x < x_intersect:
                inside = not inside
    return inside


def distance_to_segment_m(point: LatLon, a: LatLon, b: LatLon) -> float:
    origin = a
    p, pa, pb = to_enu(point, origin), to_enu(a, origin), to_enu(b, origin)
    dx, dy = pb.east_m - pa.east_m, pb.north_m - pa.north_m
    length_sq = dx * dx + dy * dy
    if length_sq == 0:
        return haversine_m(point, a)
    t = max(0.0, min(1.0, ((p.east_m - pa.east_m) * dx + (p.north_m - pa.north_m) * dy) / length_sq))
    proj = ENU(pa.east_m + t * dx, pa.north_m + t * dy)
    return math.hypot(p.east_m - proj.east_m, p.north_m - proj.north_m)


def distance_to_polygon_m(point: LatLon, polygon: list[LatLon]) -> float:
    if point_in_polygon(point, polygon):
        return 0.0
    return min(distance_to_segment_m(point, polygon[i], polygon[(i + 1) % len(polygon)])
               for i in range(len(polygon)))


def rectangle_polygon(center: LatLon, width_m: float, height_m: float,
                      rotation_deg: float = 0.0) -> list[LatLon]:
    if width_m <= 0 or height_m <= 0:
        raise ValueError("width/height must be positive")
    theta = math.radians(rotation_deg)
    corners = []
    for east, north in [(-width_m/2, -height_m/2), (width_m/2, -height_m/2),
                        (width_m/2, height_m/2), (-width_m/2, height_m/2)]:
        rotated_e = east * math.cos(theta) - north * math.sin(theta)
        rotated_n = east * math.sin(theta) + north * math.cos(theta)
        corners.append(from_enu(ENU(rotated_e, rotated_n), center))
    return corners


def bbox_area_m2(bbox: BoundingBox) -> float:
    return polygon_area_m2(bbox.corners())


def bbox_dimensions_m(bbox: BoundingBox) -> tuple[float, float]:
    width = haversine_m(LatLon(bbox.min_lat, bbox.min_lon), LatLon(bbox.min_lat, bbox.max_lon))
    height = haversine_m(LatLon(bbox.min_lat, bbox.min_lon), LatLon(bbox.max_lat, bbox.min_lon))
    return width, height


def cross_track_error_m(point: LatLon, line_start: LatLon, line_end: LatLon) -> float:
    return distance_to_segment_m(point, line_start, line_end)


def simplify_path(points: list[LatLon], tolerance_m: float) -> list[LatLon]:
    """Douglas-Peucker simplification in local ENU space."""
    if len(points) <= 2 or tolerance_m <= 0:
        return list(points)
    origin = points[0]
    enu = [to_enu(p, origin) for p in points]

    def recurse(start: int, end: int, keep: set[int]) -> None:
        if end <= start + 1:
            return
        a, b = enu[start], enu[end]
        dx, dy = b.east_m - a.east_m, b.north_m - a.north_m
        length = math.hypot(dx, dy) or 1.0
        worst, worst_idx = -1.0, -1
        for i in range(start + 1, end):
            dist = abs(dy * enu[i].east_m - dx * enu[i].north_m
                       + b.east_m * a.north_m - b.north_m * a.east_m) / length
            if dist > worst:
                worst, worst_idx = dist, i
        if worst > tolerance_m:
            keep.add(worst_idx)
            recurse(start, worst_idx, keep)
            recurse(worst_idx, end, keep)

    keep = {0, len(points) - 1}
    recurse(0, len(points) - 1, keep)
    return [points[i] for i in sorted(keep)]
