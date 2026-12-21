"""Photogrammetry: pinhole camera, triangulation, quality scoring."""
from __future__ import annotations

import math
import statistics
from dataclasses import dataclass
from typing import Any

from .models import Camera


@dataclass(frozen=True)
class Vec3:
    x: float
    y: float
    z: float

    def __add__(self, other: "Vec3") -> "Vec3":
        return Vec3(self.x + other.x, self.y + other.y, self.z + other.z)

    def __sub__(self, other: "Vec3") -> "Vec3":
        return Vec3(self.x - other.x, self.y - other.y, self.z - other.z)

    def scale(self, factor: float) -> "Vec3":
        return Vec3(self.x * factor, self.y * factor, self.z * factor)

    def dot(self, other: "Vec3") -> float:
        return self.x * other.x + self.y * other.y + self.z * other.z

    def cross(self, other: "Vec3") -> "Vec3":
        return Vec3(self.y * other.z - self.z * other.y,
                    self.z * other.x - self.x * other.z,
                    self.x * other.y - self.y * other.x)

    @property
    def norm(self) -> float:
        return math.sqrt(self.dot(self))

    def normalized(self) -> "Vec3":
        n = self.norm
        if n == 0:
            raise ValueError("cannot normalize zero vector")
        return self.scale(1.0 / n)

    def distance_to(self, other: "Vec3") -> float:
        return (self - other).norm

    def to_tuple(self) -> tuple[float, float, float]:
        return (self.x, self.y, self.z)


@dataclass
class PinholeCamera:
    """Nadir-looking pinhole camera positioned in local ENU metres."""
    camera: Camera
    position: Vec3  # z is altitude above ground plane z=0
    yaw_deg: float = 0.0

    @property
    def focal_px(self) -> float:
        return self.camera.focal_length_mm / self.camera.pixel_pitch_mm

    @property
    def principal_point(self) -> tuple[float, float]:
        return (self.camera.image_width_px / 2, self.camera.image_height_px / 2)

    def project(self, point: Vec3) -> tuple[float, float] | None:
        """Project a ground point to pixel coordinates (None if behind)."""
        depth = self.position.z - point.z
        if depth <= 0:
            return None
        dx, dy = point.x - self.position.x, point.y - self.position.y
        yaw = math.radians(self.yaw_deg)
        # Rotate world offset into camera frame (x right, y forward).
        cam_x = dx * math.cos(yaw) - dy * math.sin(yaw)
        cam_y = dx * math.sin(yaw) + dy * math.cos(yaw)
        cx, cy = self.principal_point
        u = cx + self.focal_px * cam_x / depth
        v = cy - self.focal_px * cam_y / depth
        return (u, v)

    def in_frame(self, point: Vec3, margin_px: float = 0.0) -> bool:
        projected = self.project(point)
        if projected is None:
            return False
        u, v = projected
        return (margin_px <= u <= self.camera.image_width_px - margin_px
                and margin_px <= v <= self.camera.image_height_px - margin_px)

    def ray(self, u: float, v: float) -> Vec3:
        """World-space ray direction through pixel (u, v), pointing down."""
        cx, cy = self.principal_point
        cam_x = (u - cx) / self.focal_px
        cam_y = -(v - cy) / self.focal_px
        yaw = math.radians(self.yaw_deg)
        world_x = cam_x * math.cos(yaw) + cam_y * math.sin(yaw)
        world_y = -cam_x * math.sin(yaw) + cam_y * math.cos(yaw)
        return Vec3(world_x, world_y, -1.0).normalized()

    def ground_footprint_corners(self) -> list[Vec3]:
        corners = []
        for u, v in [(0, 0), (self.camera.image_width_px, 0),
                     (self.camera.image_width_px, self.camera.image_height_px),
                     (0, self.camera.image_height_px)]:
            direction = self.ray(u, v)
            t = self.position.z / -direction.z
            corners.append(self.position + direction.scale(t))
        return corners


def triangulate(cam_a: PinholeCamera, pixel_a: tuple[float, float],
                cam_b: PinholeCamera, pixel_b: tuple[float, float]) -> Vec3:
    """Closest-point triangulation of two rays (midpoint of shortest segment)."""
    origin_a, dir_a = cam_a.position, cam_a.ray(*pixel_a)
    origin_b, dir_b = cam_b.position, cam_b.ray(*pixel_b)
    w0 = origin_a - origin_b
    a, b, c = dir_a.dot(dir_a), dir_a.dot(dir_b), dir_b.dot(dir_b)
    d, e = dir_a.dot(w0), dir_b.dot(w0)
    denominator = a * c - b * b
    if abs(denominator) < 1e-12:
        raise ValueError("rays are parallel; cannot triangulate")
    s = (b * e - c * d) / denominator
    t = (a * e - b * d) / denominator
    point_a = origin_a + dir_a.scale(s)
    point_b = origin_b + dir_b.scale(t)
    return (point_a + point_b).scale(0.5)


def reprojection_errors(cameras: list[PinholeCamera],
                        observations: list[tuple[int, tuple[float, float]]],
                        point: Vec3) -> list[float]:
    errors = []
    for cam_index, (u, v) in observations:
        projected = cameras[cam_index].project(point)
        if projected is None:
            errors.append(float("inf"))
        else:
            errors.append(math.hypot(projected[0] - u, projected[1] - v))
    return errors


def error_statistics(errors: list[float]) -> dict[str, Any]:
    finite = [e for e in errors if math.isfinite(e)]
    if not finite:
        return {"count": 0, "mean_px": None, "rms_px": None, "max_px": None}
    rms = math.sqrt(sum(e * e for e in finite) / len(finite))
    return {"count": len(finite), "mean_px": round(statistics.fmean(finite), 4),
            "median_px": round(statistics.median(finite), 4),
            "rms_px": round(rms, 4), "max_px": round(max(finite), 4),
            "stdev_px": round(statistics.pstdev(finite), 4) if len(finite) > 1 else 0.0}


def baseline_height_ratio(baseline_m: float, altitude_m: float) -> float:
    if altitude_m <= 0:
        raise ValueError("altitude must be positive")
    return baseline_m / altitude_m


def vertical_accuracy_estimate(gsd_cm: float, front_overlap: float) -> float:
    """Rule-of-thumb vertical RMSE (cm): ~2-3x GSD, worse at low overlap."""
    if gsd_cm <= 0:
        raise ValueError("gsd must be positive")
    factor = 3.0 - 1.2 * max(0.0, min(0.9, front_overlap))
    return gsd_cm * factor


def horizontal_accuracy_estimate(gsd_cm: float, with_gcp: bool = False) -> float:
    if gsd_cm <= 0:
        raise ValueError("gsd must be positive")
    return gsd_cm * (1.0 if with_gcp else 2.5)


def overlap_between_footprints(offset_m: float, footprint_m: float) -> float:
    if footprint_m <= 0:
        raise ValueError("footprint must be positive")
    return max(0.0, 1.0 - abs(offset_m) / footprint_m)


def survey_quality_score(front_overlap: float, side_overlap: float,
                         gsd_cm: float, photo_count: int,
                         mean_reprojection_px: float | None = None) -> dict[str, Any]:
    """0-100 heuristic quality score with per-factor breakdown."""
    factors: dict[str, float] = {}
    factors["front_overlap"] = 25 * min(1.0, front_overlap / 0.8)
    factors["side_overlap"] = 20 * min(1.0, side_overlap / 0.7)
    factors["gsd"] = 20 * max(0.0, 1.0 - max(0.0, gsd_cm - 2.0) / 10.0)
    factors["photo_count"] = 15 * min(1.0, photo_count / 200)
    if mean_reprojection_px is None:
        factors["reprojection"] = 10.0  # neutral when unknown
    else:
        factors["reprojection"] = 20 * max(0.0, 1.0 - mean_reprojection_px / 2.0)
    total = sum(factors.values())
    grade = ("excellent" if total >= 85 else "good" if total >= 70
             else "fair" if total >= 50 else "poor")
    return {"score": round(total, 1), "grade": grade,
            "factors": {k: round(v, 1) for k, v in factors.items()}}


def ground_control_recommendation(area_hectares: float) -> dict[str, Any]:
    if area_hectares <= 0:
        raise ValueError("area must be positive")
    # Common guidance: at least 5 GCPs, roughly one per 5-10 hectares.
    recommended = max(5, math.ceil(area_hectares / 7.5))
    checkpoints = max(3, recommended // 2)
    return {"area_hectares": round(area_hectares, 2),
            "recommended_gcps": recommended,
            "recommended_checkpoints": checkpoints,
            "layout": "corners + centre, then distribute evenly; avoid straight lines"}
