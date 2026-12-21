"""Orthomosaic planning: source-image footprints, blending, metadata."""
from __future__ import annotations

import math
import statistics
from dataclasses import dataclass, field
from typing import Any

from .flight_planner import SurveyPlan
from .geometry import ENU, from_enu, rectangle_polygon, to_enu
from .models import BoundingBox, Camera, LatLon
from .tiles import Tile, tiles_for_bbox, zoom_for_gsd


@dataclass
class SourceImage:
    name: str
    center: LatLon
    altitude_m: float
    camera: Camera
    yaw_deg: float = 0.0

    @property
    def footprint_m(self) -> tuple[float, float]:
        return self.camera.footprint_m(self.altitude_m)

    @property
    def gsd_cm_per_px(self) -> float:
        return self.camera.gsd_cm_per_px(self.altitude_m)

    def footprint_polygon(self) -> list[LatLon]:
        width, height = self.footprint_m
        return rectangle_polygon(self.center, width, height, self.yaw_deg)

    def contains_ground_point(self, point: LatLon) -> bool:
        enu = to_enu(point, self.center)
        theta = math.radians(-self.yaw_deg)
        local_x = enu.east_m * math.cos(theta) - enu.north_m * math.sin(theta)
        local_y = enu.east_m * math.sin(theta) + enu.north_m * math.cos(theta)
        width, height = self.footprint_m
        return abs(local_x) <= width / 2 and abs(local_y) <= height / 2

    def blend_weight(self, point: LatLon, feather_fraction: float = 0.2) -> float:
        """Feathered blending weight: 1 in the centre, fading at edges."""
        if not self.contains_ground_point(point):
            return 0.0
        enu = to_enu(point, self.center)
        width, height = self.footprint_m
        dx = 1 - abs(enu.east_m) / (width / 2)
        dy = 1 - abs(enu.north_m) / (height / 2)
        edge = min(dx, dy)
        if feather_fraction <= 0:
            return 1.0
        return max(0.0, min(1.0, edge / feather_fraction))


@dataclass
class Orthomosaic:
    name: str
    images: list[SourceImage] = field(default_factory=list)
    target_gsd_cm: float | None = None

    def add_image(self, image: SourceImage) -> None:
        self.images.append(image)

    @property
    def bounds(self) -> BoundingBox:
        if not self.images:
            raise ValueError("mosaic has no images")
        corners: list[LatLon] = []
        for image in self.images:
            corners.extend(image.footprint_polygon())
        return BoundingBox.from_points(corners)

    @property
    def mean_gsd_cm(self) -> float:
        if not self.images:
            raise ValueError("mosaic has no images")
        return statistics.fmean(img.gsd_cm_per_px for img in self.images)

    def coverage_count(self, point: LatLon) -> int:
        return sum(1 for img in self.images if img.contains_ground_point(point))

    def coverage_grid(self, rows: int = 10, cols: int = 10) -> list[list[int]]:
        bounds = self.bounds
        grid = []
        for r in range(rows):
            row = []
            lat = bounds.min_lat + bounds.height_deg * (r + 0.5) / rows
            for c in range(cols):
                lon = bounds.min_lon + bounds.width_deg * (c + 0.5) / cols
                row.append(self.coverage_count(LatLon(lat, lon)))
            grid.append(row)
        return grid

    def coverage_statistics(self, rows: int = 20, cols: int = 20) -> dict[str, Any]:
        grid = self.coverage_grid(rows, cols)
        flat = [v for row in grid for v in row]
        covered = sum(1 for v in flat if v > 0) / len(flat)
        return {"sample_cells": len(flat),
                "covered_fraction": round(covered, 4),
                "mean_images_per_cell": round(statistics.fmean(flat), 3),
                "max_images_per_cell": max(flat),
                "gap_cells": sum(1 for v in flat if v == 0)}

    def output_dimensions_px(self) -> dict[str, Any]:
        from .geometry import bbox_dimensions_m
        width_m, height_m = bbox_dimensions_m(self.bounds)
        gsd_m = (self.target_gsd_cm or self.mean_gsd_cm) / 100.0
        return {"width_px": int(width_m / gsd_m), "height_px": int(height_m / gsd_m),
                "gsd_cm_per_px": round(gsd_m * 100, 3),
                "width_m": round(width_m, 1), "height_m": round(height_m, 1),
                "megapixels": round(int(width_m / gsd_m) * int(height_m / gsd_m) / 1e6, 2)}

    def tile_pyramid(self, min_zoom: int = 14) -> dict[str, Any]:
        bounds = self.bounds
        max_zoom = zoom_for_gsd(bounds.center.lat, self.mean_gsd_cm / 100)
        max_zoom = max(min_zoom, min(max_zoom, 22))
        per_zoom = {str(z): len(tiles_for_bbox(bounds, z))
                    for z in range(min_zoom, max_zoom + 1)}
        return {"min_zoom": min_zoom, "max_zoom": max_zoom,
                "per_zoom": per_zoom, "total_tiles": sum(per_zoom.values())}

    def metadata(self) -> dict[str, Any]:
        return {"name": self.name, "image_count": len(self.images),
                "bounds": self.bounds.to_dict(),
                "mean_gsd_cm_per_px": round(self.mean_gsd_cm, 3),
                "output": self.output_dimensions_px(),
                "coverage": self.coverage_statistics(),
                "crs": "EPSG:4326"}


def mosaic_from_plan(name: str, plan: SurveyPlan) -> Orthomosaic:
    mosaic = Orthomosaic(name=name)
    for i, position in enumerate(plan.photo_positions):
        mosaic.add_image(SourceImage(name=f"IMG_{i:04d}.jpg", center=position,
                                     altitude_m=plan.altitude_m, camera=plan.camera))
    return mosaic
