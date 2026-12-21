"""Point-cloud processing in local metric coordinates."""
from __future__ import annotations

import math
import statistics
from collections import defaultdict
from dataclasses import dataclass
from typing import Any, Iterable

from .photogrammetry import Vec3


@dataclass
class PointCloud:
    points: list[Vec3]
    colors: list[tuple[int, int, int]] | None = None

    def __post_init__(self) -> None:
        if self.colors is not None and len(self.colors) != len(self.points):
            raise ValueError("colors must match points in length")

    def __len__(self) -> int:
        return len(self.points)

    @classmethod
    def from_tuples(cls, tuples: Iterable[tuple[float, float, float]]) -> "PointCloud":
        return cls([Vec3(*t) for t in tuples])

    def bounds(self) -> dict[str, float]:
        if not self.points:
            raise ValueError("empty point cloud")
        xs = [p.x for p in self.points]
        ys = [p.y for p in self.points]
        zs = [p.z for p in self.points]
        return {"min_x": min(xs), "max_x": max(xs), "min_y": min(ys), "max_y": max(ys),
                "min_z": min(zs), "max_z": max(zs)}

    def centroid(self) -> Vec3:
        if not self.points:
            raise ValueError("empty point cloud")
        n = len(self.points)
        return Vec3(sum(p.x for p in self.points) / n,
                    sum(p.y for p in self.points) / n,
                    sum(p.z for p in self.points) / n)

    def height_statistics(self) -> dict[str, Any]:
        if not self.points:
            raise ValueError("empty point cloud")
        zs = sorted(p.z for p in self.points)
        def percentile(frac: float) -> float:
            index = min(len(zs) - 1, max(0, int(frac * len(zs))))
            return zs[index]
        return {"min_z": zs[0], "max_z": zs[-1],
                "mean_z": round(statistics.fmean(zs), 4),
                "median_z": statistics.median(zs),
                "p05_z": percentile(0.05), "p95_z": percentile(0.95),
                "stdev_z": round(statistics.pstdev(zs), 4) if len(zs) > 1 else 0.0}

    def density_per_m2(self) -> float:
        bounds = self.bounds()
        area = (bounds["max_x"] - bounds["min_x"]) * (bounds["max_y"] - bounds["min_y"])
        return len(self.points) / area if area > 0 else 0.0

    def translate(self, offset: Vec3) -> "PointCloud":
        return PointCloud([p + offset for p in self.points],
                          list(self.colors) if self.colors else None)

    def filter_height(self, min_z: float, max_z: float) -> "PointCloud":
        kept = [(p, c) for p, c in zip(self.points, self.colors or [None] * len(self.points))
                if min_z <= p.z <= max_z]
        colors = [c for _, c in kept] if self.colors else None
        return PointCloud([p for p, _ in kept], colors)  # type: ignore[arg-type]

    def summary(self) -> dict[str, Any]:
        if not self.points:
            return {"point_count": 0}
        return {"point_count": len(self.points), "bounds": self.bounds(),
                "centroid": list(self.centroid().to_tuple()),
                "density_per_m2": round(self.density_per_m2(), 3),
                "height": self.height_statistics()}


def voxel_downsample(cloud: PointCloud, voxel_size_m: float) -> PointCloud:
    if voxel_size_m <= 0:
        raise ValueError("voxel size must be positive")
    buckets: dict[tuple[int, int, int], list[Vec3]] = defaultdict(list)
    for point in cloud.points:
        key = (math.floor(point.x / voxel_size_m),
               math.floor(point.y / voxel_size_m),
               math.floor(point.z / voxel_size_m))
        buckets[key].append(point)
    averaged = []
    for members in buckets.values():
        n = len(members)
        averaged.append(Vec3(sum(p.x for p in members) / n,
                             sum(p.y for p in members) / n,
                             sum(p.z for p in members) / n))
    return PointCloud(averaged)


def remove_statistical_outliers(cloud: PointCloud, k: int = 6,
                                std_ratio: float = 2.0) -> PointCloud:
    """Drop points whose mean distance to k nearest neighbours is an outlier."""
    points = cloud.points
    if len(points) <= k:
        return PointCloud(list(points))
    mean_distances = []
    for i, point in enumerate(points):
        distances = sorted(point.distance_to(other)
                           for j, other in enumerate(points) if j != i)
        mean_distances.append(statistics.fmean(distances[:k]))
    centre = statistics.fmean(mean_distances)
    spread = statistics.pstdev(mean_distances) if len(mean_distances) > 1 else 0.0
    threshold = centre + std_ratio * spread
    kept = [p for p, d in zip(points, mean_distances) if d <= threshold]
    return PointCloud(kept)


def nearest_neighbour_distances(cloud: PointCloud) -> list[float]:
    points = cloud.points
    if len(points) < 2:
        return []
    result = []
    for i, point in enumerate(points):
        result.append(min(point.distance_to(other)
                          for j, other in enumerate(points) if j != i))
    return result


def align_centroids(source: PointCloud, target: PointCloud) -> tuple[PointCloud, Vec3]:
    offset = target.centroid() - source.centroid()
    return source.translate(offset), offset


def chamfer_distance(a: PointCloud, b: PointCloud) -> float:
    if not a.points or not b.points:
        raise ValueError("both clouds must be non-empty")
    def mean_nearest(src: PointCloud, dst: PointCloud) -> float:
        return statistics.fmean(
            min(p.distance_to(q) for q in dst.points) for p in src.points)
    return (mean_nearest(a, b) + mean_nearest(b, a)) / 2


def classify_ground(cloud: PointCloud, cell_size_m: float = 5.0,
                    height_threshold_m: float = 0.5) -> dict[str, Any]:
    """Simple grid-minimum ground classification."""
    if cell_size_m <= 0:
        raise ValueError("cell size must be positive")
    cells: dict[tuple[int, int], list[Vec3]] = defaultdict(list)
    for point in cloud.points:
        cells[(math.floor(point.x / cell_size_m),
               math.floor(point.y / cell_size_m))].append(point)
    ground: list[Vec3] = []
    non_ground: list[Vec3] = []
    for members in cells.values():
        floor_z = min(p.z for p in members)
        for point in members:
            (ground if point.z - floor_z <= height_threshold_m else non_ground).append(point)
    total = len(cloud.points) or 1
    return {"ground": PointCloud(ground), "non_ground": PointCloud(non_ground),
            "ground_fraction": round(len(ground) / total, 4)}


def export_xyz(cloud: PointCloud) -> str:
    lines = [f"{p.x:.3f} {p.y:.3f} {p.z:.3f}" for p in cloud.points]
    return "\n".join(lines) + ("\n" if lines else "")


def parse_xyz(text: str) -> PointCloud:
    points = []
    for line in text.strip().splitlines():
        parts = line.split()
        if len(parts) < 3:
            continue
        points.append(Vec3(float(parts[0]), float(parts[1]), float(parts[2])))
    return PointCloud(points)


def synthetic_terrain_cloud(width_m: float = 100, depth_m: float = 100,
                            spacing_m: float = 5.0) -> PointCloud:
    """Deterministic demo terrain: gentle hill plus a ridge."""
    points = []
    x = 0.0
    while x <= width_m:
        y = 0.0
        while y <= depth_m:
            z = 8 * math.exp(-(((x - width_m / 2) ** 2 + (y - depth_m / 2) ** 2) / 900))
            z += 2 * math.sin(x / 15) * math.cos(y / 20)
            points.append(Vec3(x, y, round(z, 3)))
            y += spacing_m
        x += spacing_m
    return PointCloud(points)
