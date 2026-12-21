"""Digital elevation models: interpolation, slope, volume, profiles."""
from __future__ import annotations

import math
import statistics
from dataclasses import dataclass
from typing import Any

from .point_cloud import PointCloud


@dataclass
class ElevationGrid:
    """Regular DEM. grid[row][col], row 0 is the southern edge."""
    grid: list[list[float]]
    cell_size_m: float = 1.0
    origin_x: float = 0.0
    origin_y: float = 0.0

    def __post_init__(self) -> None:
        if not self.grid or not self.grid[0]:
            raise ValueError("grid must be non-empty")
        width = len(self.grid[0])
        if any(len(row) != width for row in self.grid):
            raise ValueError("grid rows must have equal length")
        if self.cell_size_m <= 0:
            raise ValueError("cell size must be positive")

    @property
    def rows(self) -> int:
        return len(self.grid)

    @property
    def cols(self) -> int:
        return len(self.grid[0])

    @property
    def width_m(self) -> float:
        return (self.cols - 1) * self.cell_size_m

    @property
    def height_m(self) -> float:
        return (self.rows - 1) * self.cell_size_m

    def value_at(self, row: int, col: int) -> float:
        return self.grid[row][col]

    def sample(self, x: float, y: float) -> float:
        """Bilinear interpolation at local coordinates (metres)."""
        fx = (x - self.origin_x) / self.cell_size_m
        fy = (y - self.origin_y) / self.cell_size_m
        fx = max(0.0, min(self.cols - 1.0, fx))
        fy = max(0.0, min(self.rows - 1.0, fy))
        x0, y0 = int(math.floor(fx)), int(math.floor(fy))
        x1, y1 = min(self.cols - 1, x0 + 1), min(self.rows - 1, y0 + 1)
        tx, ty = fx - x0, fy - y0
        top = self.grid[y0][x0] * (1 - tx) + self.grid[y0][x1] * tx
        bottom = self.grid[y1][x0] * (1 - tx) + self.grid[y1][x1] * tx
        return top * (1 - ty) + bottom * ty

    def statistics(self) -> dict[str, Any]:
        values = [v for row in self.grid for v in row]
        return {"rows": self.rows, "cols": self.cols,
                "cell_size_m": self.cell_size_m,
                "min_m": min(values), "max_m": max(values),
                "mean_m": round(statistics.fmean(values), 4),
                "median_m": statistics.median(values),
                "relief_m": round(max(values) - min(values), 4),
                "stdev_m": round(statistics.pstdev(values), 4) if len(values) > 1 else 0.0}

    def slope_aspect(self, row: int, col: int) -> dict[str, float]:
        """Slope (degrees) and aspect (compass degrees) via central differences."""
        r0, r1 = max(0, row - 1), min(self.rows - 1, row + 1)
        c0, c1 = max(0, col - 1), min(self.cols - 1, col + 1)
        dz_dx = (self.grid[row][c1] - self.grid[row][c0]) / ((c1 - c0) * self.cell_size_m)
        dz_dy = (self.grid[r1][col] - self.grid[r0][col]) / ((r1 - r0) * self.cell_size_m)
        slope = math.degrees(math.atan(math.hypot(dz_dx, dz_dy)))
        aspect = (math.degrees(math.atan2(-dz_dy, dz_dx)) + 360) % 360
        return {"slope_deg": round(slope, 3), "aspect_deg": round(aspect, 3),
                "dz_dx": round(dz_dx, 5), "dz_dy": round(dz_dy, 5)}

    def mean_slope_deg(self) -> float:
        slopes = [self.slope_aspect(r, c)["slope_deg"]
                  for r in range(self.rows) for c in range(self.cols)]
        return round(statistics.fmean(slopes), 3)

    def contour_levels(self, interval_m: float) -> list[float]:
        if interval_m <= 0:
            raise ValueError("interval must be positive")
        stats = self.statistics()
        start = math.ceil(stats["min_m"] / interval_m) * interval_m
        levels = []
        level = start
        while level <= stats["max_m"]:
            levels.append(round(level, 6))
            level += interval_m
        return levels

    def volume_above(self, base_level_m: float) -> float:
        """Cut volume above a datum, using cell area per sample."""
        cell_area = self.cell_size_m ** 2
        return sum(max(0.0, v - base_level_m) for row in self.grid for v in row) * cell_area

    def volume_below(self, base_level_m: float) -> float:
        cell_area = self.cell_size_m ** 2
        return sum(max(0.0, base_level_m - v) for row in self.grid for v in row) * cell_area

    def cut_fill(self, design_level_m: float) -> dict[str, float]:
        cut = self.volume_above(design_level_m)
        fill = self.volume_below(design_level_m)
        return {"design_level_m": design_level_m, "cut_m3": round(cut, 2),
                "fill_m3": round(fill, 2), "net_m3": round(cut - fill, 2)}

    def profile(self, start: tuple[float, float], end: tuple[float, float],
                samples: int = 50) -> list[dict[str, float]]:
        if samples < 2:
            raise ValueError("samples must be >= 2")
        distance = math.hypot(end[0] - start[0], end[1] - start[1])
        out = []
        for i in range(samples):
            fraction = i / (samples - 1)
            x = start[0] + (end[0] - start[0]) * fraction
            y = start[1] + (end[1] - start[1]) * fraction
            out.append({"distance_m": round(distance * fraction, 3),
                        "x": round(x, 3), "y": round(y, 3),
                        "elevation_m": round(self.sample(x, y), 4)})
        return out

    def hillshade(self, azimuth_deg: float = 315.0, altitude_deg: float = 45.0) -> list[list[float]]:
        azimuth = math.radians(360 - azimuth_deg + 90)
        altitude = math.radians(altitude_deg)
        result: list[list[float]] = []
        for r in range(self.rows):
            row = []
            for c in range(self.cols):
                info = self.slope_aspect(r, c)
                slope = math.radians(info["slope_deg"])
                aspect = math.radians(info["aspect_deg"])
                shade = (math.sin(altitude) * math.cos(slope)
                         + math.cos(altitude) * math.sin(slope)
                         * math.cos(azimuth - aspect))
                row.append(round(max(0.0, min(1.0, shade)), 4))
            result.append(row)
        return result

    def to_ascii_grid(self) -> str:
        header = [f"ncols {self.cols}", f"nrows {self.rows}",
                  f"xllcorner {self.origin_x}", f"yllcorner {self.origin_y}",
                  f"cellsize {self.cell_size_m}", "NODATA_value -9999"]
        body = [" ".join(f"{v:.3f}" for v in row) for row in reversed(self.grid)]
        return "\n".join(header + body) + "\n"


def grid_from_point_cloud(cloud: PointCloud, cell_size_m: float = 5.0,
                          reducer: str = "mean") -> ElevationGrid:
    if not cloud.points:
        raise ValueError("empty point cloud")
    if reducer not in {"mean", "min", "max"}:
        raise ValueError("reducer must be mean/min/max")
    bounds = cloud.bounds()
    cols = max(1, int((bounds["max_x"] - bounds["min_x"]) / cell_size_m) + 1)
    rows = max(1, int((bounds["max_y"] - bounds["min_y"]) / cell_size_m) + 1)
    buckets: dict[tuple[int, int], list[float]] = {}
    for point in cloud.points:
        col = min(cols - 1, int((point.x - bounds["min_x"]) / cell_size_m))
        row = min(rows - 1, int((point.y - bounds["min_y"]) / cell_size_m))
        buckets.setdefault((row, col), []).append(point.z)
    fallback = statistics.fmean([p.z for p in cloud.points])
    grid = []
    for r in range(rows):
        row_values = []
        for c in range(cols):
            values = buckets.get((r, c))
            if not values:
                row_values.append(fallback)
            elif reducer == "mean":
                row_values.append(statistics.fmean(values))
            elif reducer == "min":
                row_values.append(min(values))
            else:
                row_values.append(max(values))
        grid.append(row_values)
    return ElevationGrid(grid, cell_size_m, bounds["min_x"], bounds["min_y"])


def synthetic_dem(rows: int = 21, cols: int = 21, cell_size_m: float = 5.0) -> ElevationGrid:
    grid = []
    for r in range(rows):
        row = []
        for c in range(cols):
            x, y = c * cell_size_m, r * cell_size_m
            z = 10 * math.exp(-(((x - 50) ** 2 + (y - 50) ** 2) / 800)) + 0.02 * x
            row.append(round(z, 4))
        grid.append(row)
    return ElevationGrid(grid, cell_size_m)
