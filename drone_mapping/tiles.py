"""Web-map tile mathematics (slippy map / XYZ / quadkey / TMS)."""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any

from .models import BoundingBox, LatLon

MAX_LATITUDE = 85.05112878


@dataclass(frozen=True)
class Tile:
    x: int
    y: int
    z: int

    def __post_init__(self) -> None:
        if not 0 <= self.z <= 24:
            raise ValueError("zoom must be in [0, 24]")
        limit = 2 ** self.z
        if not (0 <= self.x < limit and 0 <= self.y < limit):
            raise ValueError("tile coordinates out of range for zoom")

    @property
    def quadkey(self) -> str:
        digits = []
        for i in range(self.z, 0, -1):
            digit = 0
            mask = 1 << (i - 1)
            if self.x & mask:
                digit += 1
            if self.y & mask:
                digit += 2
            digits.append(str(digit))
        return "".join(digits)

    @property
    def tms_y(self) -> int:
        return (2 ** self.z - 1) - self.y

    def bounds(self) -> BoundingBox:
        n = 2 ** self.z
        lon_min = self.x / n * 360 - 180
        lon_max = (self.x + 1) / n * 360 - 180
        lat_max = _tile_y_to_lat(self.y, self.z)
        lat_min = _tile_y_to_lat(self.y + 1, self.z)
        return BoundingBox(lat_min, lon_min, lat_max, lon_max)

    def center(self) -> LatLon:
        return self.bounds().center

    def parent(self) -> "Tile":
        if self.z == 0:
            raise ValueError("zoom 0 tile has no parent")
        return Tile(self.x // 2, self.y // 2, self.z - 1)

    def children(self) -> list["Tile"]:
        return [Tile(2 * self.x + dx, 2 * self.y + dy, self.z + 1)
                for dy in (0, 1) for dx in (0, 1)]

    def neighbours(self) -> dict[str, "Tile"]:
        limit = 2 ** self.z
        result = {}
        for name, dx, dy in [("north", 0, -1), ("south", 0, 1),
                             ("west", -1, 0), ("east", 1, 0)]:
            nx, ny = (self.x + dx) % limit, self.y + dy
            if 0 <= ny < limit:
                result[name] = Tile(nx, ny, self.z)
        return result

    def url(self, template: str = "https://tile.openstreetmap.org/{z}/{x}/{y}.png") -> str:
        return template.format(z=self.z, x=self.x, y=self.y)

    def to_dict(self) -> dict[str, Any]:
        bounds = self.bounds()
        return {"x": self.x, "y": self.y, "z": self.z, "quadkey": self.quadkey,
                "bounds": bounds.to_dict(), "center": self.center().to_dict()}


def _tile_y_to_lat(y: int, z: int) -> float:
    n = 2 ** z
    return math.degrees(math.atan(math.sinh(math.pi * (1 - 2 * y / n))))


def latlon_to_tile(point: LatLon, zoom: int) -> Tile:
    if not 0 <= zoom <= 24:
        raise ValueError("zoom must be in [0, 24]")
    lat = max(-MAX_LATITUDE, min(MAX_LATITUDE, point.lat))
    n = 2 ** zoom
    x = int((point.lon + 180) / 360 * n)
    lat_rad = math.radians(lat)
    y = int((1 - math.asinh(math.tan(lat_rad)) / math.pi) / 2 * n)
    return Tile(max(0, min(n - 1, x)), max(0, min(n - 1, y)), zoom)


def tile_from_quadkey(quadkey: str) -> Tile:
    if any(ch not in "0123" for ch in quadkey):
        raise ValueError("quadkey digits must be 0-3")
    x = y = 0
    zoom = len(quadkey)
    for i, ch in enumerate(quadkey):
        mask = 1 << (zoom - i - 1)
        digit = int(ch)
        if digit & 1:
            x |= mask
        if digit & 2:
            y |= mask
    return Tile(x, y, zoom)


def tiles_for_bbox(bbox: BoundingBox, zoom: int, max_tiles: int = 100_000) -> list[Tile]:
    north_west = latlon_to_tile(LatLon(bbox.max_lat, bbox.min_lon), zoom)
    south_east = latlon_to_tile(LatLon(bbox.min_lat, bbox.max_lon), zoom)
    count = (south_east.x - north_west.x + 1) * (south_east.y - north_west.y + 1)
    if count > max_tiles:
        raise ValueError(f"bbox needs {count} tiles at z{zoom}, limit {max_tiles}")
    return [Tile(x, y, zoom)
            for y in range(north_west.y, south_east.y + 1)
            for x in range(north_west.x, south_east.x + 1)]


def ground_resolution_m_per_px(latitude: float, zoom: int, tile_size: int = 256) -> float:
    return (math.cos(math.radians(latitude)) * 2 * math.pi * 6_378_137
            / (tile_size * 2 ** zoom))


def zoom_for_gsd(latitude: float, gsd_m_per_px: float, tile_size: int = 256) -> int:
    if gsd_m_per_px <= 0:
        raise ValueError("gsd must be positive")
    for zoom in range(0, 25):
        if ground_resolution_m_per_px(latitude, zoom, tile_size) <= gsd_m_per_px:
            return zoom
    return 24


def estimate_tile_pyramid(bbox: BoundingBox, min_zoom: int, max_zoom: int) -> dict[str, Any]:
    if min_zoom > max_zoom:
        raise ValueError("min_zoom must not exceed max_zoom")
    per_zoom = {}
    total = 0
    for zoom in range(min_zoom, max_zoom + 1):
        count = len(tiles_for_bbox(bbox, zoom))
        per_zoom[str(zoom)] = count
        total += count
    return {"per_zoom": per_zoom, "total_tiles": total,
            "estimated_size_mb": round(total * 0.025, 2)}  # ~25 KB per tile
