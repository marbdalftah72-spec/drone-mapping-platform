"""Core domain models for the Drone Mapping Platform."""
from __future__ import annotations

import math
import uuid
from dataclasses import dataclass, field, asdict
from datetime import datetime, timezone
from enum import Enum
from typing import Any


def _now() -> str:
    return datetime.now(timezone.utc).isoformat()


def _uid(prefix: str) -> str:
    return f"{prefix}_{uuid.uuid4().hex[:12]}"


class MissionStatus(str, Enum):
    DRAFT = "draft"
    PLANNED = "planned"
    READY = "ready"
    FLYING = "flying"
    COMPLETED = "completed"
    FAILED = "failed"
    ARCHIVED = "archived"


class WaypointAction(str, Enum):
    NONE = "none"
    TAKE_PHOTO = "take_photo"
    START_VIDEO = "start_video"
    STOP_VIDEO = "stop_video"
    HOVER = "hover"
    ROTATE = "rotate"
    LAND = "land"
    RETURN_HOME = "return_home"


class SensorType(str, Enum):
    RGB = "rgb"
    MULTISPECTRAL = "multispectral"
    THERMAL = "thermal"
    LIDAR = "lidar"


@dataclass(frozen=True)
class LatLon:
    lat: float
    lon: float

    def __post_init__(self) -> None:
        if not -90.0 <= self.lat <= 90.0:
            raise ValueError(f"latitude out of range: {self.lat}")
        if not -180.0 <= self.lon <= 180.0:
            raise ValueError(f"longitude out of range: {self.lon}")
        if math.isnan(self.lat) or math.isnan(self.lon):
            raise ValueError("coordinates must not be NaN")

    def to_dict(self) -> dict[str, float]:
        return {"lat": self.lat, "lon": self.lon}

    @classmethod
    def from_dict(cls, data: dict[str, Any]) -> "LatLon":
        return cls(lat=float(data["lat"]), lon=float(data["lon"]))


@dataclass(frozen=True)
class GeoPoint:
    lat: float
    lon: float
    alt_m: float = 0.0

    def __post_init__(self) -> None:
        LatLon(self.lat, self.lon)
        if math.isnan(self.alt_m):
            raise ValueError("altitude must not be NaN")

    @property
    def latlon(self) -> LatLon:
        return LatLon(self.lat, self.lon)

    def to_dict(self) -> dict[str, float]:
        return {"lat": self.lat, "lon": self.lon, "alt_m": self.alt_m}


@dataclass
class Camera:
    name: str = "Generic 20MP"
    sensor_width_mm: float = 13.2
    sensor_height_mm: float = 8.8
    image_width_px: int = 5472
    image_height_px: int = 3648
    focal_length_mm: float = 8.8
    sensor_type: SensorType = SensorType.RGB

    def __post_init__(self) -> None:
        for name in ("sensor_width_mm", "sensor_height_mm", "focal_length_mm"):
            if getattr(self, name) <= 0:
                raise ValueError(f"{name} must be positive")
        if self.image_width_px <= 0 or self.image_height_px <= 0:
            raise ValueError("image dimensions must be positive")

    @property
    def megapixels(self) -> float:
        return self.image_width_px * self.image_height_px / 1_000_000.0

    @property
    def pixel_pitch_mm(self) -> float:
        return self.sensor_width_mm / self.image_width_px

    @property
    def fov_horizontal_deg(self) -> float:
        return math.degrees(2 * math.atan(self.sensor_width_mm / (2 * self.focal_length_mm)))

    @property
    def fov_vertical_deg(self) -> float:
        return math.degrees(2 * math.atan(self.sensor_height_mm / (2 * self.focal_length_mm)))

    def footprint_m(self, altitude_m: float) -> tuple[float, float]:
        """Ground footprint (width, height) in metres at altitude AGL."""
        if altitude_m <= 0:
            raise ValueError("altitude must be positive")
        width = altitude_m * self.sensor_width_mm / self.focal_length_mm
        height = altitude_m * self.sensor_height_mm / self.focal_length_mm
        return width, height

    def gsd_cm_per_px(self, altitude_m: float) -> float:
        if altitude_m <= 0:
            raise ValueError("altitude must be positive")
        return altitude_m * 100.0 * self.pixel_pitch_mm / self.focal_length_mm

    def altitude_for_gsd(self, gsd_cm_per_px: float) -> float:
        if gsd_cm_per_px <= 0:
            raise ValueError("gsd must be positive")
        return gsd_cm_per_px * self.focal_length_mm / (100.0 * self.pixel_pitch_mm)

    def to_dict(self) -> dict[str, Any]:
        data = asdict(self)
        data["sensor_type"] = self.sensor_type.value
        data["megapixels"] = round(self.megapixels, 2)
        data["fov_horizontal_deg"] = round(self.fov_horizontal_deg, 2)
        data["fov_vertical_deg"] = round(self.fov_vertical_deg, 2)
        return data


CAMERA_PRESETS: dict[str, Camera] = {
    "generic20": Camera(),
    "phantom4pro": Camera("Phantom 4 Pro", 13.2, 8.8, 5472, 3648, 8.8),
    "mavic3": Camera("Mavic 3", 17.3, 13.0, 5280, 3956, 12.3),
    "mini": Camera("Mini 12MP", 9.6, 7.2, 4000, 3000, 6.7),
    "multispectral": Camera("Multispectral 5-band", 4.8, 3.6, 1600, 1300, 5.5,
                            SensorType.MULTISPECTRAL),
    "thermal": Camera("Thermal 640", 10.9, 8.7, 640, 512, 13.0, SensorType.THERMAL),
}


def get_camera_preset(name: str) -> Camera:
    key = name.strip().lower().replace(" ", "").replace("-", "")
    if key not in CAMERA_PRESETS:
        raise KeyError(f"unknown camera preset {name!r}; choices: {sorted(CAMERA_PRESETS)}")
    preset = CAMERA_PRESETS[key]
    return Camera(**{**asdict(preset), "sensor_type": preset.sensor_type})


@dataclass
class Waypoint:
    lat: float
    lon: float
    alt_m: float
    speed_mps: float = 8.0
    action: WaypointAction = WaypointAction.TAKE_PHOTO
    heading_deg: float | None = None
    hover_s: float = 0.0
    index: int = 0

    def __post_init__(self) -> None:
        LatLon(self.lat, self.lon)
        if self.speed_mps <= 0:
            raise ValueError("speed must be positive")
        if self.hover_s < 0:
            raise ValueError("hover must be >= 0")
        if self.heading_deg is not None:
            self.heading_deg %= 360.0

    @property
    def point(self) -> GeoPoint:
        return GeoPoint(self.lat, self.lon, self.alt_m)

    def to_dict(self) -> dict[str, Any]:
        return {"index": self.index, "lat": self.lat, "lon": self.lon,
                "alt_m": self.alt_m, "speed_mps": self.speed_mps,
                "action": self.action.value, "heading_deg": self.heading_deg,
                "hover_s": self.hover_s}

    @classmethod
    def from_dict(cls, data: dict[str, Any]) -> "Waypoint":
        return cls(lat=float(data["lat"]), lon=float(data["lon"]),
                   alt_m=float(data["alt_m"]),
                   speed_mps=float(data.get("speed_mps", 8.0)),
                   action=WaypointAction(data.get("action", "take_photo")),
                   heading_deg=data.get("heading_deg"),
                   hover_s=float(data.get("hover_s", 0.0)),
                   index=int(data.get("index", 0)))


@dataclass
class Project:
    name: str
    description: str = ""
    id: str = field(default_factory=lambda: _uid("prj"))
    created_at: str = field(default_factory=_now)
    updated_at: str = field(default_factory=_now)
    tags: list[str] = field(default_factory=list)

    def __post_init__(self) -> None:
        if not self.name.strip():
            raise ValueError("project name must not be empty")

    def touch(self) -> None:
        self.updated_at = _now()

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


@dataclass
class BoundingBox:
    min_lat: float
    min_lon: float
    max_lat: float
    max_lon: float

    def __post_init__(self) -> None:
        LatLon(self.min_lat, self.min_lon)
        LatLon(self.max_lat, self.max_lon)
        if self.min_lat > self.max_lat or self.min_lon > self.max_lon:
            raise ValueError("bounding box min must not exceed max")

    @property
    def center(self) -> LatLon:
        return LatLon((self.min_lat + self.max_lat) / 2,
                      (self.min_lon + self.max_lon) / 2)

    @property
    def width_deg(self) -> float:
        return self.max_lon - self.min_lon

    @property
    def height_deg(self) -> float:
        return self.max_lat - self.min_lat

    def contains(self, point: LatLon) -> bool:
        return (self.min_lat <= point.lat <= self.max_lat
                and self.min_lon <= point.lon <= self.max_lon)

    def expand(self, fraction: float) -> "BoundingBox":
        dlat = self.height_deg * fraction
        dlon = self.width_deg * fraction
        return BoundingBox(max(-90, self.min_lat - dlat), max(-180, self.min_lon - dlon),
                           min(90, self.max_lat + dlat), min(180, self.max_lon + dlon))

    def corners(self) -> list[LatLon]:
        return [LatLon(self.min_lat, self.min_lon), LatLon(self.min_lat, self.max_lon),
                LatLon(self.max_lat, self.max_lon), LatLon(self.max_lat, self.min_lon)]

    def to_dict(self) -> dict[str, float]:
        return asdict(self)

    @classmethod
    def from_points(cls, points: list[LatLon]) -> "BoundingBox":
        if not points:
            raise ValueError("cannot build bounding box from no points")
        return cls(min(p.lat for p in points), min(p.lon for p in points),
                   max(p.lat for p in points), max(p.lon for p in points))
