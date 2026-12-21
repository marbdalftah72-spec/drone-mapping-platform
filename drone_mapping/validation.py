"""Input validation helpers shared by CLI, API and subsystems."""
from __future__ import annotations

import math
import re
from dataclasses import dataclass, field
from typing import Any

_NAME_RE = re.compile(r"^[\w .\-']{1,120}$", re.UNICODE)


@dataclass
class ValidationResult:
    ok: bool = True
    errors: list[str] = field(default_factory=list)
    warnings: list[str] = field(default_factory=list)

    def add_error(self, message: str) -> "ValidationResult":
        self.ok = False
        self.errors.append(message)
        return self

    def add_warning(self, message: str) -> "ValidationResult":
        self.warnings.append(message)
        return self

    def merge(self, other: "ValidationResult") -> "ValidationResult":
        self.errors.extend(other.errors)
        self.warnings.extend(other.warnings)
        self.ok = self.ok and other.ok
        return self

    def raise_if_invalid(self) -> None:
        if not self.ok:
            raise ValueError("; ".join(self.errors))

    def to_dict(self) -> dict[str, Any]:
        return {"ok": self.ok, "errors": self.errors, "warnings": self.warnings}


def is_finite_number(value: Any) -> bool:
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


def require_number(payload: dict, key: str, result: ValidationResult,
                   minimum: float | None = None, maximum: float | None = None) -> float | None:
    if key not in payload or payload[key] is None:
        result.add_error(f"missing required field: {key}")
        return None
    value = payload[key]
    if not is_finite_number(value):
        result.add_error(f"field {key} must be a finite number")
        return None
    value = float(value)
    if minimum is not None and value < minimum:
        result.add_error(f"field {key} must be >= {minimum}")
    if maximum is not None and value > maximum:
        result.add_error(f"field {key} must be <= {maximum}")
    return value


def validate_lat_lon(lat: Any, lon: Any, result: ValidationResult | None = None) -> ValidationResult:
    result = result or ValidationResult()
    if not is_finite_number(lat) or not -90 <= float(lat) <= 90:
        result.add_error("lat must be a number in [-90, 90]")
    if not is_finite_number(lon) or not -180 <= float(lon) <= 180:
        result.add_error("lon must be a number in [-180, 180]")
    return result


def validate_overlap(value: Any, name: str = "overlap") -> ValidationResult:
    result = ValidationResult()
    if not is_finite_number(value) or not 0.0 <= float(value) < 0.95:
        result.add_error(f"{name} must be in [0, 0.95)")
    elif float(value) < 0.5:
        result.add_warning(f"{name} below 50% risks stitching gaps")
    return result


def validate_altitude(alt_m: Any, ceiling_m: float = 120.0) -> ValidationResult:
    result = ValidationResult()
    if not is_finite_number(alt_m) or float(alt_m) <= 0:
        result.add_error("altitude must be a positive number")
    elif float(alt_m) > ceiling_m:
        result.add_warning(f"altitude {alt_m} m exceeds typical {ceiling_m} m ceiling")
    elif float(alt_m) < 10:
        result.add_warning("very low altitude: obstacle and motion-blur risk")
    return result


def validate_name(name: Any) -> ValidationResult:
    result = ValidationResult()
    if not isinstance(name, str) or not name.strip():
        result.add_error("name must be a non-empty string")
    elif not _NAME_RE.match(name.strip()):
        result.add_error("name contains unsupported characters or is too long")
    return result


def validate_polygon(points: Any) -> ValidationResult:
    result = ValidationResult()
    if not isinstance(points, (list, tuple)) or len(points) < 3:
        result.add_error("polygon needs at least 3 points")
        return result
    for i, point in enumerate(points):
        if isinstance(point, dict):
            validate_lat_lon(point.get("lat"), point.get("lon"), result)
        elif isinstance(point, (list, tuple)) and len(point) >= 2:
            validate_lat_lon(point[0], point[1], result)
        else:
            result.add_error(f"polygon point {i} is malformed")
    return result


def validate_plan_payload(payload: Any) -> ValidationResult:
    result = ValidationResult()
    if not isinstance(payload, dict):
        return result.add_error("payload must be an object")
    lat = require_number(payload, "lat", result, -90, 90)
    lon = require_number(payload, "lon", result, -180, 180)
    require_number(payload, "width_m", result, 1, 100_000)
    require_number(payload, "height_m", result, 1, 100_000)
    if "altitude_m" in payload:
        result.merge(validate_altitude(payload["altitude_m"]))
    for key in ("front_overlap", "side_overlap"):
        if key in payload:
            result.merge(validate_overlap(payload[key], key))
    if lat is not None and abs(lat) > 85:
        result.add_warning("near-polar latitude: projection distortion is severe")
    return result


def validate_waypoint_payload(payload: Any) -> ValidationResult:
    result = ValidationResult()
    if not isinstance(payload, dict):
        return result.add_error("waypoint must be an object")
    require_number(payload, "lat", result, -90, 90)
    require_number(payload, "lon", result, -180, 180)
    require_number(payload, "alt_m", result, 0, 10_000)
    if "speed_mps" in payload:
        require_number(payload, "speed_mps", result, 0.1, 40)
    return result


def clamp(value: float, minimum: float, maximum: float) -> float:
    return max(minimum, min(maximum, value))


def sanitize_filename(name: str, fallback: str = "export") -> str:
    cleaned = re.sub(r"[^A-Za-z0-9._-]+", "_", name.strip()).strip("._")
    return cleaned[:100] or fallback
