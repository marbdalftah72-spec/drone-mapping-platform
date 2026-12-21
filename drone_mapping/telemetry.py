"""Flight telemetry: parsing, statistics, anomaly detection."""
from __future__ import annotations

import csv
import io
import math
import statistics
from dataclasses import dataclass, field
from typing import Any

from .geometry import haversine_m, path_length_m, simplify_path
from .models import LatLon


@dataclass
class TelemetrySample:
    timestamp_s: float
    lat: float
    lon: float
    alt_m: float
    speed_mps: float = 0.0
    heading_deg: float = 0.0
    battery_percent: float = 100.0
    gps_satellites: int = 0
    signal_percent: float = 100.0

    @property
    def position(self) -> LatLon:
        return LatLon(self.lat, self.lon)

    def to_dict(self) -> dict[str, Any]:
        return {"timestamp_s": self.timestamp_s, "lat": self.lat, "lon": self.lon,
                "alt_m": self.alt_m, "speed_mps": self.speed_mps,
                "heading_deg": self.heading_deg,
                "battery_percent": self.battery_percent,
                "gps_satellites": self.gps_satellites,
                "signal_percent": self.signal_percent}


@dataclass
class TelemetryLog:
    samples: list[TelemetrySample] = field(default_factory=list)
    source: str = ""

    def __len__(self) -> int:
        return len(self.samples)

    @property
    def duration_s(self) -> float:
        if len(self.samples) < 2:
            return 0.0
        return self.samples[-1].timestamp_s - self.samples[0].timestamp_s

    @property
    def track(self) -> list[LatLon]:
        return [s.position for s in self.samples]

    @property
    def distance_m(self) -> float:
        return path_length_m(self.track)

    def statistics(self) -> dict[str, Any]:
        if not self.samples:
            return {"samples": 0}
        alts = [s.alt_m for s in self.samples]
        speeds = [s.speed_mps for s in self.samples]
        batteries = [s.battery_percent for s in self.samples]
        sats = [s.gps_satellites for s in self.samples]
        duration = self.duration_s
        drain = (batteries[0] - batteries[-1]) / (duration / 60) if duration > 0 else 0.0
        return {
            "samples": len(self.samples),
            "duration_s": round(duration, 2),
            "distance_m": round(self.distance_m, 1),
            "max_altitude_m": max(alts), "mean_altitude_m": round(statistics.fmean(alts), 2),
            "max_speed_mps": max(speeds), "mean_speed_mps": round(statistics.fmean(speeds), 2),
            "battery_start_percent": batteries[0],
            "battery_end_percent": batteries[-1],
            "battery_drain_percent_per_min": round(drain, 3),
            "min_gps_satellites": min(sats),
            "mean_gps_satellites": round(statistics.fmean(sats), 1),
        }

    def anomalies(self, ceiling_m: float = 120.0, max_speed_mps: float = 20.0,
                  min_satellites: int = 8, low_battery: float = 20.0) -> list[dict[str, Any]]:
        found: list[dict[str, Any]] = []
        for i, sample in enumerate(self.samples):
            if sample.alt_m > ceiling_m:
                found.append({"index": i, "type": "altitude_ceiling",
                              "timestamp_s": sample.timestamp_s, "value": sample.alt_m})
            if sample.speed_mps > max_speed_mps:
                found.append({"index": i, "type": "overspeed",
                              "timestamp_s": sample.timestamp_s, "value": sample.speed_mps})
            if 0 < sample.gps_satellites < min_satellites:
                found.append({"index": i, "type": "weak_gps",
                              "timestamp_s": sample.timestamp_s, "value": sample.gps_satellites})
            if sample.battery_percent < low_battery:
                found.append({"index": i, "type": "low_battery",
                              "timestamp_s": sample.timestamp_s, "value": sample.battery_percent})
            if i > 0:
                previous = self.samples[i - 1]
                dt = sample.timestamp_s - previous.timestamp_s
                jump = haversine_m(previous.position, sample.position)
                if dt > 0 and jump / dt > 40:
                    found.append({"index": i, "type": "position_jump",
                                  "timestamp_s": sample.timestamp_s,
                                  "value": round(jump / dt, 1)})
                if sample.battery_percent > previous.battery_percent + 1:
                    found.append({"index": i, "type": "battery_increase",
                                  "timestamp_s": sample.timestamp_s,
                                  "value": sample.battery_percent})
        return found

    def simplified_track(self, tolerance_m: float = 5.0) -> list[LatLon]:
        return simplify_path(self.track, tolerance_m)

    def resample(self, interval_s: float) -> "TelemetryLog":
        """Nearest-sample resampling to a regular time grid."""
        if interval_s <= 0:
            raise ValueError("interval must be positive")
        if not self.samples:
            return TelemetryLog([], self.source)
        out: list[TelemetrySample] = []
        start, end = self.samples[0].timestamp_s, self.samples[-1].timestamp_s
        t = start
        cursor = 0
        while t <= end + 1e-9:
            while (cursor + 1 < len(self.samples)
                   and abs(self.samples[cursor + 1].timestamp_s - t)
                   <= abs(self.samples[cursor].timestamp_s - t)):
                cursor += 1
            sample = self.samples[cursor]
            out.append(TelemetrySample(t, sample.lat, sample.lon, sample.alt_m,
                                       sample.speed_mps, sample.heading_deg,
                                       sample.battery_percent, sample.gps_satellites,
                                       sample.signal_percent))
            t += interval_s
        return TelemetryLog(out, self.source)

    def to_csv(self) -> str:
        buffer = io.StringIO()
        writer = csv.writer(buffer)
        writer.writerow(["timestamp_s", "lat", "lon", "alt_m", "speed_mps",
                         "heading_deg", "battery_percent", "gps_satellites",
                         "signal_percent"])
        for s in self.samples:
            writer.writerow([s.timestamp_s, s.lat, s.lon, s.alt_m, s.speed_mps,
                             s.heading_deg, s.battery_percent, s.gps_satellites,
                             s.signal_percent])
        return buffer.getvalue()


_ALIASES = {
    "timestamp_s": ("timestamp_s", "time", "timestamp", "t"),
    "lat": ("lat", "latitude"),
    "lon": ("lon", "lng", "longitude"),
    "alt_m": ("alt_m", "altitude", "alt", "height"),
    "speed_mps": ("speed_mps", "speed", "velocity"),
    "heading_deg": ("heading_deg", "heading", "yaw"),
    "battery_percent": ("battery_percent", "battery", "battery_pct"),
    "gps_satellites": ("gps_satellites", "satellites", "sats", "gps"),
    "signal_percent": ("signal_percent", "signal"),
}


def parse_telemetry_csv(text: str, source: str = "csv") -> TelemetryLog:
    reader = csv.DictReader(io.StringIO(text.strip()))
    if reader.fieldnames is None:
        raise ValueError("telemetry CSV has no header row")
    header_map: dict[str, str] = {}
    lowered = {name.strip().lower(): name for name in reader.fieldnames}
    for canonical, aliases in _ALIASES.items():
        for alias in aliases:
            if alias in lowered:
                header_map[canonical] = lowered[alias]
                break
    for required in ("lat", "lon"):
        if required not in header_map:
            raise ValueError(f"telemetry CSV missing {required} column")

    def get(row: dict, key: str, default: float) -> float:
        column = header_map.get(key)
        if column is None or row.get(column) in (None, ""):
            return default
        return float(row[column])

    samples = []
    for i, row in enumerate(reader):
        samples.append(TelemetrySample(
            timestamp_s=get(row, "timestamp_s", float(i)),
            lat=get(row, "lat", 0.0), lon=get(row, "lon", 0.0),
            alt_m=get(row, "alt_m", 0.0), speed_mps=get(row, "speed_mps", 0.0),
            heading_deg=get(row, "heading_deg", 0.0),
            battery_percent=get(row, "battery_percent", 100.0),
            gps_satellites=int(get(row, "gps_satellites", 0)),
            signal_percent=get(row, "signal_percent", 100.0)))
    samples.sort(key=lambda s: s.timestamp_s)
    return TelemetryLog(samples, source)


def synthetic_telemetry(center: LatLon, samples: int = 60,
                        altitude_m: float = 80.0) -> TelemetryLog:
    """Deterministic circular demo flight."""
    from .geometry import destination
    log_samples = []
    for i in range(samples):
        fraction = i / max(1, samples - 1)
        point = destination(center, fraction * 360, 150)
        log_samples.append(TelemetrySample(
            timestamp_s=i * 2.0, lat=point.lat, lon=point.lon,
            alt_m=altitude_m + 5 * math.sin(fraction * math.pi),
            speed_mps=8.0, heading_deg=(fraction * 360 + 90) % 360,
            battery_percent=100 - 35 * fraction,
            gps_satellites=14, signal_percent=95))
    return TelemetryLog(log_samples, "synthetic")
