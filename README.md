# Drone Mapping Platform

A runnable dependency-free Python platform for planning drone survey
missions, estimating photogrammetry quality, processing point clouds and
elevation models, tiling orthomosaics, validating geofences, analysing
telemetry, persisting projects, and producing reports.

Everything runs on the Python standard library only (Python 3.10+).

## Features

- **Geometry** — haversine distance, bearing, destination points, polygon
  area/perimeter/centroid, point-in-polygon, bounding boxes, local ENU
  projection and inverse projection.
- **Flight planning** — camera footprint and ground-sample distance (GSD),
  lawnmower survey grids with front/side overlap, transect spacing, photo
  counts, flight distance/time, and battery segmentation.
- **Photogrammetry** — pinhole camera model, ray triangulation, reprojection
  error statistics, overlap estimation, and survey quality scoring.
- **Image quality** — histogram statistics, exposure assessment, contrast,
  sharpness (Laplacian variance), and stitching-readiness scoring.
- **Point clouds** — voxel downsampling, statistical outlier removal,
  bounding boxes, density, centroid alignment, and height statistics.
- **Elevation (DEM)** — grid interpolation, slope/aspect, contour levels,
  cut/fill volume, and profile extraction.
- **Orthomosaic & tiles** — slippy-map XYZ tiles, quadkeys, tile coverage
  for a bounding box, blending weights, and mosaic metadata.
- **Missions** — waypoint missions with actions, validation, statistics,
  and JSON / GeoJSON / KML export.
- **Telemetry** — CSV log parsing, flight statistics, battery drain rate,
  and anomaly detection (GPS, altitude, speed, battery).
- **Geofence** — polygon and circular fences, altitude ceilings, no-fly
  zones, and whole-mission compliance checking.
- **Persistence** — SQLite-backed project/mission store.
- **Reporting** — Markdown and HTML mission reports.
- **API-like interface** — an in-process `DroneMappingAPI.dispatch()` that
  mimics REST routes, plus a full command-line interface.

## Quick start

```bash
cd project49-drone-mapping-platform
python3 -m drone_mapping demo
python3 -m drone_mapping gsd --altitude 100
python3 -m drone_mapping plan --lat 30.0 --lon 31.0 --width 400 --height 300 --altitude 80
python3 -m drone_mapping tiles --lat 30.0 --lon 31.0 --zoom 16
python3 -m unittest discover -s tests -v
```

## Python API

```python
from drone_mapping import DroneMappingAPI

api = DroneMappingAPI()
status, body = api.dispatch("POST", "/plan", {
    "lat": 30.0, "lon": 31.0, "width_m": 400, "height_m": 300,
    "altitude_m": 80, "front_overlap": 0.75, "side_overlap": 0.65,
})
print(status, body["photo_count"], body["flight_time_s"])
```

## Layout

```
drone_mapping/   source package (18 modules)
tests/           unittest suite (50+ tests)
docs/            architecture, API, CLI and photogrammetry guides
examples/        runnable example scripts
```

## Author

Ammar Abdel Fattah (عمار عبد الفتاح) — AI Engineer

## License

MIT — see `LICENSE`.


---

## 🖼️ Project Snapshot

![Drone Mapping cover](https://capsule-render.vercel.app/api?type=waving&color=0:11998e,100:38ef7d&height=160&section=header&text=Drone%20Mapping&fontSize=38&fontColor=ffffff&animation=fadeIn)

![Drone Mapping repository card](https://github-readme-stats.vercel.app/api/pin/?username=marbdalftah72-spec&repo=drone-mapping-platform&theme=tokyonight&hide_border=true)

[🌐 Portfolio](https://marbdalftah72-spec.github.io/portfolio/) · [🐙 GitHub Profile](https://github.com/marbdalftah72-spec)
