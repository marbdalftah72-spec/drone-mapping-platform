# Architecture

The platform is a single dependency-free Python package, `drone_mapping`,
organised as layered subsystems. Lower layers know nothing about upper ones.

## Layers

1. **Foundations** — `models` (LatLon, Camera, Waypoint, Project, BoundingBox),
   `geometry` (haversine, bearing, ENU projection, polygons), `validation`.
2. **Planning** — `flight_planner` (survey grids, overlap, batteries),
   `mission` (waypoint missions, orbit/corridor builders), `geofence`.
3. **Processing** — `photogrammetry` (pinhole camera, triangulation),
   `image_processing` (exposure, sharpness, NDVI), `point_cloud`,
   `elevation` (DEM), `orthomosaic`, `tiles`.
4. **Data** — `telemetry` (CSV parsing, anomalies), `exporters`
   (GeoJSON/KML/CSV/GPX/QGC plan), `storage` (SQLite), `reporting`.
5. **Interfaces** — `api` (REST-style dispatch), `cli` (argparse).

## Design decisions

- **Standard library only.** No numpy/GDAL; all maths is explicit pure
  Python so the project runs anywhere Python 3.10+ runs.
- **Local ENU tangent plane** for metric work near a survey centre; WGS-84
  lat/lon at the boundaries. Accurate for typical drone survey extents.
- **Dataclasses everywhere**, each with `to_dict()` for JSON serialisation.
- **Validation returns results, not just exceptions** (`ValidationResult`
  with errors + warnings), so UIs can show soft warnings such as low overlap.
- **API without a server**: `DroneMappingAPI.dispatch(method, path, payload)`
  returns `(status, body)` tuples mirroring REST, easy to wrap in any web
  framework later.

## Data flow

```
area + camera + altitude
  -> flight_planner.plan_survey      (transects, photo positions, stats)
  -> mission.Mission.from_plan       (waypoints)
  -> geofence.GeofenceSet.check      (compliance)
  -> exporters.export_mission        (GeoJSON / KML / QGC plan ...)
  -> fly -> telemetry.parse_*        (statistics, anomalies)
  -> orthomosaic / point_cloud / elevation   (products)
  -> reporting                       (Markdown / HTML)
  -> storage.ProjectStore            (SQLite persistence)
```
