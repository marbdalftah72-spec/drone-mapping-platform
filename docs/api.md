# API Reference

`DroneMappingAPI.dispatch(method, path, payload)` returns `(status, body)`.
Status codes mirror HTTP: 200 OK, 201 created, 400 validation error,
404 not found, 405 method not allowed.

| Method | Path | Description |
|---|---|---|
| GET | `/health` | service status |
| GET | `/cameras` | camera presets with FOV/megapixels |
| POST | `/plan` | survey plan; flags: `include_waypoints`, `include_report`, `include_mosaic` |
| POST | `/gsd` | GSD/footprint, or altitude for `target_gsd_cm` |
| GET | `/projects` | list projects (`search` filter) |
| POST | `/projects` | create project |
| GET | `/projects/{id}` | project with its missions |
| DELETE | `/projects/{id}` | delete project and its missions |
| GET | `/missions` | list missions (`project_id` filter) |
| POST | `/missions/from-plan` | plan + persist a survey mission |
| POST | `/missions/orbit` | circular inspection mission |
| GET | `/missions/{id}` | full mission with waypoints |
| DELETE | `/missions/{id}` | delete mission |
| POST | `/missions/{id}/validate` | altitude/leg validation |
| POST | `/missions/{id}/export` | `format`: geojson, kml, csv, gpx, plan, json |
| POST | `/missions/{id}/geofence` | `radius_m`, `ceiling_m`, `no_fly_zones` |
| GET | `/missions/{id}/report` | Markdown mission report |
| POST | `/tiles` | tile for lat/lon, or tiles covering `bbox` |
| POST | `/telemetry/analyse` | analyse `csv` text (or synthetic demo) |
| GET | `/demo/terrain` | synthetic point-cloud summary |
| GET | `/demo/dem` | synthetic DEM summary |
| GET | `/stats` | store counts |

## Example

```python
from drone_mapping import DroneMappingAPI

api = DroneMappingAPI()
status, project = api.dispatch("POST", "/projects", {"name": "North field"})
status, mission = api.dispatch("POST", "/missions/from-plan", {
    "lat": 30.0, "lon": 31.0, "width_m": 400, "height_m": 300,
    "altitude_m": 80, "project_id": project["id"], "name": "North field survey",
})
status, export = api.dispatch("POST", f"/missions/{mission['id']}/export",
                              {"format": "geojson"})
print(export["content"][:200])
```
