# Mission validation checklist

A pre-flight review list for survey missions planned with this platform.
It complements the existing architecture, API, CLI, and photogrammetry
guides; it does not replace local aviation rules or site permission.

## 1. Survey area

- [ ] Boundary polygon closes without self-intersections.
- [ ] Area, perimeter, and centroid match the intended site.
- [ ] Take-off and landing points sit inside the permitted area.
- [ ] No-fly zones and circular or polygon geofences are loaded.

## 2. Camera and overlap

- [ ] Altitude gives the target ground-sample distance (GSD).
- [ ] Front and side overlap suit the surface (raise overlap over
      vegetation, water, or repetitive textures).
- [ ] Photo count and transect spacing look consistent with the area.
- [ ] Exposure and sharpness checks pass on sample frames before the
      full flight.

## 3. Flight budget

- [ ] Total flight distance and time fit one battery segment, or the
      mission is split into battery-sized segments.
- [ ] Turn points stay inside the geofence, not only the straight legs.
- [ ] Altitude ceiling respects the lowest applicable limit.
- [ ] Return path clears obstacles recorded in the elevation model.

## 4. Exports and records

- [ ] Mission exported in the format the ground station expects
      (JSON, GeoJSON, or KML).
- [ ] Project and mission saved in the SQLite store with a clear name.
- [ ] Telemetry log path noted so the flight can be audited afterwards
      for GPS, altitude, speed, and battery anomalies.
- [ ] Markdown or HTML report generated and filed with the raw imagery.

## 5. After the flight

- [ ] Image-quality scores reviewed; blurred or under-exposed frames
      flagged before stitching.
- [ ] Reprojection error and overlap statistics within tolerance.
- [ ] Point-cloud outliers removed before DEM generation.
- [ ] Orthomosaic tile coverage checked against the survey boundary;
      gaps scheduled for a re-flight while the crew is still on site.
