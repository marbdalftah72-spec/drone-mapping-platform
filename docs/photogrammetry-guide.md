# Photogrammetry Guide

## Ground sample distance (GSD)

GSD is the ground size of one pixel:

```
GSD = altitude * sensor_width / (focal_length * image_width_px)
```

Lower altitude means finer GSD but more photos, more batteries, and more
processing. A 20 MP camera at 80 m gives roughly 2.2 cm/px; at 120 m about
3.3 cm/px. Use `python -m drone_mapping gsd --target-gsd 2.0` to invert.

## Overlap

- **Front overlap** (along the flight direction): 75% is the usual minimum
  for mapping; 80%+ over vegetation or uniform surfaces.
- **Side overlap** (between transects): 65-75%.

More overlap improves tie-point matching and elevation accuracy but increases
photo count roughly quadratically.

## Accuracy expectations

Rules of thumb encoded in `photogrammetry.py`:

- Horizontal RMSE ≈ 1x GSD with ground control points (GCPs), ≈ 2.5x without.
- Vertical RMSE ≈ 2-3x GSD, improving with front overlap.

## Ground control

At least 5 GCPs (four corners + centre), roughly one per 5-10 hectares,
plus independent checkpoints that are *not* used in processing so accuracy
can be measured honestly. `ground_control_recommendation()` encodes this.

## Image quality checks

Before processing, screen images with `image_processing.stitching_readiness`:
exposure (clipped highlights/shadows), sharpness (Laplacian variance), and
contrast. Blurry or clipped images are the most common cause of failed
reconstructions.

## Products

- **Orthomosaic** — geometrically corrected top-down image; see
  `orthomosaic.py` for coverage, output size and tile pyramid estimates.
- **DEM/DSM** — elevation grid; `elevation.py` provides slope, contours,
  cut/fill volumes and profiles.
- **Point cloud** — `point_cloud.py` provides voxel downsampling, outlier
  removal and ground classification.
