"""Image quality analysis on plain pixel matrices (list of rows)."""
from __future__ import annotations

import math
import statistics
from typing import Any

Matrix = list[list[float]]


def _validate(matrix: Matrix) -> tuple[int, int]:
    if not matrix or not matrix[0]:
        raise ValueError("image matrix must be non-empty")
    width = len(matrix[0])
    if any(len(row) != width for row in matrix):
        raise ValueError("image matrix rows must all have the same length")
    return len(matrix), width


def flatten(matrix: Matrix) -> list[float]:
    _validate(matrix)
    return [float(v) for row in matrix for v in row]


def histogram(matrix: Matrix, bins: int = 16, max_value: float = 255.0) -> list[int]:
    if bins <= 0:
        raise ValueError("bins must be positive")
    counts = [0] * bins
    for value in flatten(matrix):
        index = int(max(0.0, min(max_value, value)) / (max_value + 1e-9) * bins)
        counts[min(bins - 1, index)] += 1
    return counts


def image_statistics(matrix: Matrix) -> dict[str, Any]:
    values = flatten(matrix)
    height, width = _validate(matrix)
    mean = statistics.fmean(values)
    stdev = statistics.pstdev(values) if len(values) > 1 else 0.0
    clipped_dark = sum(1 for v in values if v <= 2) / len(values)
    clipped_bright = sum(1 for v in values if v >= 253) / len(values)
    return {"width": width, "height": height, "pixels": len(values),
            "mean": round(mean, 3), "stdev": round(stdev, 3),
            "min": min(values), "max": max(values),
            "median": statistics.median(values),
            "clipped_dark_fraction": round(clipped_dark, 4),
            "clipped_bright_fraction": round(clipped_bright, 4)}


def exposure_assessment(matrix: Matrix) -> dict[str, Any]:
    stats = image_statistics(matrix)
    mean = stats["mean"]
    if stats["clipped_bright_fraction"] > 0.05:
        verdict = "overexposed"
    elif stats["clipped_dark_fraction"] > 0.05 or mean < 60:
        verdict = "underexposed"
    elif mean > 200:
        verdict = "bright"
    elif mean < 90:
        verdict = "dark"
    else:
        verdict = "well_exposed"
    # Suggested EV correction toward middle grey (128).
    ev = math.log2(128.0 / mean) if mean > 0 else 0.0
    return {"verdict": verdict, "mean": mean, "suggested_ev_correction": round(ev, 2),
            "clipped_dark_fraction": stats["clipped_dark_fraction"],
            "clipped_bright_fraction": stats["clipped_bright_fraction"]}


def contrast_score(matrix: Matrix) -> float:
    """RMS contrast normalised to 0..1."""
    values = flatten(matrix)
    if len(values) < 2:
        return 0.0
    return round(min(1.0, statistics.pstdev(values) / 128.0), 4)


def laplacian_variance(matrix: Matrix) -> float:
    """Sharpness proxy: variance of the discrete Laplacian."""
    height, width = _validate(matrix)
    if height < 3 or width < 3:
        return 0.0
    responses = []
    for y in range(1, height - 1):
        for x in range(1, width - 1):
            responses.append(matrix[y - 1][x] + matrix[y + 1][x]
                             + matrix[y][x - 1] + matrix[y][x + 1]
                             - 4 * matrix[y][x])
    if len(responses) < 2:
        return 0.0
    return statistics.pvariance(responses)


def sharpness_assessment(matrix: Matrix) -> dict[str, Any]:
    variance = laplacian_variance(matrix)
    if variance >= 500:
        verdict = "sharp"
    elif variance >= 100:
        verdict = "acceptable"
    elif variance >= 20:
        verdict = "soft"
    else:
        verdict = "blurry"
    return {"laplacian_variance": round(variance, 2), "verdict": verdict}


def gradient_magnitude_mean(matrix: Matrix) -> float:
    height, width = _validate(matrix)
    total, count = 0.0, 0
    for y in range(height):
        for x in range(width):
            gx = matrix[y][min(width - 1, x + 1)] - matrix[y][max(0, x - 1)]
            gy = matrix[min(height - 1, y + 1)][x] - matrix[max(0, y - 1)][x]
            total += math.hypot(gx, gy)
            count += 1
    return total / count if count else 0.0


def downscale(matrix: Matrix, factor: int) -> Matrix:
    if factor <= 0:
        raise ValueError("factor must be positive")
    height, width = _validate(matrix)
    out: Matrix = []
    for y in range(0, height, factor):
        row = []
        for x in range(0, width, factor):
            block = [matrix[yy][xx]
                     for yy in range(y, min(height, y + factor))
                     for xx in range(x, min(width, x + factor))]
            row.append(statistics.fmean(block))
        out.append(row)
    return out


def normalize(matrix: Matrix, target_min: float = 0.0, target_max: float = 255.0) -> Matrix:
    values = flatten(matrix)
    low, high = min(values), max(values)
    if high == low:
        return [[target_min for _ in row] for row in matrix]
    scale = (target_max - target_min) / (high - low)
    return [[target_min + (v - low) * scale for v in row] for row in matrix]


def threshold(matrix: Matrix, level: float) -> Matrix:
    _validate(matrix)
    return [[255.0 if v >= level else 0.0 for v in row] for row in matrix]


def vegetation_index(red: Matrix, nir: Matrix) -> Matrix:
    """NDVI per pixel from red and near-infrared bands, range [-1, 1]."""
    h1, w1 = _validate(red)
    h2, w2 = _validate(nir)
    if (h1, w1) != (h2, w2):
        raise ValueError("red and NIR bands must have identical shape")
    out: Matrix = []
    for y in range(h1):
        row = []
        for x in range(w1):
            denom = nir[y][x] + red[y][x]
            row.append((nir[y][x] - red[y][x]) / denom if denom else 0.0)
        out.append(row)
    return out


def ndvi_statistics(ndvi: Matrix) -> dict[str, Any]:
    values = flatten(ndvi)
    healthy = sum(1 for v in values if v > 0.5) / len(values)
    bare = sum(1 for v in values if v < 0.2) / len(values)
    return {"mean_ndvi": round(statistics.fmean(values), 4),
            "healthy_vegetation_fraction": round(healthy, 4),
            "bare_or_stressed_fraction": round(bare, 4)}


def stitching_readiness(matrix: Matrix) -> dict[str, Any]:
    exposure = exposure_assessment(matrix)
    sharpness = sharpness_assessment(matrix)
    contrast = contrast_score(matrix)
    score = 0.0
    score += 40 if exposure["verdict"] == "well_exposed" else 15
    score += {"sharp": 40, "acceptable": 30, "soft": 15, "blurry": 0}[sharpness["verdict"]]
    score += 20 * contrast
    return {"score": round(score, 1),
            "ready": score >= 60,
            "exposure": exposure, "sharpness": sharpness, "contrast": contrast}
