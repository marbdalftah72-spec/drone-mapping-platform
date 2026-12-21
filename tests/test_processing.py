import math
import unittest

from drone_mapping.elevation import ElevationGrid, grid_from_point_cloud, synthetic_dem
from drone_mapping.image_processing import (contrast_score, downscale,
                                           exposure_assessment, histogram,
                                           laplacian_variance, ndvi_statistics,
                                           normalize, sharpness_assessment,
                                           stitching_readiness, vegetation_index)
from drone_mapping.models import Camera
from drone_mapping.photogrammetry import (PinholeCamera, Vec3,
                                          error_statistics,
                                          ground_control_recommendation,
                                          reprojection_errors,
                                          survey_quality_score, triangulate,
                                          vertical_accuracy_estimate)
from drone_mapping.point_cloud import (PointCloud, align_centroids,
                                       chamfer_distance, classify_ground,
                                       export_xyz, parse_xyz,
                                       remove_statistical_outliers,
                                       synthetic_terrain_cloud,
                                       voxel_downsample)
from drone_mapping.tiles import (Tile, estimate_tile_pyramid,
                                 ground_resolution_m_per_px, latlon_to_tile,
                                 tile_from_quadkey, tiles_for_bbox,
                                 zoom_for_gsd)
from drone_mapping.models import BoundingBox, LatLon


class TestPhotogrammetry(unittest.TestCase):
    def setUp(self):
        self.camera = Camera()
        self.cam_a = PinholeCamera(self.camera, Vec3(0, 0, 100))
        self.cam_b = PinholeCamera(self.camera, Vec3(50, 0, 100))

    def test_project_centre(self):
        u, v = self.cam_a.project(Vec3(0, 0, 0))
        self.assertAlmostEqual(u, self.camera.image_width_px / 2, delta=1)
        self.assertAlmostEqual(v, self.camera.image_height_px / 2, delta=1)

    def test_project_behind_camera(self):
        self.assertIsNone(self.cam_a.project(Vec3(0, 0, 150)))

    def test_in_frame(self):
        self.assertTrue(self.cam_a.in_frame(Vec3(10, 10, 0)))
        self.assertFalse(self.cam_a.in_frame(Vec3(500, 0, 0)))

    def test_footprint_corners(self):
        corners = self.cam_a.ground_footprint_corners()
        self.assertEqual(len(corners), 4)
        width = max(c.x for c in corners) - min(c.x for c in corners)
        self.assertAlmostEqual(width, 150, delta=2)

    def test_triangulation_recovers_point(self):
        target = Vec3(20, 15, 0)
        pixel_a = self.cam_a.project(target)
        pixel_b = self.cam_b.project(target)
        recovered = triangulate(self.cam_a, pixel_a, self.cam_b, pixel_b)
        self.assertLess(recovered.distance_to(target), 0.5)

    def test_reprojection_errors_small(self):
        target = Vec3(20, 15, 0)
        observations = [(0, self.cam_a.project(target)),
                        (1, self.cam_b.project(target))]
        errors = reprojection_errors([self.cam_a, self.cam_b], observations, target)
        self.assertTrue(all(e < 0.01 for e in errors))
        stats = error_statistics(errors)
        self.assertEqual(stats["count"], 2)

    def test_quality_score_and_gcp(self):
        quality = survey_quality_score(0.8, 0.7, 2.5, 300, 0.5)
        self.assertGreater(quality["score"], 70)
        self.assertIn(quality["grade"], ("good", "excellent"))
        gcp = ground_control_recommendation(30)
        self.assertGreaterEqual(gcp["recommended_gcps"], 5)

    def test_vertical_accuracy_worsens_with_gsd(self):
        self.assertGreater(vertical_accuracy_estimate(5, 0.75),
                           vertical_accuracy_estimate(2, 0.75))


class TestImageProcessing(unittest.TestCase):
    def test_histogram_counts(self):
        matrix = [[0, 128], [255, 64]]
        counts = histogram(matrix, bins=4)
        self.assertEqual(sum(counts), 4)

    def test_exposure_well_exposed(self):
        matrix = [[120, 130], [125, 135]]
        self.assertEqual(exposure_assessment(matrix)["verdict"], "well_exposed")

    def test_exposure_overexposed(self):
        matrix = [[255] * 4 for _ in range(4)]
        self.assertEqual(exposure_assessment(matrix)["verdict"], "overexposed")

    def test_sharpness_checkerboard_vs_flat(self):
        checker = [[255 if (x + y) % 2 else 0 for x in range(10)] for y in range(10)]
        flat = [[128] * 10 for _ in range(10)]
        self.assertGreater(laplacian_variance(checker), laplacian_variance(flat))
        self.assertEqual(sharpness_assessment(flat)["verdict"], "blurry")

    def test_downscale_and_normalize(self):
        matrix = [[float(x + y * 4) for x in range(4)] for y in range(4)]
        small = downscale(matrix, 2)
        self.assertEqual((len(small), len(small[0])), (2, 2))
        normalized = normalize(matrix)
        flat = [v for row in normalized for v in row]
        self.assertEqual(max(flat), 255.0)

    def test_ndvi(self):
        red = [[50, 100], [50, 100]]
        nir = [[150, 100], [150, 100]]
        ndvi = vegetation_index(red, nir)
        self.assertAlmostEqual(ndvi[0][0], 0.5)
        stats = ndvi_statistics(ndvi)
        self.assertGreater(stats["mean_ndvi"], 0)

    def test_stitching_readiness(self):
        textured = [[100 + 60 * math.sin(x) * math.cos(y) for x in range(20)]
                    for y in range(20)]
        result = stitching_readiness(textured)
        self.assertIn("score", result)
        self.assertGreater(contrast_score(textured), 0)


class TestPointCloudAndElevation(unittest.TestCase):
    def test_cloud_summary(self):
        cloud = synthetic_terrain_cloud()
        summary = cloud.summary()
        self.assertGreater(summary["point_count"], 100)
        self.assertGreater(summary["density_per_m2"], 0)

    def test_voxel_downsample_reduces(self):
        cloud = synthetic_terrain_cloud(spacing_m=2)
        down = voxel_downsample(cloud, 10)
        self.assertLess(len(down), len(cloud))

    def test_outlier_removal(self):
        points = [(float(x), float(y), 0.0) for x in range(5) for y in range(5)]
        points.append((1000.0, 1000.0, 100.0))
        cleaned = remove_statistical_outliers(PointCloud.from_tuples(points), k=4)
        self.assertLess(len(cleaned), len(points))

    def test_align_and_chamfer(self):
        a = PointCloud.from_tuples([(0, 0, 0), (10, 0, 0)])
        b = PointCloud.from_tuples([(5, 5, 0), (15, 5, 0)])
        aligned, offset = align_centroids(a, b)
        self.assertAlmostEqual(chamfer_distance(aligned, b), 0.0, places=6)

    def test_ground_classification(self):
        cloud = synthetic_terrain_cloud()
        result = classify_ground(cloud)
        self.assertGreater(result["ground_fraction"], 0)
        self.assertEqual(len(result["ground"]) + len(result["non_ground"]), len(cloud))

    def test_xyz_round_trip(self):
        cloud = PointCloud.from_tuples([(1, 2, 3), (4, 5, 6)])
        parsed = parse_xyz(export_xyz(cloud))
        self.assertEqual(len(parsed), 2)
        self.assertEqual(parsed.points[1].z, 6.0)

    def test_dem_sample_and_slope(self):
        dem = ElevationGrid([[0, 10], [0, 10]], cell_size_m=10)
        self.assertAlmostEqual(dem.sample(5, 5), 5.0)
        slope = dem.slope_aspect(0, 0)
        self.assertAlmostEqual(slope["slope_deg"], 45, delta=1)

    def test_dem_volume_and_contours(self):
        dem = synthetic_dem()
        stats = dem.statistics()
        self.assertGreater(stats["relief_m"], 0)
        self.assertTrue(dem.contour_levels(2))
        cut_fill = dem.cut_fill(5)
        self.assertGreater(cut_fill["cut_m3"], 0)
        profile = dem.profile((0, 50), (100, 50), samples=11)
        self.assertEqual(len(profile), 11)
        self.assertIn("ncols", dem.to_ascii_grid())

    def test_grid_from_point_cloud(self):
        dem = grid_from_point_cloud(synthetic_terrain_cloud(), cell_size_m=10)
        self.assertGreater(dem.rows, 2)
        self.assertGreater(dem.cols, 2)


class TestTiles(unittest.TestCase):
    def test_latlon_to_tile_and_back(self):
        tile = latlon_to_tile(LatLon(30, 31), 16)
        self.assertTrue(tile.bounds().contains(LatLon(30, 31)))

    def test_quadkey_round_trip(self):
        tile = Tile(12345, 23456, 16)
        self.assertEqual(tile_from_quadkey(tile.quadkey), tile)

    def test_parent_children(self):
        tile = Tile(10, 12, 5)
        self.assertEqual(len(tile.children()), 4)
        self.assertEqual(tile.children()[0].parent(), tile)

    def test_tiles_for_bbox(self):
        bbox = BoundingBox(29.99, 30.99, 30.01, 31.01)
        tiles = tiles_for_bbox(bbox, 14)
        self.assertGreater(len(tiles), 0)
        pyramid = estimate_tile_pyramid(bbox, 12, 14)
        self.assertGreater(pyramid["total_tiles"], 0)

    def test_ground_resolution_and_zoom(self):
        self.assertLess(ground_resolution_m_per_px(30, 18),
                        ground_resolution_m_per_px(30, 10))
        zoom = zoom_for_gsd(30, 0.05)
        self.assertGreaterEqual(zoom, 18)


if __name__ == "__main__":
    unittest.main()
