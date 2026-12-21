import math
import unittest

from drone_mapping.flight_planner import (estimate_data_volume_gb,
                                          max_speed_for_blur, plan_polygon_survey,
                                          plan_survey, recommended_altitude,
                                          split_into_batteries)
from drone_mapping.geometry import (bearing_deg, densify, destination,
                                    distance_to_polygon_m, from_enu,
                                    haversine_m, interpolate, midpoint,
                                    point_in_polygon, polygon_area_m2,
                                    polygon_centroid, rectangle_polygon,
                                    simplify_path, to_enu)
from drone_mapping.models import Camera, LatLon, get_camera_preset
from drone_mapping.validation import (sanitize_filename, validate_overlap,
                                      validate_plan_payload)

CAIRO = LatLon(30.0, 31.0)


class TestGeometry(unittest.TestCase):
    def test_haversine_known_distance(self):
        # One degree of latitude is about 111.2 km.
        self.assertAlmostEqual(haversine_m(LatLon(30, 31), LatLon(31, 31)),
                               111195, delta=500)

    def test_haversine_zero(self):
        self.assertEqual(haversine_m(CAIRO, CAIRO), 0.0)

    def test_bearing_north_and_east(self):
        self.assertAlmostEqual(bearing_deg(CAIRO, LatLon(31, 31)), 0, delta=0.1)
        self.assertAlmostEqual(bearing_deg(CAIRO, LatLon(30, 32)), 90, delta=1)

    def test_destination_round_trip(self):
        dest = destination(CAIRO, 45, 1000)
        self.assertAlmostEqual(haversine_m(CAIRO, dest), 1000, delta=1)

    def test_midpoint(self):
        mid = midpoint(LatLon(30, 31), LatLon(32, 31))
        self.assertAlmostEqual(mid.lat, 31, delta=0.01)

    def test_interpolate_fraction_validation(self):
        with self.assertRaises(ValueError):
            interpolate(CAIRO, LatLon(31, 31), 1.5)

    def test_densify(self):
        points = densify([LatLon(30, 31), LatLon(30.01, 31)], 100)
        self.assertGreater(len(points), 10)

    def test_enu_round_trip(self):
        point = LatLon(30.005, 31.007)
        back = from_enu(to_enu(point, CAIRO), CAIRO)
        self.assertAlmostEqual(back.lat, point.lat, places=6)
        self.assertAlmostEqual(back.lon, point.lon, places=6)

    def test_rectangle_area(self):
        polygon = rectangle_polygon(CAIRO, 400, 300)
        self.assertAlmostEqual(polygon_area_m2(polygon), 120000, delta=2000)

    def test_point_in_polygon(self):
        polygon = rectangle_polygon(CAIRO, 400, 300)
        self.assertTrue(point_in_polygon(CAIRO, polygon))
        self.assertFalse(point_in_polygon(LatLon(31, 32), polygon))

    def test_polygon_centroid(self):
        polygon = rectangle_polygon(CAIRO, 400, 300)
        centroid = polygon_centroid(polygon)
        self.assertLess(haversine_m(CAIRO, centroid), 5)

    def test_distance_to_polygon(self):
        polygon = rectangle_polygon(CAIRO, 400, 300)
        self.assertEqual(distance_to_polygon_m(CAIRO, polygon), 0.0)
        far = destination(CAIRO, 0, 1000)
        self.assertAlmostEqual(distance_to_polygon_m(far, polygon), 850, delta=20)

    def test_simplify_path(self):
        points = [destination(CAIRO, 90, i * 100) for i in range(11)]
        simplified = simplify_path(points, tolerance_m=5)
        self.assertEqual(len(simplified), 2)

    def test_invalid_latlon(self):
        with self.assertRaises(ValueError):
            LatLon(91, 0)
        with self.assertRaises(ValueError):
            LatLon(0, 181)


class TestCameraAndPlanning(unittest.TestCase):
    def test_camera_footprint_and_gsd(self):
        camera = Camera()
        width, height = camera.footprint_m(100)
        self.assertAlmostEqual(width, 150, delta=1)
        self.assertAlmostEqual(height, 100, delta=1)
        self.assertAlmostEqual(camera.gsd_cm_per_px(100), 2.74, delta=0.05)

    def test_altitude_for_gsd_inverse(self):
        camera = Camera()
        altitude = camera.altitude_for_gsd(2.0)
        self.assertAlmostEqual(camera.gsd_cm_per_px(altitude), 2.0, places=6)

    def test_camera_preset_lookup(self):
        self.assertEqual(get_camera_preset("mavic3").name, "Mavic 3")
        with self.assertRaises(KeyError):
            get_camera_preset("unknown-camera")

    def test_plan_survey_basic(self):
        plan = plan_survey(CAIRO, 400, 300, altitude_m=80)
        self.assertGreater(plan.photo_count, 20)
        self.assertGreater(plan.transect_count, 3)
        self.assertGreater(plan.flight_distance_m, 1000)
        self.assertGreater(plan.flight_time_s, 60)
        summary = plan.summary()
        self.assertEqual(summary["photo_count"], plan.photo_count)
        self.assertAlmostEqual(summary["area_hectares"], 12.0, delta=0.01)

    def test_higher_altitude_fewer_photos(self):
        low = plan_survey(CAIRO, 400, 300, altitude_m=50)
        high = plan_survey(CAIRO, 400, 300, altitude_m=110)
        self.assertGreater(low.photo_count, high.photo_count)
        self.assertGreater(high.gsd_cm_per_px, low.gsd_cm_per_px)

    def test_more_overlap_more_photos(self):
        low = plan_survey(CAIRO, 400, 300, front_overlap=0.6, side_overlap=0.5)
        high = plan_survey(CAIRO, 400, 300, front_overlap=0.85, side_overlap=0.8)
        self.assertGreater(high.photo_count, low.photo_count)

    def test_plan_rejects_bad_overlap(self):
        with self.assertRaises(ValueError):
            plan_survey(CAIRO, 400, 300, front_overlap=0.99)

    def test_plan_polygon_survey(self):
        polygon = rectangle_polygon(CAIRO, 500, 500)
        plan = plan_polygon_survey(polygon, altitude_m=90)
        self.assertGreater(plan.photo_count, 0)
        self.assertTrue(plan.warnings)

    def test_battery_splitting(self):
        plan = plan_survey(CAIRO, 2000, 2000, altitude_m=60)
        chunks = split_into_batteries(plan, endurance_min=20)
        self.assertGreaterEqual(len(chunks), 2)
        self.assertEqual(sum(len(c) for c in chunks), len(plan.waypoints))
        self.assertGreaterEqual(plan.battery_count(20), 2)

    def test_blur_speed_and_data_volume(self):
        self.assertGreater(max_speed_for_blur(2.5), 10)
        self.assertGreater(estimate_data_volume_gb(500, 20), 1)

    def test_recommended_altitude(self):
        result = recommended_altitude(Camera(), 3.0)
        self.assertTrue(result["within_ceiling"])
        self.assertGreater(result["altitude_m"], 50)


class TestValidation(unittest.TestCase):
    def test_validate_plan_payload_ok(self):
        result = validate_plan_payload(
            {"lat": 30, "lon": 31, "width_m": 400, "height_m": 300})
        self.assertTrue(result.ok)

    def test_validate_plan_payload_missing(self):
        result = validate_plan_payload({"lat": 30})
        self.assertFalse(result.ok)
        self.assertTrue(result.errors)

    def test_validate_overlap_warning(self):
        result = validate_overlap(0.4)
        self.assertTrue(result.ok)
        self.assertTrue(result.warnings)

    def test_sanitize_filename(self):
        self.assertEqual(sanitize_filename("my map!.geojson"), "my_map_.geojson")
        self.assertEqual(sanitize_filename("///"), "export")


if __name__ == "__main__":
    unittest.main()
