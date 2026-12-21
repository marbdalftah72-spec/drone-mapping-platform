import json
import unittest

from drone_mapping import DroneMappingAPI, Mission, plan_survey
from drone_mapping.exporters import export_mission, mission_to_geojson
from drone_mapping.geofence import CircularFence, GeofenceSet, NoFlyZone
from drone_mapping.mission import corridor_mission, orbit_mission
from drone_mapping.models import LatLon, Project
from drone_mapping.orthomosaic import mosaic_from_plan
from drone_mapping.reporting import (comparison_table, mission_report_markdown,
                                     report_html, survey_report_markdown)
from drone_mapping.storage import ProjectStore
from drone_mapping.telemetry import parse_telemetry_csv, synthetic_telemetry

CENTER = LatLon(30.0, 31.0)
PLAN_PAYLOAD = {"lat": 30.0, "lon": 31.0, "width_m": 400, "height_m": 300,
                "altitude_m": 80}


class TestMission(unittest.TestCase):
    def test_mission_from_plan(self):
        mission = Mission.from_plan("Survey", plan_survey(CENTER, 400, 300))
        self.assertGreater(len(mission.waypoints), 4)
        self.assertGreater(mission.total_distance_m, 0)
        self.assertTrue(mission.validate().ok)

    def test_mission_round_trip_dict(self):
        mission = orbit_mission("Orbit", CENTER, 50, 60, points=12)
        restored = Mission.from_dict(mission.to_dict())
        self.assertEqual(len(restored.waypoints), len(mission.waypoints))
        self.assertEqual(restored.name, "Orbit")

    def test_orbit_geometry(self):
        mission = orbit_mission("Orbit", CENTER, 100, 60, points=16)
        self.assertEqual(len(mission.waypoints), 17)  # closes the loop
        self.assertGreater(mission.total_distance_m, 500)

    def test_corridor_mission(self):
        mission = corridor_mission("Road", [CENTER, LatLon(30.01, 31.0),
                                            LatLon(30.02, 31.01)], 70)
        self.assertEqual(len(mission.waypoints), 3)
        self.assertEqual(len(mission.legs()), 2)

    def test_mission_validation_ceiling(self):
        mission = corridor_mission("High", [CENTER, LatLon(30.01, 31)], 200)
        result = mission.validate(ceiling_m=120)
        self.assertFalse(result.ok)

    def test_mission_editing(self):
        mission = corridor_mission("Edit", [CENTER, LatLon(30.01, 31)], 70)
        mission.add_point(30.02, 31.0, 70)
        self.assertEqual(mission.waypoints[-1].index, 2)
        mission.remove_waypoint(0)
        self.assertEqual(mission.waypoints[0].index, 0)
        reversed_mission = mission.reversed()
        self.assertEqual(len(reversed_mission.waypoints), len(mission.waypoints))


class TestGeofenceAndMosaic(unittest.TestCase):
    def test_circular_fence(self):
        fence = CircularFence("home", CENTER, 500)
        self.assertTrue(fence.contains(CENTER, 80))
        self.assertFalse(fence.contains(LatLon(31, 32), 80))
        self.assertFalse(fence.contains(CENTER, 200))

    def test_geofence_mission_check_ok_and_violation(self):
        mission = Mission.from_plan("Survey", plan_survey(CENTER, 400, 300))
        fences = GeofenceSet(inclusion=[CircularFence("area", CENTER, 1000)])
        self.assertTrue(fences.check_mission(mission)["ok"])
        fences.no_fly.append(NoFlyZone("restricted", center=CENTER, radius_m=200))
        result = fences.check_mission(mission)
        self.assertFalse(result["ok"])
        self.assertGreater(result["violation_count"], 0)

    def test_mosaic_from_plan(self):
        plan = plan_survey(CENTER, 400, 300, altitude_m=80)
        mosaic = mosaic_from_plan("mosaic", plan)
        metadata = mosaic.metadata()
        self.assertEqual(metadata["image_count"], plan.photo_count)
        self.assertGreater(metadata["coverage"]["covered_fraction"], 0.5)
        self.assertGreater(metadata["output"]["width_px"], 1000)
        self.assertGreater(mosaic.coverage_count(CENTER), 0)
        pyramid = mosaic.tile_pyramid()
        self.assertGreater(pyramid["total_tiles"], 0)


class TestExportersAndReports(unittest.TestCase):
    def setUp(self):
        self.mission = Mission.from_plan("Survey", plan_survey(CENTER, 400, 300))

    def test_geojson_structure(self):
        data = mission_to_geojson(self.mission)
        self.assertEqual(data["type"], "FeatureCollection")
        self.assertEqual(data["features"][0]["geometry"]["type"], "LineString")

    def test_all_export_formats(self):
        for fmt in ("geojson", "kml", "csv", "gpx", "plan", "json"):
            content = export_mission(self.mission, fmt)
            self.assertTrue(content.strip(), fmt)
        plan_json = json.loads(export_mission(self.mission, "plan"))
        self.assertEqual(plan_json["fileType"], "Plan")
        with self.assertRaises(ValueError):
            export_mission(self.mission, "xyz")

    def test_reports(self):
        plan = plan_survey(CENTER, 400, 300)
        markdown = survey_report_markdown(plan)
        self.assertIn("GSD", markdown)
        self.assertIn("Batteries", markdown)
        mission_md = mission_report_markdown(
            self.mission, synthetic_telemetry(CENTER))
        self.assertIn("Telemetry", mission_md)
        html = report_html("Report", markdown)
        self.assertIn("<!DOCTYPE html>", html)
        table = comparison_table([plan_survey(CENTER, 400, 300, altitude_m=a)
                                  for a in (50, 100)])
        self.assertIn("Altitude", table)


class TestTelemetry(unittest.TestCase):
    def test_synthetic_telemetry_stats(self):
        log = synthetic_telemetry(CENTER, samples=60)
        stats = log.statistics()
        self.assertEqual(stats["samples"], 60)
        self.assertGreater(stats["distance_m"], 500)
        self.assertGreater(stats["battery_drain_percent_per_min"], 0)
        self.assertEqual(log.anomalies(), [])

    def test_parse_csv_with_aliases(self):
        text = ("time,latitude,longitude,altitude,speed,battery,satellites\n"
                "0,30.0,31.0,80,8,100,14\n"
                "2,30.001,31.0,82,8,98,13\n")
        log = parse_telemetry_csv(text)
        self.assertEqual(len(log), 2)
        self.assertEqual(log.samples[1].battery_percent, 98)

    def test_anomaly_detection(self):
        text = ("timestamp_s,lat,lon,alt_m,speed_mps,battery_percent,gps_satellites\n"
                "0,30.0,31.0,200,30,15,4\n")
        log = parse_telemetry_csv(text)
        types = {a["type"] for a in log.anomalies()}
        self.assertTrue({"altitude_ceiling", "overspeed", "weak_gps",
                         "low_battery"} <= types)

    def test_resample_and_csv_round_trip(self):
        log = synthetic_telemetry(CENTER, samples=31)
        resampled = log.resample(10)
        self.assertLess(len(resampled), len(log))
        reparsed = parse_telemetry_csv(log.to_csv())
        self.assertEqual(len(reparsed), len(log))


class TestStorage(unittest.TestCase):
    def test_project_and_mission_crud(self):
        with ProjectStore(":memory:") as store:
            project = store.save_project(Project(name="Alpha", tags=["survey"]))
            mission = Mission.from_plan("M1", plan_survey(CENTER, 200, 200),
                                        project.id)
            store.save_mission(mission)
            self.assertEqual(store.get_project(project.id).name, "Alpha")
            self.assertEqual(len(store.list_missions(project.id)), 1)
            self.assertEqual(store.get_mission(mission.id).name, "M1")
            self.assertEqual(store.statistics()["missions"], 1)
            self.assertTrue(store.delete_mission(mission.id))
            self.assertTrue(store.delete_project(project.id, cascade=True))
            self.assertIsNone(store.get_project(project.id))

    def test_telemetry_summary_storage(self):
        with ProjectStore(":memory:") as store:
            row_id = store.save_telemetry_summary({"samples": 10}, source="demo")
            self.assertGreater(row_id, 0)
            self.assertEqual(len(store.list_telemetry_summaries()), 1)


class TestAPI(unittest.TestCase):
    def setUp(self):
        self.api = DroneMappingAPI()

    def test_health_and_404(self):
        status, body = self.api.dispatch("GET", "/health")
        self.assertEqual(status, 200)
        self.assertEqual(body["status"], "ok")
        status, _ = self.api.dispatch("GET", "/nope")
        self.assertEqual(status, 404)
        status, _ = self.api.dispatch("DELETE", "/health")
        self.assertEqual(status, 405)

    def test_plan_endpoint(self):
        status, body = self.api.dispatch("POST", "/plan",
                                         {**PLAN_PAYLOAD, "include_report": True})
        self.assertEqual(status, 200)
        self.assertGreater(body["photo_count"], 0)
        self.assertIn("report_markdown", body)

    def test_plan_validation_error(self):
        status, body = self.api.dispatch("POST", "/plan", {"lat": 30})
        self.assertEqual(status, 400)
        self.assertIn("error", body)

    def test_project_mission_flow(self):
        status, project = self.api.dispatch("POST", "/projects", {"name": "Beta"})
        self.assertEqual(status, 201)
        status, mission = self.api.dispatch(
            "POST", "/missions/from-plan",
            {**PLAN_PAYLOAD, "name": "Beta survey", "project_id": project["id"]})
        self.assertEqual(status, 201)
        status, fetched = self.api.dispatch("GET", f"/projects/{project['id']}")
        self.assertEqual(len(fetched["missions"]), 1)
        status, validation = self.api.dispatch(
            "POST", f"/missions/{mission['id']}/validate", {})
        self.assertTrue(validation["ok"])
        status, exported = self.api.dispatch(
            "POST", f"/missions/{mission['id']}/export", {"format": "kml"})
        self.assertIn("<kml", exported["content"])
        status, report = self.api.dispatch("GET", f"/missions/{mission['id']}/report")
        self.assertIn("Mission Report", report["report_markdown"])
        status, geofence = self.api.dispatch(
            "POST", f"/missions/{mission['id']}/geofence", {"radius_m": 2000})
        self.assertTrue(geofence["ok"])

    def test_gsd_tiles_telemetry_endpoints(self):
        status, body = self.api.dispatch("POST", "/gsd", {"altitude_m": 100})
        self.assertEqual(status, 200)
        self.assertGreater(body["gsd_cm_per_px"], 0)
        status, body = self.api.dispatch("POST", "/tiles",
                                         {"lat": 30, "lon": 31, "zoom": 16})
        self.assertIn("quadkey", body)
        status, body = self.api.dispatch("POST", "/telemetry/analyse", {})
        self.assertGreater(body["statistics"]["samples"], 0)
        status, body = self.api.dispatch("GET", "/demo/dem")
        self.assertIn("statistics", body)
        status, body = self.api.dispatch("GET", "/cameras")
        self.assertIn("mavic3", body["cameras"])


if __name__ == "__main__":
    unittest.main()
