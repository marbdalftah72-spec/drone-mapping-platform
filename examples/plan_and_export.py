"""Example: plan a survey, check the geofence, export GeoJSON + report."""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from drone_mapping import LatLon, Mission, plan_survey
from drone_mapping.exporters import export_mission
from drone_mapping.geofence import CircularFence, GeofenceSet
from drone_mapping.reporting import survey_report_markdown

CENTER = LatLon(30.0, 31.0)


def main() -> None:
    plan = plan_survey(CENTER, width_m=400, height_m=300, altitude_m=80,
                       front_overlap=0.8, side_overlap=0.7)
    print(survey_report_markdown(plan))

    mission = Mission.from_plan("Example survey", plan)
    fences = GeofenceSet(inclusion=[CircularFence("survey area", CENTER, 800)])
    result = fences.check_mission(mission)
    print(f"Geofence check: ok={result['ok']} "
          f"({result['checked_points']} points checked)")

    geojson = export_mission(mission, "geojson")
    print(f"GeoJSON export: {len(geojson)} characters, "
          f"{len(mission.waypoints)} waypoints")


if __name__ == "__main__":
    main()
