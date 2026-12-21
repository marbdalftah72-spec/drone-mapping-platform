"""Example: full project workflow through the API-like interface."""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from drone_mapping import DroneMappingAPI


def main() -> None:
    api = DroneMappingAPI()
    _, project = api.dispatch("POST", "/projects",
                              {"name": "Example project", "tags": ["example"]})
    _, mission = api.dispatch("POST", "/missions/from-plan", {
        "lat": 30.0, "lon": 31.0, "width_m": 500, "height_m": 400,
        "altitude_m": 90, "project_id": project["id"], "name": "Main survey",
    })
    print(f"Mission {mission['name']}: {mission['waypoint_count']} waypoints, "
          f"{mission['total_distance_m']} m")
    _, validation = api.dispatch("POST", f"/missions/{mission['id']}/validate", {})
    print("Validation:", validation)
    _, telemetry = api.dispatch("POST", "/telemetry/analyse", {})
    print("Telemetry:", telemetry["statistics"])
    _, stats = api.dispatch("GET", "/stats")
    print("Store:", stats)


if __name__ == "__main__":
    main()
