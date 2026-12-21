"""Drone Mapping Platform — survey planning, photogrammetry and mapping.

Dependency-free (Python standard library only). Main entry points:

- ``DroneMappingAPI``: REST-style in-process dispatch.
- ``plan_survey``: lawnmower survey planner.
- ``Mission`` / ``orbit_mission``: waypoint missions.
- ``python -m drone_mapping demo``: end-to-end demonstration.
"""
from .api import DroneMappingAPI
from .flight_planner import SurveyPlan, plan_polygon_survey, plan_survey
from .geofence import CircularFence, GeofenceSet, NoFlyZone, PolygonFence
from .mission import Mission, corridor_mission, orbit_mission
from .models import (CAMERA_PRESETS, BoundingBox, Camera, GeoPoint, LatLon,
                     Project, Waypoint, get_camera_preset)
from .orthomosaic import Orthomosaic, SourceImage, mosaic_from_plan
from .point_cloud import PointCloud
from .storage import ProjectStore
from .tiles import Tile, latlon_to_tile

__version__ = "1.0.0"

__all__ = [
    "DroneMappingAPI", "SurveyPlan", "plan_survey", "plan_polygon_survey",
    "CircularFence", "GeofenceSet", "NoFlyZone", "PolygonFence",
    "Mission", "corridor_mission", "orbit_mission",
    "CAMERA_PRESETS", "BoundingBox", "Camera", "GeoPoint", "LatLon",
    "Project", "Waypoint", "get_camera_preset",
    "Orthomosaic", "SourceImage", "mosaic_from_plan",
    "PointCloud", "ProjectStore", "Tile", "latlon_to_tile",
    "__version__",
]
