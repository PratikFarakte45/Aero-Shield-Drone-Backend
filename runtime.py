"""
Shared runtime registries.

These registries allow the backend to keep track of:
- drone communication links
- mission controllers
- physical camera sources
"""

from typing import Dict, Any

from app.link import DroneLink
from app.mission import MissionController


links: Dict[str, DroneLink] = {}

missions: Dict[str, MissionController] = {}

# Camera configuration:
#
# {
#     "KDX-01": {
#         "RGB": 0,
#         "THERMAL": 1
#     },
#     "KDX-02": {
#         "RGB": 2,
#         "THERMAL": 3
#     }
# }
#
# Only actually registered cameras are opened.
camera_sources: Dict[str, Dict[str, Any]] = {}
