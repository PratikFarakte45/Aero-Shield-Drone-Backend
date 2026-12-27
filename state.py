"""
Central in-memory state store.

This prototype intentionally has no database: everything lives in process
memory and resets on restart, matching the "prototype" scope of the project.
Swapping this for a real datastore later only means changing this module.
"""
import time
import asyncio
from dataclasses import dataclass, field, asdict
from typing import Dict, List, Optional

from app.config import settings


@dataclass
class DroneState:
    id: str
    role: str = "Search"
    status: str = "DISCONNECTED"     # CONNECTED | DISCONNECTED | ERROR
    battery: float = 0.0
    gps: str = "N/A — prototype mode"
    vio: str = "N/A — prototype mode"
    altitude: float = 0.0
    speed: float = 0.0
    heading: float = 0.0
    signal: float = -100.0
    packetLoss: float = 100.0
    temp: Optional[float] = None
    cpu: Optional[float] = None
    aiConfidence: float = 0.0
    missionState: str = "IDLE"
    payload: str = "None"
    armed: bool = False
    isReal: bool = False
    lastTelemetryAt: float = 0.0
    lastHeartbeatAt: float = 0.0

    def to_frontend_dict(self) -> dict:
        """Shape matches the `drones` array already consumed by KadraxGCS.jsx."""
        d = asdict(self)
        d.pop("lastTelemetryAt", None)
        d.pop("lastHeartbeatAt", None)
        d.pop("isReal", None)
        return d


class AlertStore:
    def __init__(self, max_len: int = 100):
        self._alerts: List[dict] = []
        self._max_len = max_len
        self._lock = asyncio.Lock()

    async def push(self, level: str, text: str):
        entry = {"level": level, "text": text, "time": time.strftime("%H:%M:%S")}
        async with self._lock:
            self._alerts.insert(0, entry)
            self._alerts = self._alerts[: self._max_len]
        return entry

    def list(self) -> List[dict]:
        return list(self._alerts)


class AuditLog:
    def __init__(self, max_len: int = 500):
        self._entries: List[dict] = []
        self._max_len = max_len
        self._lock = asyncio.Lock()

    async def record(self, user: str, drone: str, action: str, result: str = "SUCCESS"):
        entry = {
            "time": time.strftime("%H:%M:%S"),
            "user": user,
            "drone": drone,
            "action": action,
            "result": result,
        }
        async with self._lock:
            self._entries.insert(0, entry)
            self._entries = self._entries[: self._max_len]
        return entry

    def list(self) -> List[dict]:
        return list(self._entries)


class StateStore:
    """Single process-wide instance created in app/main.py's lifespan."""

    def __init__(self):
        self.mode = settings.MODE
        self.drones: Dict[str, DroneState] = {
            drone_id: DroneState(
                id=drone_id,
                role={"KDX-01": "Search", "KDX-02": "Search",
                      "KDX-03": "Communication Relay", "KDX-04": "Medical Supply"}[drone_id],
                isReal=drone_id in settings.REAL_DRONES,
            )
            for drone_id in settings.KNOWN_DRONES
        }
        self.alerts = AlertStore()
        self.audit = AuditLog()
        self.mission_status = {
            "droneId": "KDX-01",
            "running": False,
            "step": "IDLE",
            "startedAt": None,
            "error": None,
        }
        self.emergency_stop_active = False
        self.started_at = time.time()

    def get_drone(self, drone_id: str) -> Optional[DroneState]:
        return self.drones.get(drone_id)

    def status_snapshot(self) -> dict:
        return {
            "mode": self.mode,
            "uptimeSeconds": round(time.time() - self.started_at, 1),
            "emergencyStopActive": self.emergency_stop_active,
            "dronesOnline": sum(1 for d in self.drones.values() if d.status == "CONNECTED"),
            "dronesTotal": len(self.drones),
            "realDrones": settings.REAL_DRONES,
            "mission": self.mission_status,
        }


state = StateStore()
