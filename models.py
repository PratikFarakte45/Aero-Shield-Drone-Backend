"""
Data models.

Two families of model live here:
1. Wire-protocol packets exchanged with the Arduino (COMMAND / ACK / TELEMETRY).
2. REST API request/response bodies used by the FastAPI routers.

Wire packets are plain dicts at the byte level (see app/protocol.py for the
CRC-wrapped serialize/deserialize functions) — the pydantic models below are
used for validation and for building the outgoing dict payloads.
"""
from enum import Enum
from typing import Optional, Literal
from pydantic import BaseModel, Field


class Command(str, Enum):
    ARM = "ARM"
    DISARM = "DISARM"
    START_MISSION = "START_MISSION"
    TAKEOFF = "TAKEOFF"
    ASCEND = "ASCEND"
    FORWARD = "FORWARD"
    STOP = "STOP"
    BACKWARD = "BACKWARD"
    DESCEND = "DESCEND"
    LAND = "LAND"
    EMERGENCY_STOP = "EMERGENCY_STOP"
    STATUS = "STATUS"


class Role(str, Enum):
    OBSERVER = "Observer"
    OPERATOR = "Operator"
    COMMANDER = "Commander"
    ADMINISTRATOR = "Administrator"


# Roles allowed to issue flight commands / start-stop missions (Observer is view-only)
FLIGHT_ROLES = {Role.OPERATOR, Role.COMMANDER, Role.ADMINISTRATOR}
# Roles allowed to hit emergency stop (kept identical to FLIGHT_ROLES, but named
# separately since safety-relevant permissions should never be silently coupled
# to a general-purpose set if the two ever need to diverge).
EMERGENCY_ROLES = {Role.OPERATOR, Role.COMMANDER, Role.ADMINISTRATOR}
ADMIN_ROLES = {Role.ADMINISTRATOR}


class CommandPacket(BaseModel):
    device: str
    type: Literal["COMMAND"] = "COMMAND"
    seq: int
    command: Command
    params: Optional[dict] = None
    timestamp: float


class AckPacket(BaseModel):
    device: str
    type: Literal["ACK"] = "ACK"
    seq: int
    command: str
    status: Literal["ACCEPTED", "REJECTED", "TIMEOUT"]
    reason: Optional[str] = None


class TelemetryPacket(BaseModel):
    device: str
    type: Literal["TELEMETRY"] = "TELEMETRY"
    battery: float
    altitude: float
    speed: float = 0.0
    heading: float = 0.0
    missionState: str = "IDLE"
    signal: float = -50.0
    packetLoss: float = 0.0
    imu: Literal["OK", "FAIL", "UNKNOWN"] = "UNKNOWN"
    altitudeSensor: Literal["OK", "FAIL", "UNKNOWN"] = "UNKNOWN"
    distanceM: float = 0.0          # cumulative distance for the *current* movement leg
    temperature: Optional[float] = None
    timestamp: Optional[float] = None


# ---------------------------- REST request/response bodies ----------------------------

class Actor(BaseModel):
    """Identifies who is making the request, for the audit log + role check."""
    user: str = "Operator"
    role: Role = Role.OPERATOR


class DroneCommandRequest(Actor):
    command: Command
    params: Optional[dict] = None


class MissionStartRequest(Actor):
    target_altitude_m: Optional[float] = None   # clamped server-side to MAX_ALTITUDE_M
    forward_distance_m: Optional[float] = None  # clamped server-side


class MissionStopRequest(Actor):
    reason: Optional[str] = "Operator requested stop"


class EmergencyStopRequest(Actor):
    reason: Optional[str] = "Emergency stop triggered"


class ModeChangeRequest(Actor):
    mode: Literal["SIMULATION", "HARDWARE"]
