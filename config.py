"""
KADRAX backend configuration.

All values are read from environment variables (see .env.example).
Kept as a plain class (not pydantic) so it has zero dependency on
pydantic-settings and works the same on pydantic v1 or v2 installs.
"""
import os
from dotenv import load_dotenv

load_dotenv()


def _bool(name: str, default: bool) -> bool:
    val = os.getenv(name)
    if val is None:
        return default
    return val.strip().lower() in ("1", "true", "yes", "on")


def _float(name: str, default: float) -> float:
    val = os.getenv(name)
    return float(val) if val not in (None, "") else default


def _int(name: str, default: int) -> int:
    val = os.getenv(name)
    return int(val) if val not in (None, "") else default


class Settings:
    # SIMULATION -> synthetic telemetry, no serial port opened, no real commands sent.
    # HARDWARE   -> real Arduino Nano over serial; no telemetry is ever fabricated.
    MODE: str = os.getenv("MODE", "SIMULATION").strip().upper()

    # Serial link to the Arduino Nano (only used in HARDWARE mode)
    SERIAL_PORT: str = os.getenv("SERIAL_PORT", "/dev/ttyUSB0")
    SERIAL_BAUD: int = _int("SERIAL_BAUD", 115200)
    SERIAL_TIMEOUT_S: float = _float("SERIAL_TIMEOUT_S", 0.5)

    # Flight safety envelope
    MAX_ALTITUDE_M: float = _float("MAX_ALTITUDE_M", 10.0)
    FORWARD_DISTANCE_M: float = _float("FORWARD_DISTANCE_M", 10.0)
    MIN_BATTERY_PERCENT: float = _float("MIN_BATTERY_PERCENT", 25.0)
    CRITICAL_BATTERY_PERCENT: float = _float("CRITICAL_BATTERY_PERCENT", 15.0)

    # Link / liveness
    HEARTBEAT_TIMEOUT_S: float = _float("HEARTBEAT_TIMEOUT_S", 3.0)
    COMMAND_ACK_TIMEOUT_S: float = _float("COMMAND_ACK_TIMEOUT_S", 2.0)
    MOVEMENT_TIMEOUT_S: float = _float("MOVEMENT_TIMEOUT_S", 20.0)

    # Only these drone IDs are recognized in this prototype (KDX-01 is the only real one)
    KNOWN_DRONES = ["KDX-01", "KDX-02", "KDX-03", "KDX-04"]
    REAL_DRONES = ["KDX-01"]  # drones with an actual serial/hardware link

    # CORS - the React dev server / Claude artifact preview origin(s)
    CORS_ORIGINS = os.getenv("CORS_ORIGINS", "*").split(",")

    # Simple header-based auth for this prototype (see app/security.py)
    REQUIRE_AUTH_HEADERS: bool = _bool("REQUIRE_AUTH_HEADERS", True)

    # ---- GPS-denied visual navigation (real laptop webcam + OpenCV ORB VO) ----
    # CAMERA_INDEX is the OpenCV device index for the local laptop webcam
    # (0 is almost always the built-in camera). This never points at a
    # network address — visual navigation is local-only by design.
    CAMERA_INDEX: int = _int("CAMERA_INDEX", 0)
    CAMERA_WIDTH: int = _int("CAMERA_WIDTH", 640)
    CAMERA_HEIGHT: int = _int("CAMERA_HEIGHT", 480)
    # How many frames per second the ORB/visual-odometry pipeline processes.
    # The camera can capture faster than this; NAV_PROCESSING_FPS just caps
    # CPU load on the onboard computer.
    NAV_PROCESSING_FPS: float = _float("NAV_PROCESSING_FPS", 10.0)
    # ORB feature count and the minimum matched features required before a
    # frame-to-frame motion estimate is trusted (below this -> INSUFFICIENT
    # VISUAL FEATURES rather than a fabricated/guessed pose).
    ORB_FEATURES: int = _int("ORB_FEATURES", 1000)
    ORB_MIN_MATCHES: int = _int("ORB_MIN_MATCHES", 15)


settings = Settings()
