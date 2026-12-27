import asyncio
import logging
import time
from contextlib import asynccontextmanager
from typing import Any

import cv2
from fastapi import FastAPI, HTTPException
from fastapi.middleware.cors import CORSMiddleware
from fastapi.responses import StreamingResponse

from app.config import settings
from app.state import state
from app.link import SerialLink, SimulatedLink
from app.mission import MissionController
from app.websocket_manager import manager
from app.navigation.camera import LaptopCamera, CameraError, open_camera_async
from app.navigation.visual_odometry import VisualOdometry
from app import runtime

from app.routers import status, drone, mission, emergency, alerts, audit, ws


logging.basicConfig(
    level=logging.INFO,
    format="%(asctime)s %(levelname)s %(name)s: %(message)s",
)

log = logging.getLogger("kadrax.main")


# ============================================================================
# CURRENT PROTOTYPE DRONE
# ============================================================================
#
# IMPORTANT:
# This is used ONLY for the current prototype's drone communication,
# mission controller and telemetry.
#
# It is NOT used as the camera architecture.
#
# Camera connections are handled by DroneCameraRegistry below.
#
PROTOTYPE_DRONE_ID = "KDX-01"


# ============================================================================
# MULTI-DRONE CAMERA REGISTRY
# ============================================================================

class DroneCameraRegistry:
    """
    Dynamic registry for physical cameras.

    Cameras are stored independently by:

        drone_id
        sensor

    Example:

        KDX-01 / rgb
        KDX-01 / thermal
        KDX-02 / rgb
        KDX-02 / thermal
        KDX-03 / rgb

    Only cameras that are actually registered are opened.

    No fake/synthetic camera feeds are created.
    """

    def __init__(self):
        self.cameras: dict[str, dict[str, Any]] = {}

    def register(
        self,
        drone_id: str,
        sensor: str,
        source: Any,
    ):
        drone_id = drone_id.upper().strip()
        sensor = sensor.lower().strip()

        if sensor not in ("rgb", "thermal"):
            raise ValueError(
                "Sensor must be 'rgb' or 'thermal'"
            )

        self.cameras.setdefault(drone_id, {})

        self.cameras[drone_id][sensor] = source

        log.info(
            "Camera registered: drone=%s sensor=%s source=%s",
            drone_id,
            sensor,
            source,
        )

    def unregister(
        self,
        drone_id: str,
        sensor: str,
    ):
        drone_id = drone_id.upper().strip()
        sensor = sensor.lower().strip()

        if drone_id in self.cameras:
            self.cameras[drone_id].pop(
                sensor,
                None,
            )

    def get(
        self,
        drone_id: str,
        sensor: str,
    ):
        return self.cameras.get(
            drone_id.upper().strip(),
            {},
        ).get(
            sensor.lower().strip()
        )

    def has(
        self,
        drone_id: str,
        sensor: str,
    ) -> bool:
        return self.get(
            drone_id,
            sensor,
        ) is not None

    def drones(self):
        return list(self.cameras.keys())


# ============================================================================
# CAMERA REGISTRY INSTANCE
# ============================================================================

camera_registry = DroneCameraRegistry()


# ============================================================================
# CURRENT PHYSICAL CAMERA
# ============================================================================
#
# At this moment you have one real camera connected to the laptop.
#
# settings.CAMERA_INDEX is normally 0.
#
# This registers it as:
#
#     KDX-01 / RGB
#
# Nothing else is registered.
#
# Therefore:
#
#     KDX-01 RGB       -> REAL CAMERA
#     KDX-01 THERMAL   -> NO LIVE FEED
#     KDX-01 FUSED     -> NO FUSED FEED
#     KDX-02 RGB       -> NO LIVE FEED
#     KDX-03 RGB       -> NO LIVE FEED
#     KDX-04 RGB       -> NO LIVE FEED
#
camera_registry.register(
    "KDX-01",
    "rgb",
    settings.CAMERA_INDEX,
)


# ============================================================================
# NAVIGATION SERVICE
# ============================================================================

class NavigationService:
    """
    Multi-drone camera and visual-navigation service.

    Each drone can have independent physical:

        RGB
        THERMAL

    FUSED is generated from the RGB + THERMAL frames belonging
    to the SAME drone.

    There is no fake video.

    Visual odometry uses the RGB camera of each drone that has
    an RGB camera registered.
    """

    SENSOR_TYPES = (
        "RGB",
        "THERMAL",
        "FUSED",
    )

    PHYSICAL_SENSORS = (
        "RGB",
        "THERMAL",
    )

    def __init__(self):
        # Physical camera objects.
        #
        # Key:
        #     (drone_id, sensor)
        #
        # Example:
        #     ("KDX-01", "RGB")
        #
        self.cameras: dict[
            tuple[str, str],
            LaptopCamera | None,
        ] = {}

        # Latest raw frames.
        self.latest_frames: dict[
            tuple[str, str],
            Any,
        ] = {}

        # Latest JPEG frames used by the MJPEG endpoints.
        self.latest_jpegs: dict[
            tuple[str, str],
            bytes,
        ] = {}

        # Camera errors.
        self.camera_errors: dict[
            tuple[str, str],
            str | None,
        ] = {}

        # One visual-odometry object per drone.
        self.vo_by_drone: dict[
            str,
            VisualOdometry,
        ] = {}

        self._task: asyncio.Task | None = None
        self._running = False

    # ------------------------------------------------------------------------
    # CAMERA REGISTRATION
    # ------------------------------------------------------------------------

    def register_camera(
        self,
        drone_id: str,
        sensor: str,
        source: Any,
    ):
        """
        Register one physical camera.

        Example:

            register_camera(
                "KDX-02",
                "RGB",
                1
            )
        """

        drone_id = drone_id.upper().strip()
        sensor = sensor.upper().strip()

        if sensor not in self.PHYSICAL_SENSORS:
            raise ValueError(
                "Physical sensor must be RGB or THERMAL"
            )

        camera_registry.register(
            drone_id,
            sensor.lower(),
            source,
        )

        key = (
            drone_id,
            sensor,
        )

        # Close an old camera if this source is being replaced.
        old_camera = self.cameras.get(key)

        if old_camera:
            old_camera.close()

        self.cameras[key] = None
        self.camera_errors[key] = None

        # Create visual odometry for an RGB camera.
        if sensor == "RGB":
            self._ensure_visual_odometry(
                drone_id
            )

        log.info(
            "Navigation camera registered: %s / %s / %s",
            drone_id,
            sensor,
            source,
        )

    def unregister_camera(
        self,
        drone_id: str,
        sensor: str,
    ):
        drone_id = drone_id.upper().strip()
        sensor = sensor.upper().strip()

        key = (
            drone_id,
            sensor,
        )

        camera = self.cameras.get(key)

        if camera:
            camera.close()

        self.cameras.pop(
            key,
            None,
        )

        self.camera_errors.pop(
            key,
            None,
        )

        self.latest_frames.pop(
            key,
            None,
        )

        self.latest_jpegs.pop(
            key,
            None,
        )

        camera_registry.unregister(
            drone_id,
            sensor.lower(),
        )

        # If the thermal camera is removed, FUSED must disappear too.
        self.latest_jpegs.pop(
            (drone_id, "FUSED"),
            None,
        )

    # ------------------------------------------------------------------------
    # VISUAL ODOMETRY
    # ------------------------------------------------------------------------

    def _ensure_visual_odometry(
        self,
        drone_id: str,
    ):
        if drone_id in self.vo_by_drone:
            return

        self.vo_by_drone[drone_id] = VisualOdometry(
            settings.CAMERA_WIDTH,
            settings.CAMERA_HEIGHT,
            settings.ORB_FEATURES,
            settings.ORB_MIN_MATCHES,
        )

    # ------------------------------------------------------------------------
    # START / STOP
    # ------------------------------------------------------------------------

    async def start(self):
        self._running = True

        # Create VO for all currently registered RGB cameras.
        for drone_id in camera_registry.drones():
            if camera_registry.has(
                drone_id,
                "rgb",
            ):
                self._ensure_visual_odometry(
                    drone_id
                )

        self._task = asyncio.create_task(
            self._run_loop()
        )

        log.info(
            "Multi-drone NavigationService started"
        )

    async def stop(self):
        self._running = False

        if self._task:
            self._task.cancel()
            self._task = None

        for camera in self.cameras.values():
            if camera:
                await asyncio.to_thread(
                    camera.close
                )

        self.cameras.clear()

        log.info(
            "Multi-drone NavigationService stopped"
        )

    # ------------------------------------------------------------------------
    # RESET VISUAL ODOMETRY
    # ------------------------------------------------------------------------

    def reset(
        self,
        drone_id: str = PROTOTYPE_DRONE_ID,
    ):
        drone_id = drone_id.upper().strip()

        vo = self.vo_by_drone.get(
            drone_id
        )

        if vo:
            vo.reset()

    # ------------------------------------------------------------------------
    # OPEN CAMERA IF REQUIRED
    # ------------------------------------------------------------------------

    async def _ensure_camera(
        self,
        drone_id: str,
        sensor: str,
    ):
        drone_id = drone_id.upper().strip()
        sensor = sensor.upper().strip()

        key = (
            drone_id,
            sensor,
        )

        # Already open.
        camera = self.cameras.get(key)

        if camera and camera.is_open:
            return

        # Get physical camera source from registry.
        source = camera_registry.get(
            drone_id,
            sensor.lower(),
        )

        # No camera registered.
        if source is None:
            self.camera_errors[key] = (
                "NO LIVE FEED"
            )
            return

        try:
            camera = await open_camera_async(
                source,
                settings.CAMERA_WIDTH,
                settings.CAMERA_HEIGHT,
            )

            self.cameras[key] = camera
            self.camera_errors[key] = None

            log.info(
                "Physical camera opened: %s / %s / source=%s",
                drone_id,
                sensor,
                source,
            )

        except CameraError as e:
            self.cameras[key] = None
            self.camera_errors[key] = str(e)

            log.warning(
                "Camera unavailable: %s / %s / %s",
                drone_id,
                sensor,
                e,
            )

    # ------------------------------------------------------------------------
    # CAPTURE ONE CAMERA
    # ------------------------------------------------------------------------

    async def _capture_camera(
        self,
        drone_id: str,
        sensor: str,
    ):
        drone_id = drone_id.upper().strip()
        sensor = sensor.upper().strip()

        key = (
            drone_id,
            sensor,
        )

        await self._ensure_camera(
            drone_id,
            sensor,
        )

        camera = self.cameras.get(
            key
        )

        if not camera or not camera.is_open:
            return None

        try:
            frame = await asyncio.to_thread(
                camera.read
            )

            self.latest_frames[key] = frame

            ok, buffer = cv2.imencode(
                ".jpg",
                frame,
            )

            if ok:
                self.latest_jpegs[key] = (
                    buffer.tobytes()
                )

            self.camera_errors[key] = None

            return frame

        except CameraError as e:
            self.camera_errors[key] = str(e)

            log.warning(
                "Camera read failed: %s / %s / %s",
                drone_id,
                sensor,
                e,
            )

            try:
                camera.close()
            except Exception:
                pass

            self.cameras[key] = None

            return None

    # ------------------------------------------------------------------------
    # CREATE FUSED IMAGE
    # ------------------------------------------------------------------------

    def _create_fused_frame(
        self,
        drone_id: str,
    ):
        """
        Creates a simple RGB + thermal fused image.

        IMPORTANT:
        FUSED is created only if BOTH physical cameras
        belonging to the SAME drone have produced frames.
        """

        rgb = self.latest_frames.get(
            (
                drone_id,
                "RGB",
            )
        )

        thermal = self.latest_frames.get(
            (
                drone_id,
                "THERMAL",
            )
        )

        if rgb is None or thermal is None:
            return None

        try:
            thermal_resized = cv2.resize(
                thermal,
                (
                    rgb.shape[1],
                    rgb.shape[0],
                ),
            )

            # Thermal cameras may provide grayscale frames.
            if len(thermal_resized.shape) == 2:
                thermal_resized = cv2.cvtColor(
                    thermal_resized,
                    cv2.COLOR_GRAY2BGR,
                )

            # If thermal is 4-channel, convert it.
            if (
                len(thermal_resized.shape) == 3
                and thermal_resized.shape[2] == 4
            ):
                thermal_resized = cv2.cvtColor(
                    thermal_resized,
                    cv2.COLOR_BGRA2BGR,
                )

            # If RGB is grayscale, convert it.
            if len(rgb.shape) == 2:
                rgb = cv2.cvtColor(
                    rgb,
                    cv2.COLOR_GRAY2BGR,
                )

            fused = cv2.addWeighted(
                rgb,
                0.60,
                thermal_resized,
                0.40,
                0,
            )

            return fused

        except Exception as e:
            log.warning(
                "Could not create fused frame for %s: %s",
                drone_id,
                e,
            )

            return None

    # ------------------------------------------------------------------------
    # UPDATE FUSED FEED
    # ------------------------------------------------------------------------

    def _update_fused_feed(
        self,
        drone_id: str,
    ):
        fused = self._create_fused_frame(
            drone_id
        )

        if fused is None:
            # Remove an old fused frame if one of the
            # physical feeds is no longer available.
            self.latest_jpegs.pop(
                (
                    drone_id,
                    "FUSED",
                ),
                None,
            )
            return

        ok, buffer = cv2.imencode(
            ".jpg",
            fused,
        )

        if ok:
            self.latest_jpegs[
                (
                    drone_id,
                    "FUSED",
                )
            ] = buffer.tobytes()

    # ------------------------------------------------------------------------
    # MAIN CAMERA LOOP
    # ------------------------------------------------------------------------

    async def _run_loop(self):
        period = 1.0 / max(
            settings.NAV_PROCESSING_FPS,
            1.0,
        )

        while self._running:

            # Read the current dynamic camera registry.
            registered_drones = (
                camera_registry.drones()
            )

            for drone_id in registered_drones:

                # ------------------------------------------------------------
                # RGB + THERMAL
                # ------------------------------------------------------------

                for sensor in self.PHYSICAL_SENSORS:

                    if not camera_registry.has(
                        drone_id,
                        sensor.lower(),
                    ):
                        continue

                    frame = await self._capture_camera(
                        drone_id,
                        sensor,
                    )

                    # --------------------------------------------------------
                    # VISUAL ODOMETRY
                    # --------------------------------------------------------
                    #
                    # Only RGB is used for visual odometry.
                    #

                    if (
                        frame is not None
                        and sensor == "RGB"
                    ):
                        self._ensure_visual_odometry(
                            drone_id
                        )

                        vo = self.vo_by_drone.get(
                            drone_id
                        )

                        if vo:
                            try:
                                snapshot = vo.process(
                                    frame
                                )

                                snapshot[
                                    "droneId"
                                ] = drone_id

                                snapshot[
                                    "cameraError"
                                ] = None

                                # Keep the existing nav
                                # websocket behavior.
                                await manager.broadcast(
                                    "nav",
                                    snapshot,
                                )

                            except Exception as e:
                                log.warning(
                                    "Visual odometry error for %s: %s",
                                    drone_id,
                                    e,
                                )

                # ------------------------------------------------------------
                # FUSED
                # ------------------------------------------------------------

                self._update_fused_feed(
                    drone_id
                )

            await asyncio.sleep(
                period
            )

    # ------------------------------------------------------------------------
    # CAMERA STATUS
    # ------------------------------------------------------------------------

    def camera_status(self) -> dict:
        result = {}

        # Include all registered camera drones.
        for drone_id in camera_registry.drones():

            result[drone_id] = {}

            # ------------------------------------------------------------
            # RGB + THERMAL
            # ------------------------------------------------------------

            for sensor in self.PHYSICAL_SENSORS:

                key = (
                    drone_id,
                    sensor,
                )

                camera = self.cameras.get(
                    key
                )

                registered = camera_registry.has(
                    drone_id,
                    sensor.lower(),
                )

                result[drone_id][sensor] = {
                    "registered": registered,
                    "connected": bool(
                        camera
                        and camera.is_open
                    ),
                    "error": self.camera_errors.get(
                        key
                    ),
                }

            # ------------------------------------------------------------
            # FUSED
            # ------------------------------------------------------------

            fused_key = (
                drone_id,
                "FUSED",
            )

            fused_available = (
                fused_key in self.latest_jpegs
            )

            result[drone_id]["FUSED"] = {
                "registered": (
                    camera_registry.has(
                        drone_id,
                        "rgb",
                    )
                    and camera_registry.has(
                        drone_id,
                        "thermal",
                    )
                ),
                "connected": fused_available,
                "error": (
                    None
                    if fused_available
                    else "RGB + THERMAL REQUIRED"
                ),
            }

        return result

    # ------------------------------------------------------------------------
    # NAVIGATION ERROR
    # ------------------------------------------------------------------------

    def _error_payload(
        self,
        drone_id: str = PROTOTYPE_DRONE_ID,
    ) -> dict:

        camera_error = self.camera_errors.get(
            (
                drone_id,
                "RGB",
            )
        )

        return {
            "status": "CAMERA_ERROR",
            "droneId": drone_id,
            "cameraError": (
                camera_error
                or "Camera unavailable"
            ),
            "position": {
                "x": 0.0,
                "y": 0.0,
                "z": 0.0,
            },
            "distance": 0.0,
            "headingDeg": None,
            "numFeatures": 0,
            "numMatches": 0,
            "trajectory": [],
            "scale": (
                "relative_units_unscaled_monocular"
            ),
            "updatedAt": time.time(),
        }

    # ------------------------------------------------------------------------
    # NAVIGATION SNAPSHOT
    # ------------------------------------------------------------------------

    def snapshot(
        self,
        drone_id: str = PROTOTYPE_DRONE_ID,
    ) -> dict:

        drone_id = drone_id.upper().strip()

        vo = self.vo_by_drone.get(
            drone_id
        )

        if vo:
            return {
                **vo.snapshot(),
                "droneId": drone_id,
                "cameraError": self.camera_errors.get(
                    (
                        drone_id,
                        "RGB",
                    )
                ),
                "cameras": self.camera_status(),
            }

        return {
            **self._error_payload(
                drone_id
            ),
            "cameras": self.camera_status(),
        }


# ============================================================================
# NAVIGATION SERVICE INSTANCE
# ============================================================================

nav_service = NavigationService()


# ============================================================================
# CURRENT PROTOTYPE DRONE COMMUNICATION
# ============================================================================
#
# This remains single-drone because your current physical drone/serial
# prototype is KDX-01.
#
# This section is NOT responsible for camera feeds.
#

async def _setup_prototype_drone():
    """
    Wires exactly one current prototype drone link for KDX-01.

    Camera architecture is independent of this.
    """

    if settings.MODE == "HARDWARE":
        link = SerialLink(
            PROTOTYPE_DRONE_ID,
            settings.SERIAL_PORT,
            settings.SERIAL_BAUD,
        )
    else:
        link = SimulatedLink(
            PROTOTYPE_DRONE_ID
        )

    mission_ctrl = MissionController(
        PROTOTYPE_DRONE_ID,
        link,
    )

    link.on_telemetry = (
        mission_ctrl.ingest_telemetry
    )

    link.on_heartbeat_lost = (
        mission_ctrl.on_heartbeat_lost
    )

    link.on_packet_error = (
        mission_ctrl.on_packet_error
    )

    await link.start()

    runtime.links[
        PROTOTYPE_DRONE_ID
    ] = link

    runtime.missions[
        PROTOTYPE_DRONE_ID
    ] = mission_ctrl

    drone_state = state.get_drone(
        PROTOTYPE_DRONE_ID
    )

    drone_state.status = (
        "CONNECTED"
        if settings.MODE == "SIMULATION"
        else "DISCONNECTED"
    )

    log.info(
        "KADRAX backend started in %s mode for %s",
        settings.MODE,
        PROTOTYPE_DRONE_ID,
    )


async def _teardown_prototype_drone():

    link = runtime.links.get(
        PROTOTYPE_DRONE_ID
    )

    if link:
        await link.stop()


# ============================================================================
# FASTAPI LIFESPAN
# ============================================================================

@asynccontextmanager
async def lifespan(app: FastAPI):

    await _setup_prototype_drone()

    # Navigation/camera service starts locally.
    # It does not depend on the GCS frontend.
    await nav_service.start()

    yield

    await nav_service.stop()

    await _teardown_prototype_drone()


# ============================================================================
# FASTAPI APPLICATION
# ============================================================================

app = FastAPI(
    title="KADRAX GCS Backend",
    description=(
        "Mission-management, telemetry and "
        "multi-drone camera backend for the "
        "KADRAX prototype."
    ),
    version="0.1.0",
    lifespan=lifespan,
)


# ============================================================================
# CORS
# ============================================================================

app.add_middleware(
    CORSMiddleware,
    allow_origins=settings.CORS_ORIGINS,
    allow_credentials=True,
    allow_methods=["*"],
    allow_headers=["*"],
)


# ============================================================================
# ROUTERS
# ============================================================================

app.include_router(
    status.router
)

app.include_router(
    drone.router
)

app.include_router(
    mission.router
)

app.include_router(
    emergency.router
)

app.include_router(
    alerts.router
)

app.include_router(
    audit.router
)

app.include_router(
    ws.router
)


# ============================================================================
# ROOT
# ============================================================================

@app.get("/")
async def root():
    return {
        "name": "KADRAX GCS Backend",
        "mode": settings.MODE,
        "docs": "/docs",
        "websocket": "/ws/telemetry",

        # New multi-drone camera API.
        "navVideoFeed": (
            "/nav/video_feed/{drone_id}/{sensor}"
        ),

        # Camera registration/status APIs.
        "cameraRegister": (
            "/nav/cameras/register"
        ),

        "cameraStatus": (
            "/nav/cameras/status"
        ),
    }


# ============================================================================
# MJPEG GENERATOR
# ============================================================================

async def _mjpeg_generator(
    drone_id: str,
    sensor: str,
):
    """
    Streams the latest JPEG for exactly one:

        drone + sensor

    """

    boundary = b"--frame"

    period = 1.0 / max(
        settings.NAV_PROCESSING_FPS,
        1.0,
    )

    key = (
        drone_id,
        sensor,
    )

    while True:

        latest = nav_service.latest_jpegs.get(
            key
        )

        if latest is not None:

            yield (
                boundary
                + b"\r\n"
                b"Content-Type: image/jpeg\r\n\r\n"
                + latest
                + b"\r\n"
            )

        await asyncio.sleep(
            period
        )


# ============================================================================
# MULTI-DRONE VIDEO FEED
# ============================================================================

@app.get(
    "/nav/video_feed/{drone_id}/{sensor}"
)
async def nav_video_feed(
    drone_id: str,
    sensor: str,
):
    """
    Returns the real camera feed belonging to
    exactly one drone and one sensor.

    Examples:

        /nav/video_feed/KDX-01/RGB

        /nav/video_feed/KDX-01/THERMAL

        /nav/video_feed/KDX-01/FUSED

        /nav/video_feed/KDX-02/RGB

        /nav/video_feed/KDX-03/THERMAL
    """

    drone_id = drone_id.upper().strip()
    sensor = sensor.upper().strip()

    if sensor not in nav_service.SENSOR_TYPES:
        raise HTTPException(
            status_code=400,
            detail=(
                "Sensor must be "
                "RGB, THERMAL or FUSED"
            ),
        )

    key = (
        drone_id,
        sensor,
    )

    # No actual video available.
    if key not in nav_service.latest_jpegs:

        error = nav_service.camera_errors.get(
            key
        )

        if sensor == "FUSED":
            detail = (
                error
                or "RGB + THERMAL REQUIRED"
            )
        else:
            detail = (
                error
                or "NO LIVE FEED"
            )

        raise HTTPException(
            status_code=503,
            detail=detail,
        )

    return StreamingResponse(
        _mjpeg_generator(
            drone_id,
            sensor,
        ),
        media_type=(
            "multipart/x-mixed-replace; "
            "boundary=frame"
        ),
    )


# ============================================================================
# REGISTER PHYSICAL CAMERA
# ============================================================================

@app.post(
    "/nav/cameras/register"
)
async def register_nav_camera(
    payload: dict,
):
    """
    Register a physical camera dynamically.

    Example:

    {
        "droneId": "KDX-02",
        "sensor": "RGB",
        "source": 1
    }

    source can be an OpenCV camera index.

    For example:

        0 = first camera
        1 = second camera
        2 = third camera
    """

    drone_id = str(
        payload.get(
            "droneId",
            "",
        )
    ).upper().strip()

    sensor = str(
        payload.get(
            "sensor",
            "",
        )
    ).upper().strip()

    source = payload.get(
        "source"
    )

    if not drone_id:
        raise HTTPException(
            status_code=400,
            detail="droneId is required",
        )

    if sensor not in (
        "RGB",
        "THERMAL",
    ):
        raise HTTPException(
            status_code=400,
            detail=(
                "sensor must be "
                "RGB or THERMAL"
            ),
        )

    if source is None:
        raise HTTPException(
            status_code=400,
            detail="source is required",
        )

    # Convert camera index strings such as "1"
    # into integer 1.
    if (
        isinstance(source, str)
        and source.strip().isdigit()
    ):
        source = int(
            source.strip()
        )

    try:
        nav_service.register_camera(
            drone_id,
            sensor,
            source,
        )

    except ValueError as e:
        raise HTTPException(
            status_code=400,
            detail=str(e),
        )

    return {
        "status": "REGISTERED",
        "droneId": drone_id,
        "sensor": sensor,
        "source": source,
    }


# ============================================================================
# CAMERA STATUS
# ============================================================================

@app.get(
    "/nav/cameras/status"
)
async def nav_camera_status():
    return {
        "cameras": nav_service.camera_status()
    }


# ============================================================================
# NAVIGATION RESET
# ============================================================================

@app.post(
    "/nav/reset"
)
async def nav_reset():

    nav_service.reset(
        PROTOTYPE_DRONE_ID
    )

    return {
        "status": "RESET",
        "snapshot": nav_service.snapshot(
            PROTOTYPE_DRONE_ID
        ),
    }


# ============================================================================
# NAVIGATION STATUS
# ============================================================================

@app.get(
    "/nav/status"
)
async def nav_status():

    return nav_service.snapshot(
        PROTOTYPE_DRONE_ID
    )