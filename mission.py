"""
MissionController implements exactly one autonomous demonstration:

  IDLE -> SAFETY_CHECK -> ARMING -> TAKEOFF -> ASCENDING -> MOVING_FORWARD
        -> HOVER -> MOVING_BACKWARD -> LANDING -> DISARMING -> COMPLETE

It only ever sends discrete high-level commands through a DroneLink and
reacts to telemetry it receives back. It never computes motor PWM and it
never assumes a fixed command duration equals a fixed distance — forward/
backward legs are ended based on the `distanceM` field the Arduino reports
from its own distance-feedback sensor, with a hard timeout as a fallback
safety net if that feedback stalls.
"""
import asyncio
import time
import logging
from typing import Optional

from app.config import settings
from app.models import Command
from app.state import state
from app.websocket_manager import manager
from app.link import DroneLink

log = logging.getLogger("kadrax.mission")


class MissionAbort(Exception):
    pass


class MissionController:
    def __init__(self, drone_id: str, link: DroneLink):
        self.drone_id = drone_id
        self.link = link
        self.abort_event = asyncio.Event()
        self.abort_reason: Optional[str] = None
        self.task: Optional[asyncio.Task] = None
        self.latest_telemetry: dict = {}

    # ---- wired up as link.on_telemetry in main.py ----
    async def ingest_telemetry(self, telem: dict):
        self.latest_telemetry = telem
        drone = state.get_drone(self.drone_id)
        if drone is None:
            return
        drone.status = "CONNECTED"
        drone.battery = telem.get("battery", drone.battery)
        drone.altitude = telem.get("altitude", drone.altitude)
        drone.speed = telem.get("speed", drone.speed)
        drone.heading = telem.get("heading", drone.heading)
        drone.signal = telem.get("signal", drone.signal)
        drone.packetLoss = telem.get("packetLoss", drone.packetLoss)
        if telem.get("missionState"):
            drone.missionState = telem["missionState"]
        if telem.get("temperature") is not None:
            drone.temp = telem["temperature"]
        drone.lastTelemetryAt = time.time()
        drone.lastHeartbeatAt = time.time()

        await manager.broadcast("telemetry", drone.to_frontend_dict())
        await self._safety_check(telem)

    async def _safety_check(self, telem: dict):
        if state.emergency_stop_active:
            self._trigger_abort("Emergency stop active")
            return
        if telem.get("altitude", 0) > settings.MAX_ALTITUDE_M + 0.5:
            await state.alerts.push("CRITICAL", f"{self.drone_id} exceeded altitude safety limit.")
            self._trigger_abort("Altitude safety limit exceeded")
            return
        if telem.get("imu") == "FAIL":
            await state.alerts.push("CRITICAL", f"{self.drone_id} IMU failure reported.")
            self._trigger_abort("IMU failure")
            return
        if telem.get("altitudeSensor") == "FAIL":
            await state.alerts.push("CRITICAL", f"{self.drone_id} altitude sensor failure reported.")
            self._trigger_abort("Altitude sensor failure")
            return
        if telem.get("battery", 100) <= settings.CRITICAL_BATTERY_PERCENT:
            await state.alerts.push("CRITICAL", f"{self.drone_id} battery below emergency threshold.")
            self._trigger_abort("Critical battery")
            return

    def _trigger_abort(self, reason: str):
        if not self.abort_event.is_set():
            self.abort_reason = reason
            self.abort_event.set()

    # ---- wired up as link.on_heartbeat_lost in main.py ----
    async def on_heartbeat_lost(self):
        await state.alerts.push("SAFETY", f"{self.drone_id} heartbeat lost — communication unavailable.")
        drone = state.get_drone(self.drone_id)
        if drone:
            drone.status = "DISCONNECTED"
            await manager.broadcast("telemetry", drone.to_frontend_dict())
        # A lost link must never be followed by further movement commands.
        self._trigger_abort("Heartbeat lost")

    async def on_packet_error(self, reason: str):
        await state.alerts.push("WARNING", f"{self.drone_id} received a corrupt packet ({reason}) — discarded.")

    # ------------------------------------------------------------------
    async def start_mission(self, user: str, target_altitude_m: float, forward_distance_m: float):
        if self.task and not self.task.done():
            raise RuntimeError("Mission already running")
        self.abort_event.clear()
        self.abort_reason = None
        state.mission_status["error"] = None
        target_altitude_m = min(target_altitude_m, settings.MAX_ALTITUDE_M)
        self.task = asyncio.create_task(self._run(user, target_altitude_m, forward_distance_m))
        return self.task

    async def stop_mission(self, user: str, reason: str):
        self._trigger_abort(reason)
        await state.audit.record(user, self.drone_id, f"Requested mission stop ({reason})", "SUCCESS")

    async def _set_step(self, step: str):
        state.mission_status.update({"droneId": self.drone_id, "step": step, "running": step not in ("COMPLETE", "ABORTED", "IDLE")})
        drone = state.get_drone(self.drone_id)
        if drone:
            drone.missionState = step
            await manager.broadcast("telemetry", drone.to_frontend_dict())
        await manager.broadcast("mission", state.mission_status)

    async def _send(self, command: Command, user: str, params: Optional[dict] = None):
        if self.abort_event.is_set():
            raise MissionAbort(self.abort_reason or "Aborted")
        ack = await self.link.send_command(command, params=params)
        result = "SUCCESS" if ack.get("status") == "ACCEPTED" else "FAILURE"
        await state.audit.record(user, self.drone_id, f"Sent {command.value}", result)
        if result != "SUCCESS":
            raise MissionAbort(f"{command.value} not accepted by drone (status={ack.get('status')})")
        return ack

    async def _wait_for(self, predicate, timeout_s: float, abort_msg: str):
        start = time.monotonic()
        while True:
            if self.abort_event.is_set():
                raise MissionAbort(self.abort_reason or "Aborted")
            if predicate(self.latest_telemetry):
                return
            if time.monotonic() - start > timeout_s:
                await state.alerts.push("CRITICAL", f"{self.drone_id}: {abort_msg} (timeout)")
                raise MissionAbort(f"{abort_msg} (timeout)")
            await asyncio.sleep(0.15)

    async def _preflight_checks(self, drone):
        if drone.status != "CONNECTED" or drone.lastHeartbeatAt == 0:
            raise MissionAbort("Drone not connected")
        if time.time() - drone.lastHeartbeatAt > settings.HEARTBEAT_TIMEOUT_S:
            raise MissionAbort("Arduino heartbeat is not fresh")
        if self.latest_telemetry.get("altitudeSensor") != "OK":
            raise MissionAbort("Altitude sensor check failed")
        if self.latest_telemetry.get("imu") != "OK":
            raise MissionAbort("IMU check failed")
        if drone.battery < settings.MIN_BATTERY_PERCENT:
            raise MissionAbort(f"Battery below minimum required ({settings.MIN_BATTERY_PERCENT}%)")
        if state.emergency_stop_active:
            raise MissionAbort("Emergency stop is active")
        if drone.altitude >= 1.0:
            raise MissionAbort("Current altitude is not safe for takeoff")

    async def _run(self, user: str, target_altitude_m: float, forward_distance_m: float):
        drone = state.get_drone(self.drone_id)
        try:
            await self._set_step("SAFETY_CHECK")
            await self._preflight_checks(drone)

            await self._set_step("ARMING")
            await self._send(Command.ARM, user)
            drone.armed = True

            await self._set_step("TAKEOFF")
            await self._send(Command.TAKEOFF, user)

            await self._set_step("ASCENDING")
            await self._send(Command.ASCEND, user, {"targetAltitudeM": target_altitude_m})
            await self._wait_for(
                lambda t: t.get("altitude", 0) >= target_altitude_m - 0.3,
                timeout_s=25, abort_msg="Did not reach target altitude",
            )

            await self._set_step("MOVING_FORWARD")
            await self._send(Command.FORWARD, user, {"targetDistanceM": forward_distance_m})
            await self._wait_for(
                lambda t: t.get("distanceM", 0) >= forward_distance_m - 0.5,
                timeout_s=settings.MOVEMENT_TIMEOUT_S, abort_msg="Forward leg did not reach target distance",
            )

            await self._set_step("HOVER")
            await self._send(Command.STOP, user)
            await asyncio.sleep(1.0)

            await self._set_step("MOVING_BACKWARD")
            await self._send(Command.BACKWARD, user, {"targetDistanceM": forward_distance_m})
            await self._wait_for(
                lambda t: t.get("distanceM", 0) >= forward_distance_m - 0.5,
                timeout_s=settings.MOVEMENT_TIMEOUT_S, abort_msg="Return leg did not reach start position",
            )

            await self._set_step("LANDING")
            await self._send(Command.DESCEND, user)
            await self._send(Command.LAND, user)
            await self._wait_for(
                lambda t: t.get("altitude", 99) <= 0.2,
                timeout_s=25, abort_msg="Landing not confirmed",
            )

            await self._set_step("DISARMING")
            await self._send(Command.DISARM, user)
            drone.armed = False

            await self._set_step("COMPLETE")
            await state.alerts.push("INFORMATION", f"{self.drone_id} mission complete.")

        except MissionAbort as e:
            await self._abort_sequence(user, str(e))
        except Exception as e:
            log.exception("Unexpected mission error")
            await self._abort_sequence(user, f"Unexpected error: {e}")

    async def _abort_sequence(self, user: str, reason: str):
        await state.alerts.push("CRITICAL", f"{self.drone_id} mission aborted: {reason}")
        await state.audit.record(user, self.drone_id, f"Mission aborted: {reason}", "FAILURE")
        state.mission_status["error"] = reason
        await self._set_step("ABORTED")
        # Best-effort safe-landing attempt. This is not guaranteed to succeed
        # (e.g. if the link itself is down) — it is a fail-safe, not a promise.
        try:
            await self.link.send_command(Command.LAND, params=None)
            await self.link.send_command(Command.DISARM, params=None)
        except Exception:
            pass
        drone = state.get_drone(self.drone_id)
        if drone:
            drone.armed = False
            await manager.broadcast("telemetry", drone.to_frontend_dict())
