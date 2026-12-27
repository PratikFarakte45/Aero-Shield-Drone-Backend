"""
DroneLink is the boundary between "high-level mission logic" (app/mission.py)
and "how bytes actually reach the vehicle" (serial to a real Arduino, or a
synthetic model in SIMULATION mode). MissionController only ever talks to
this interface, so the same FSM code runs unmodified in both modes.

IMPORTANT: this layer sends discrete high-level commands (ARM, ASCEND,
FORWARD, ...) and reports telemetry. It does not compute motor PWM or
attempt stabilization — that responsibility stays entirely on the Arduino /
flight-control layer, per the project's safety boundary.
"""
import asyncio
import time
import logging
from typing import Optional, Callable, Awaitable

from app.config import settings
from app.models import Command
from app.protocol import encode_packet, decode_packet, PacketIntegrityError

log = logging.getLogger("kadrax.link")


class DroneLink:
    def __init__(self, drone_id: str):
        self.drone_id = drone_id
        self.seq = 0
        self.pending_acks: dict[int, "asyncio.Future"] = {}
        self.on_telemetry: Optional[Callable[[dict], Awaitable[None]]] = None
        self.on_heartbeat_lost: Optional[Callable[[], Awaitable[None]]] = None
        self.on_packet_error: Optional[Callable[[str], Awaitable[None]]] = None
        self.last_rx_at: float = 0.0
        self._heartbeat_fired = False
        self._heartbeat_task: Optional[asyncio.Task] = None
        self._keepalive_task: Optional[asyncio.Task] = None
        self._running = False

    def _next_seq(self) -> int:
        self.seq += 1
        return self.seq

    async def start(self):
        self._running = True
        self._heartbeat_task = asyncio.create_task(self._heartbeat_watch())
        # The Nano safety layer expects a fresh inbound packet from the backend.
        # Keep the command link alive during long flight legs without changing
        # the flight state: STATUS is intentionally side-effect free.
        self._keepalive_task = asyncio.create_task(self._keepalive_loop())

    async def stop(self):
        self._running = False
        if self._heartbeat_task:
            self._heartbeat_task.cancel()
        if self._keepalive_task:
            self._keepalive_task.cancel()

    async def _keepalive_loop(self):
        while self._running:
            await asyncio.sleep(max(0.5, settings.HEARTBEAT_TIMEOUT_S / 3.0))
            try:
                # STATUS refreshes the Nano communication watchdog and is not a
                # movement command. A missing ACK is handled by send_command.
                await self.send_command(Command.STATUS)
            except asyncio.CancelledError:
                break
            except Exception as exc:
                log.warning("Keepalive failed for %s: %s", self.drone_id, exc)

    async def _heartbeat_watch(self):
        while self._running:
            await asyncio.sleep(0.5)
            if self.last_rx_at == 0.0:
                continue
            stale = (time.time() - self.last_rx_at) > settings.HEARTBEAT_TIMEOUT_S
            if stale and not self._heartbeat_fired:
                self._heartbeat_fired = True
                if self.on_heartbeat_lost:
                    await self.on_heartbeat_lost()

    async def _dispatch(self, packet: dict):
        self.last_rx_at = time.time()
        self._heartbeat_fired = False
        ptype = packet.get("type")
        if ptype == "ACK":
            fut = self.pending_acks.pop(packet.get("seq"), None)
            if fut and not fut.done():
                fut.set_result(packet)
        elif ptype == "TELEMETRY":
            if self.on_telemetry:
                await self.on_telemetry(packet)

    async def send_command(self, command: Command, params: Optional[dict] = None) -> dict:
        seq = self._next_seq()
        cmd_value = command.value if hasattr(command, "value") else str(command)
        packet = {
            "device": self.drone_id,
            "type": "COMMAND",
            "seq": seq,
            "command": cmd_value,
            "params": params,
        }
        fut: asyncio.Future = asyncio.get_event_loop().create_future()
        self.pending_acks[seq] = fut
        await self._transmit(packet)
        try:
            return await asyncio.wait_for(fut, timeout=settings.COMMAND_ACK_TIMEOUT_S)
        except asyncio.TimeoutError:
            self.pending_acks.pop(seq, None)
            return {"device": self.drone_id, "type": "ACK", "seq": seq,
                    "command": cmd_value, "status": "TIMEOUT"}

    async def _transmit(self, packet: dict):
        raise NotImplementedError


class SerialLink(DroneLink):
    """Real hardware link: Arduino Nano over a serial/wireless-serial-bridge interface."""

    def __init__(self, drone_id: str, port: str, baud: int):
        super().__init__(drone_id)
        self.port = port
        self.baud = baud
        self._ser = None
        self._read_task: Optional[asyncio.Task] = None

    async def start(self):
        try:
            import serial  # pyserial — imported lazily so simulation mode never needs it installed
        except ImportError as e:
            raise RuntimeError(
                "pyserial is required for HARDWARE mode. Install with `pip install pyserial`."
            ) from e
        self._ser = serial.Serial(self.port, self.baud, timeout=settings.SERIAL_TIMEOUT_S)
        await super().start()
        self._read_task = asyncio.create_task(self._read_loop())
        log.info("SerialLink open on %s @ %d baud", self.port, self.baud)

    async def stop(self):
        await super().stop()
        if self._read_task:
            self._read_task.cancel()
        if self._ser:
            self._ser.close()

    async def _read_loop(self):
        while self._running:
            try:
                line = await asyncio.to_thread(self._ser.readline)
                if not line:
                    continue
                try:
                    packet = decode_packet(line)
                except PacketIntegrityError as e:
                    log.warning("Dropped corrupt packet: %s", e)
                    if self.on_packet_error:
                        await self.on_packet_error(str(e))
                    continue
                await self._dispatch(packet)
            except asyncio.CancelledError:
                break
            except Exception as e:
                log.error("Serial read error: %s", e)
                await asyncio.sleep(0.2)

    async def _transmit(self, packet: dict):
        frame = encode_packet(packet)
        await asyncio.to_thread(self._ser.write, frame)


class SimulatedLink(DroneLink):
    """
    Synthetic flight model used when MODE=SIMULATION. No serial port is ever
    opened and no bytes are ever sent to real hardware — this exists purely
    so the mission state machine and UI can be demonstrated/tested without
    the physical prototype attached.
    """

    def __init__(self, drone_id: str):
        super().__init__(drone_id)
        self.battery = 96.0
        self.altitude = 0.0
        self.speed = 0.0
        self.heading = 0.0
        self.distance = 0.0
        self.armed = False
        self.active = None  # current movement command, or None
        self.target_altitude = 0.0
        self.target_distance = 0.0
        self._sim_task: Optional[asyncio.Task] = None

    async def start(self):
        await super().start()
        self.last_rx_at = time.time()  # simulated link is "alive" immediately
        self._sim_task = asyncio.create_task(self._sim_loop())
        log.info("SimulatedLink active for %s (no hardware involved)", self.drone_id)

    async def stop(self):
        await super().stop()
        if self._sim_task:
            self._sim_task.cancel()

    async def _transmit(self, packet: dict):
        # Simulate short radio/processing latency, then ACK + apply the command
        # to the internal flight model. No bytes leave this process.
        await asyncio.sleep(0.05)
        cmd = packet["command"]
        params = packet.get("params") or {}
        if cmd == "ARM":
            self.armed = True
        elif cmd == "DISARM":
            self.armed = False
            self.active = None
        elif cmd == "TAKEOFF":
            self.active = None
        elif cmd == "ASCEND":
            self.target_altitude = min(params.get("targetAltitudeM", settings.MAX_ALTITUDE_M), settings.MAX_ALTITUDE_M)
            self.active = "ASCEND"
        elif cmd == "FORWARD":
            self.target_distance = params.get("targetDistanceM", settings.FORWARD_DISTANCE_M)
            self.distance = 0.0
            self.active = "FORWARD"
        elif cmd == "STOP":
            self.active = None
            self.speed = 0.0
        elif cmd == "BACKWARD":
            self.target_distance = params.get("targetDistanceM", settings.FORWARD_DISTANCE_M)
            self.distance = 0.0
            self.active = "BACKWARD"
        elif cmd == "DESCEND" or cmd == "LAND":
            self.target_altitude = 0.0
            self.active = "DESCEND"
        elif cmd == "EMERGENCY_STOP":
            self.target_altitude = 0.0
            self.active = "DESCEND"
        # STATUS -> no state change

        ack = {"device": self.drone_id, "type": "ACK", "seq": packet["seq"],
               "command": cmd, "status": "ACCEPTED"}
        await self._dispatch(ack)

    async def _sim_loop(self):
        while self._running:
            await asyncio.sleep(0.4)
            self.battery = max(0.0, self.battery - 0.02)

            if self.active == "ASCEND":
                self.altitude = min(self.altitude + 0.35, self.target_altitude)
                self.speed = 0.6
            elif self.active == "FORWARD":
                self.distance = min(self.distance + 0.55, self.target_distance)
                self.speed = 1.3
                self.heading = 90
            elif self.active == "BACKWARD":
                self.distance = min(self.distance + 0.55, self.target_distance)
                self.speed = 1.1
                self.heading = 270
            elif self.active == "DESCEND":
                self.altitude = max(self.altitude - 0.35, self.target_altitude)
                self.speed = 0.5 if self.altitude > 0 else 0.0
            else:
                self.speed = 0.0

            telemetry = {
                "device": self.drone_id,
                "type": "TELEMETRY",
                "battery": round(self.battery, 1),
                "altitude": round(self.altitude, 2),
                "speed": round(self.speed, 2),
                "heading": self.heading,
                "signal": -44,
                "packetLoss": 0.3,
                "imu": "OK",
                "altitudeSensor": "OK",
                "distanceM": round(self.distance, 2),
                "temperature": 34.0,
                "timestamp": time.time(),
            }
            await self._dispatch(telemetry)
