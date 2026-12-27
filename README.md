# KADRAX GCS Backend

Mission-management and communication backend for the KADRAX prototype. This
service sits between the existing React KADRAX GCS frontend and the physical
KDX-01 prototype (Arduino Nano + ESCs/motors + altitude sensor + IMU +
wireless module). It handles **mission logic and communication only** — it
never computes motor PWM, and it never fabricates telemetry in HARDWARE mode.

```
React KADRAX GCS  --WebSocket/REST-->  FastAPI Backend  --Serial/wireless-->  Arduino Nano  -->  ESC + Motors
```

## Project structure

```
kadrax-backend/
├── app/
│   ├── main.py              FastAPI app: wiring, CORS, startup/shutdown
│   ├── config.py            Env-driven settings (.env)
│   ├── models.py            Pydantic models: commands, packets, request bodies
│   ├── protocol.py          JSON + CRC16 wire-frame encode/decode
│   ├── state.py              In-memory drone state, alerts, audit log, mission status
│   ├── security.py          Observer/Operator/Commander/Administrator role gating
│   ├── link.py               DroneLink base + SerialLink (hardware) + SimulatedLink
│   ├── mission.py           MissionController — the IDLE→...→COMPLETE state machine
│   ├── websocket_manager.py WebSocket broadcast fan-out
│   ├── runtime.py           Shared registry of live links/mission controllers
│   └── routers/
│       ├── status.py        GET /api/status
│       ├── drone.py         GET /api/drone/{id}, POST /api/drone/{id}/command
│       ├── mission.py       POST /api/mission/start|stop, GET /api/mission/status
│       ├── emergency.py     POST /api/emergency-stop, /api/emergency-stop/clear
│       ├── alerts.py        GET /api/alerts
│       ├── audit.py         GET /api/audit
│       └── ws.py            WebSocket /ws/telemetry
├── frontend-integration/
│   ├── kadraxApi.js         REST client functions
│   └── useKadraxBackend.jsx React hook for the WebSocket stream
├── requirements.txt
├── .env.example
└── README.md (this file)
```

## Running locally

```bash
cd kadrax-backend
python3 -m venv .venv && source .venv/bin/activate      # optional but recommended
pip install -r requirements.txt
cp .env.example .env                                     # defaults to MODE=SIMULATION
uvicorn app.main:app --reload --host 0.0.0.0 --port 8001
```

- API docs (Swagger UI): `http://localhost:8001/docs`
- WebSocket: `ws://localhost:8001/ws/telemetry`

With `MODE=SIMULATION` (the default), KDX-01 runs a synthetic flight model —
no serial port is opened and no hardware is touched. This is enough to
exercise the entire mission flow, the frontend integration, and every safety
abort path without the physical prototype.

To point the frontend at this backend, drop `frontend-integration/kadraxApi.js`
and `useKadraxBackend.jsx` next to `KadraxGCS.jsx` and wire the hook's
callbacks into the existing `setDrones` / `setAlerts` / `setAuditLog` state
setters (see the comment block at the top of `useKadraxBackend.jsx`). KDX-01
becomes real; KDX-02–04 keep using the frontend's own existing simulation
untouched.

## Switching to real hardware

1. Connect the Arduino Nano's wireless/serial module to the machine running
   this backend (laptop or Raspberry Pi) and note the serial device path
   (e.g. `/dev/ttyUSB0` on Linux, `/dev/tty.usbserial-XXXX` on macOS,
   `COM5` on Windows).
2. Flash `../firmware/KADRAX_Nano/kadrax_nano.ino` (see protocol docs below —
   you'll need to wire in your real sensor reads and flight-control calls;
   the sketch ships with clearly-marked stub functions and a bench-test
   motion model you should remove once real hardware is attached).
3. Edit `.env`:
   ```
   MODE=HARDWARE
   SERIAL_PORT=/dev/ttyUSB0
   SERIAL_BAUD=115200
   ```
4. Restart the backend. In HARDWARE mode, every telemetry value the frontend
   displays for KDX-01 comes directly from the Arduino's TELEMETRY packets —
   nothing is fabricated. If the Arduino doesn't send telemetry, the frontend
   will correctly show KDX-01 as disconnected rather than showing fake numbers.

## API reference

All endpoints except the WebSocket accept an *actor* — `user` + `role` —
either as `X-User` / `X-Role` headers (GET requests) or as body fields
(POST requests). Roles: `Observer`, `Operator`, `Commander`, `Administrator`.
Only `Operator`/`Commander`/`Administrator` may issue flight commands or
start/stop a mission; emergency stop uses the same set.

| Method | Path | Purpose |
|---|---|---|
| GET | `/api/status` | Backend mode, uptime, e-stop state, drones online, mission summary |
| GET | `/api/drone/{id}` | Current telemetry for one drone, shaped to match the frontend's `drones` array |
| POST | `/api/drone/{id}/command` | Send one discrete command (`ARM`, `DISARM`, `STATUS`, ...) directly |
| POST | `/api/mission/start` | Begin the autonomous demonstration flight (KDX-01 only) |
| POST | `/api/mission/stop` | Gracefully abort the running mission |
| POST | `/api/emergency-stop` | Immediate abort + forwards `EMERGENCY_STOP` to the Arduino, latches until cleared |
| POST | `/api/emergency-stop/clear` | Explicit separate action to re-arm the system after an e-stop |
| GET | `/api/mission/status` | Current FSM step (`SAFETY_CHECK`, `ASCENDING`, `COMPLETE`, `ABORTED`, ...) |
| GET | `/api/alerts` | Alert feed (INFORMATION/WARNING/CRITICAL/SAFETY), matches the frontend's alert cards |
| GET | `/api/audit` | Audit log (time, user, drone, action, result) |
| WS | `/ws/telemetry` | Streams `{"channel": "telemetry"\|"alert"\|"mission"\|"status"\|"audit", "data": ...}` |

### Commands accepted by `/api/drone/{id}/command`

`ARM`, `DISARM`, `START_MISSION`, `TAKEOFF`, `ASCEND`, `FORWARD`, `STOP`,
`BACKWARD`, `DESCEND`, `LAND`, `EMERGENCY_STOP`, `STATUS`

(`START_MISSION` is accepted for protocol completeness, but the intended
entry point for the full autonomous sequence is `POST /api/mission/start`,
which runs the whole state machine rather than a single step.)

## The autonomous mission sequence

`POST /api/mission/start` runs exactly this sequence and nothing more —
no GPS navigation, no SLAM, no waypoint planning, no obstacle avoidance:

```
IDLE → SAFETY CHECK → ARM → TAKEOFF → ASCEND (max 10 m) → FORWARD (~10 m)
     → STOP/HOVER → BACKWARD (~10 m) → DESCEND → LAND → DISARM → COMPLETE
```

Before arming, the backend verifies (any failure aborts before ARM is ever sent):
1. Drone is connected
2. Arduino heartbeat is fresh
3. Altitude sensor reports OK
4. IMU reports OK
5. Battery is above `MIN_BATTERY_PERCENT`
6. Emergency stop is not active
7. Current altitude is safe for takeoff (on the ground)

During flight, every incoming telemetry packet is safety-checked; any of the
following immediately aborts and triggers a best-effort LAND + DISARM:
emergency stop pressed, altitude exceeds `MAX_ALTITUDE_M`, IMU failure,
altitude sensor failure, critical battery, heartbeat lost, or a step timing
out (e.g. the forward leg not reaching its target distance in time).

The forward/backward legs are ended based on the **`distanceM` value the
Arduino reports from its own distance-feedback sensor** — the backend never
assumes a fixed motor-on duration equals ~10 m.

`MAX_ALTITUDE_M` defaults to `10.0` and is configurable via `.env`; the
backend also clamps any altitude requested through the API to this ceiling.

## Wire protocol (backend ⇄ Arduino)

One JSON object per line (`\n`-terminated), with a CRC-16/CCITT-FALSE
checksum over the JSON body (computed with the `crc` field itself absent).
The identical algorithm is implemented in both `app/protocol.py` (Python)
and `kadrax_nano.ino` (C++) so a corrupted packet on a noisy link is
detected and dropped rather than acted on.

**Backend → Arduino (COMMAND):**
```json
{"device":"KDX-01","type":"COMMAND","seq":123,"command":"TAKEOFF","params":null,"timestamp":1234567890,"crc":51422}
```

**Arduino → Backend (ACK):**
```json
{"device":"KDX-01","type":"ACK","seq":123,"command":"TAKEOFF","status":"ACCEPTED","crc":9911}
```
`status` is one of `ACCEPTED`, `REJECTED`, `TIMEOUT` (the last is synthesized
by the backend itself if no ACK arrives within `COMMAND_ACK_TIMEOUT_S`).

**Arduino → Backend (TELEMETRY — this doubles as the heartbeat):**
```json
{"device":"KDX-01","type":"TELEMETRY","battery":82,"altitude":2.4,"speed":0.8,
 "heading":90,"missionState":"ASCENDING","signal":-48,"packetLoss":0,
 "imu":"OK","altitudeSensor":"OK","distanceM":0.0,"temperature":33.5,"crc":40213}
```

Sequence numbers: the backend increments `seq` per command and matches ACKs
by `seq`; a command with no matching ACK within the timeout is treated as
`TIMEOUT` (same as a rejection) and aborts the mission.

## Simulation vs. hardware mode

The frontend's existing **Simulation Mode** modal (GPS loss, comm
degradation, survivor detection, drone failure, etc.) is left exactly as-is
— those are frontend-only scenario toggles for demoing the UI and are
unrelated to this backend.

This backend has its own, separate `MODE` setting:

- `MODE=SIMULATION` — `SimulatedLink` runs a synthetic flight model in
  Python. No serial port is opened, no bytes ever reach real hardware.
  Useful for developing/demoing the mission flow and frontend integration
  without the physical prototype.
- `MODE=HARDWARE` — `SerialLink` opens the configured serial port and talks
  to the real Arduino. Telemetry is **only ever** what the Arduino reports;
  if it stops reporting, the drone shows as disconnected, never as fake data.

GPS and VIO/SLAM are out of scope for this prototype; the frontend's `gps`
and `vio` fields report `"N/A — prototype mode"` for KDX-01 rather than
claiming a capability that isn't implemented.

## Hardware testing procedure

Do this on a bench with propellers **removed** first, then with propellers
on but the vehicle restrained/tethered, before any free flight.

1. **Serial link check** — flash the Arduino sketch, set `MODE=HARDWARE`,
   start the backend, and confirm `GET /api/status` shows `dronesOnline: 1`
   and the frontend shows KDX-01 as `CONNECTED` within a few seconds
   (telemetry arriving = heartbeat present).
2. **Command/ACK check** — send `POST /api/drone/KDX-01/command` with
   `{"command":"STATUS", "user":"Test", "role":"Operator"}` and confirm an
   `ACCEPTED` ACK comes back quickly. Kill the Arduino's power mid-test and
   confirm the backend reports `TIMEOUT`/disconnection rather than hanging.
3. **Heartbeat-loss abort** — with the drone armed (props off), physically
   disconnect the serial link and confirm the backend fires a `SAFETY`
   alert and (if a mission was running) aborts within `HEARTBEAT_TIMEOUT_S`.
4. **Sensor-failure abort** — force `imu`/`altitudeSensor` to report `FAIL`
   in your sketch temporarily and confirm the backend refuses to start a
   mission (`SAFETY_CHECK` step fails) and aborts an in-progress one.
5. **Altitude ceiling** — request `target_altitude_m` above 10 in
   `/api/mission/start` and confirm the backend clamps it to
   `MAX_ALTITUDE_M`, and that exceeding the ceiling by telemetry (simulate
   a runaway climb in your sketch) triggers an immediate abort.
6. **Emergency stop** — with props on and the vehicle tethered, run a short
   mission and hit `POST /api/emergency-stop` mid-flight from a second
   terminal/client. Confirm the mission aborts immediately, `EMERGENCY_STOP`
   reaches the Arduino, and `/api/mission/start` is refused with `409` until
   `POST /api/emergency-stop/clear` is called.
7. **Distance-feedback sanity check** — before trusting the ~10 m forward
   leg near people or obstacles, log `distanceM` from the Arduino over a
   measured 10 m course on the bench/cart and confirm it tracks real
   distance reasonably before relying on it to stop the FORWARD command.
8. **Full sequence, tethered** — only after 1–7 pass, run the complete
   `IDLE → ... → COMPLETE` sequence with the vehicle tethered/restrained
   and a hand on the emergency stop the entire time.
9. **Free flight** — only after a tethered run completes cleanly and lands
   itself, attempt free flight in an open, controlled area, with the same
   emergency-stop readiness.

## Security notes (prototype scope)

Role identification here is a lightweight header/body-based prototype (no
session tokens, no password store) matching the frontend's existing
Observer/Operator/Commander/Administrator concept — see `app/security.py`.
Every flight command, mission start/stop, and emergency stop is recorded in
the in-memory audit log (`GET /api/audit`) with time, user, drone, action,
and result, mirroring the frontend's Security page. Before any real
multi-user deployment, replace the header-based actor with real
authentication; the role-gating logic itself would not need to change.
