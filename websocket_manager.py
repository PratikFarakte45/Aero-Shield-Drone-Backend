"""
Broadcasts telemetry / alert / mission-status / audit events to every
connected frontend over /ws/telemetry.

Message envelope sent to clients:
    {"channel": "telemetry" | "alert" | "mission" | "audit" | "status", "data": ...}
so the React side can route each message to the right piece of state
(this mirrors the shape already used internally by KadraxGCS.jsx).
"""
import asyncio
import json
from typing import List
from fastapi import WebSocket


class ConnectionManager:
    def __init__(self):
        self._connections: List[WebSocket] = []
        self._lock = asyncio.Lock()

    async def connect(self, ws: WebSocket):
        await ws.accept()
        async with self._lock:
            self._connections.append(ws)

    async def disconnect(self, ws: WebSocket):
        async with self._lock:
            if ws in self._connections:
                self._connections.remove(ws)

    async def broadcast(self, channel: str, data):
        message = json.dumps({"channel": channel, "data": data})
        dead = []
        async with self._lock:
            connections = list(self._connections)
        for ws in connections:
            try:
                await ws.send_text(message)
            except Exception:
                dead.append(ws)
        if dead:
            async with self._lock:
                for ws in dead:
                    if ws in self._connections:
                        self._connections.remove(ws)

    @property
    def count(self) -> int:
        return len(self._connections)


manager = ConnectionManager()
