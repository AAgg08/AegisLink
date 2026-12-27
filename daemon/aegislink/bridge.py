"""Asyncio UDP (:4000 GDL-90, :14550 MAVLink) + WebSocket (:8765) bridge."""

from __future__ import annotations

import asyncio
import json
import logging
import time
from typing import Any

from websockets.asyncio.server import ServerConnection, serve

from .engine.firewall import TelemetryFirewall
from .engine.types import ProtocolKind

LOGGER = logging.getLogger("aegislink.bridge")


class _UdpIngestProtocol(asyncio.DatagramProtocol):
    def __init__(self, bridge: TelemetryBridge, protocol_kind: ProtocolKind) -> None:
        self.bridge = bridge
        self.protocol_kind = protocol_kind

    def datagram_received(self, data: bytes, addr: tuple[str, int]) -> None:
        self.bridge.handle_datagram(data, self.protocol_kind, addr)


class TelemetryBridge:
    """Listens on UDP :4000 (GDL-90) and :14550 (MAVLink), streaming verdicts over WS."""

    def __init__(
        self,
        host: str = "127.0.0.1",
        gdl90_port: int = 4000,
        mavlink_port: int = 14550,
        ws_port: int = 8765,
        strict_v2_signing: bool = False,
    ) -> None:
        self.host = host
        self.gdl90_port = gdl90_port
        self.mavlink_port = mavlink_port
        self.ws_port = ws_port
        self.firewall = TelemetryFirewall(strict_v2_signing=strict_v2_signing)
        self._clients: set[ServerConnection] = set()
        self._start_mono = time.monotonic()
        self._transports: list[asyncio.DatagramTransport] = []
        self._ws_server: Any = None
        self._queue: asyncio.Queue[str] = asyncio.Queue(maxsize=512)
        self._broadcaster_task: asyncio.Task[None] | None = None
        self.recent_verdicts: list[dict[str, Any]] = []

    def _timestamp_ms(self) -> int:
        return int((time.monotonic() - self._start_mono) * 1000.0)

    def handle_datagram(
        self, data: bytes, protocol_kind: ProtocolKind, addr: tuple[str, int]
    ) -> dict[str, Any]:
        ts_ms = self._timestamp_ms()
        verdict = self.firewall.inspect(data, ts_ms, protocol_hint=protocol_kind)
        payload = {
            "type": "telemetry",
            "source": f"{addr[0]}:{addr[1]}",
            "verdict": verdict.to_dict(),
            "stats": {
                "inspected": self.firewall.total_inspected,
                "passed": self.firewall.total_passed,
                "quarantined": self.firewall.total_quarantined,
                "dropped": self.firewall.total_dropped,
                "strictV2Signing": self.firewall.strict_v2_signing,
            },
        }
        self.recent_verdicts.append(payload)
        if len(self.recent_verdicts) > 50:
            self.recent_verdicts.pop(0)
        msg = json.dumps(payload)
        try:
            self._queue.put_nowait(msg)
        except asyncio.QueueFull:
            pass
        return payload

    async def _broadcaster(self) -> None:
        while True:
            msg = await self._queue.get()
            if not self._clients:
                continue
            dead: list[ServerConnection] = []
            for ws in list(self._clients):
                try:
                    await ws.send(msg)
                except Exception:
                    dead.append(ws)
            for ws in dead:
                self._clients.discard(ws)

    async def _handle_ws(self, ws: ServerConnection) -> None:
        self._clients.add(ws)
        try:
            await ws.send(
                json.dumps(
                    {
                        "type": "hello",
                        "gdl90Port": self.gdl90_port,
                        "mavlinkPort": self.mavlink_port,
                        "strictV2Signing": self.firewall.strict_v2_signing,
                        "stats": {
                            "inspected": self.firewall.total_inspected,
                            "passed": self.firewall.total_passed,
                            "quarantined": self.firewall.total_quarantined,
                            "dropped": self.firewall.total_dropped,
                        },
                    }
                )
            )
            async for raw_msg in ws:
                try:
                    cmd = json.loads(raw_msg)
                except json.JSONDecodeError:
                    continue
                if cmd.get("type") == "setStrictSigning":
                    self.firewall.set_strict_v2_signing(bool(cmd.get("enabled", False)))
                elif cmd.get("type") == "reset":
                    self.firewall.reset()
                    self.recent_verdicts.clear()
        finally:
            self._clients.discard(ws)

    async def start(self) -> None:
        loop = asyncio.get_running_loop()
        t1, _ = await loop.create_datagram_endpoint(
            lambda: _UdpIngestProtocol(self, "gdl90"),
            local_addr=(self.host, self.gdl90_port),
        )
        t2, _ = await loop.create_datagram_endpoint(
            lambda: _UdpIngestProtocol(self, "mavlink"),
            local_addr=(self.host, self.mavlink_port),
        )
        self._transports = [t1, t2]
        self._ws_server = await serve(self._handle_ws, self.host, self.ws_port)
        self._broadcaster_task = asyncio.create_task(self._broadcaster())
        LOGGER.info(
            "AegisLink bridge active — UDP :%d (GDL-90), UDP :%d (MAVLink), WS ws://%s:%d",
            self.gdl90_port,
            self.mavlink_port,
            self.host,
            self.ws_port,
        )

    async def stop(self) -> None:
        if self._broadcaster_task is not None:
            self._broadcaster_task.cancel()
            try:
                await self._broadcaster_task
            except asyncio.CancelledError:
                pass
        if self._ws_server is not None:
            self._ws_server.close()
            await self._ws_server.wait_closed()
        for transport in self._transports:
            transport.close()
        self._transports.clear()

    async def serve_forever(self) -> None:
        await self.start()
        try:
            await asyncio.Event().wait()
        finally:
            await self.stop()
