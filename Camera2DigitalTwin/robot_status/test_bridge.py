import asyncio
from contextlib import asynccontextmanager
from datetime import datetime, timedelta, timezone
from importlib.util import find_spec
import json
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import bridge


class SnapshotTests(unittest.TestCase):
    def test_pickup_expires_without_removing_the_independent_placement(self):
        now = datetime(2026, 11, 29, tzinfo=timezone.utc)
        pickup = bridge.expire({"state": "ready", "capture_id": "c0001",
                                "measured_at": (now - timedelta(seconds=120)).isoformat(),
                                "base_delta": {"translation_mm": [0, 3, 4]}}, bridge.PICKUP_FIELDS, 120, now)
        placement = bridge.expire({"state": "ready", "measured_at": now.isoformat(),
                                   "target": {"bottom_center_m": [0.1, 0.05, 0]}}, bridge.PLACEMENT_FIELDS, 120, now)
        snapshot = json.loads(bridge.message(pickup, placement))
        self.assertEqual(snapshot["schema_version"], 1)
        self.assertEqual(snapshot["pickup"]["state"], "stale")
        self.assertEqual(snapshot["pickup"]["capture_id"], "c0001")
        self.assertIsNone(snapshot["pickup"]["base_delta"])
        self.assertEqual(snapshot["placement"]["target"]["bottom_center_m"], [0.1, 0.05, 0])
        self.assertEqual(snapshot["placement"]["expires_at"], (now + timedelta(seconds=120)).isoformat())

    def test_failed_or_invalid_producer_read_reports_unavailable(self):
        expected = {"state": "unavailable", "base_delta": None, "relative_alignment": None}
        with patch.object(bridge.OPENER, "open", side_effect=TimeoutError):
            self.assertEqual(bridge.fetch(bridge.PICKUP_URL, bridge.PICKUP_FIELDS, 120), expected)
        with patch.object(bridge.OPENER, "open") as opened:
            opened.return_value.__enter__.return_value.read.return_value = b'{"state":"ready","base_delta":NaN}'
            self.assertEqual(bridge.fetch(bridge.PICKUP_URL, bridge.PICKUP_FIELDS, 120), expected)

    def test_only_the_status_path_accepts_a_single_matching_token(self):
        connection = SimpleNamespace(respond=lambda code, message: code)
        request = SimpleNamespace(path="/status", headers=SimpleNamespace(get_all=lambda key: ["Bearer test-token"]))
        self.assertIsNone(bridge.authorize(connection, request, "test-token"))
        self.assertEqual(bridge.authorize(connection, request, "other"), 401)
        request.headers.get_all = lambda key: ["Bearer test-token", "Bearer test-token"]
        self.assertEqual(bridge.authorize(connection, request, "test-token"), 401)
        request.path = "/command"
        self.assertEqual(bridge.authorize(connection, request, "test-token"), 404)


@unittest.skipUnless(find_spec("websockets"), "WebSocket package unavailable on the host")
class ProtocolTests(unittest.IsolatedAsyncioTestCase):
    async def test_requires_bearer_token_and_allows_status_reads_only(self):
        from websockets.asyncio.client import connect
        from websockets.asyncio.server import serve
        from websockets.exceptions import InvalidStatus

        listener_port = asyncio.get_running_loop().create_future()

        @asynccontextmanager
        async def observe_port(*args, **kwargs):
            async with serve(*args, **kwargs) as server:
                listener_port.set_result(server.sockets[0].getsockname()[1])
                yield server

        pickup = {"state": "ready", "base_delta": {"translation_mm": [1, 2, 3]}}
        placement = {"state": "ready", "slot_id": "R01C01", "target": {"bottom_center_m": [0.05, 0.05, 0]}}
        statuses = {bridge.PICKUP_URL: pickup, bridge.PLACEMENT_URL: placement}
        with (patch("websockets.asyncio.server.serve", observe_port),
              patch.object(bridge, "fetch", side_effect=lambda url, *_: statuses[url])):
            server = asyncio.create_task(bridge.run("test-token", 120, 120, host="127.0.0.1", port=0))
            try:
                port = await asyncio.wait_for(listener_port, 3)
                url = f"ws://127.0.0.1:{port}/status"
                with self.assertRaises(InvalidStatus) as error:
                    async with connect(url, proxy=None):
                        self.fail("Unauthenticated connection")
                self.assertEqual(error.exception.response.status_code, 401)
                async with connect(url, additional_headers={"Authorization": "Bearer test-token"}, proxy=None) as client:
                    snapshot = json.loads(await asyncio.wait_for(client.recv(), 3))
                    if snapshot["pickup"]["state"] == "unavailable":
                        snapshot = json.loads(await asyncio.wait_for(client.recv(), 3))
                    self.assertEqual(snapshot["pickup"], pickup)
                    self.assertEqual(snapshot["placement"], placement)
                    await client.send('{"action":"place"}')
                    await asyncio.wait_for(client.wait_closed(), 3)
                    self.assertEqual(client.close_code, 1008)
            finally:
                server.cancel()
                with self.assertRaises(asyncio.CancelledError):
                    await server
