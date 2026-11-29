"""Read-only LAN WebSocket for wrist-camera and scheduler status."""

import asyncio
from datetime import datetime, timedelta, timezone
import hmac
from http import HTTPStatus
from http.client import HTTPException
import json
import math
import os
from urllib.request import ProxyHandler, build_opener


PICKUP_FIELDS = ("base_delta", "relative_alignment")
PLACEMENT_FIELDS = ("target",)
PICKUP_URL = "http://cv7:8090/api/pickup-status"
PLACEMENT_URL = "http://twin-web:8092/api/placement-status"
OPENER = build_opener(ProxyHandler({}))


def unavailable(fields):
    return {"state": "unavailable", **dict.fromkeys(fields)}


def expire(status, fields, max_age, now):
    status = {**dict.fromkeys(fields), **status}
    if not any(status[field] is not None for field in fields):
        return status
    try:
        measured = datetime.fromisoformat(status["measured_at"])
        deadline = measured + timedelta(seconds=max_age)
        if measured <= now < deadline:
            return {**status, "expires_at": deadline.isoformat()}
    except (KeyError, TypeError, ValueError, OverflowError):
        pass
    return {**status, "state": "stale", **dict.fromkeys(fields)}


def invalid_constant(value):
    raise ValueError(f"Invalid JSON number: {value}")


def fetch(url, fields, max_age):
    try:
        with OPENER.open(url, timeout=1) as response:
            status = json.loads(response.read(32768), parse_constant=invalid_constant)
        if isinstance(status, dict) and isinstance(status.get("state"), str):
            return expire(status, fields, max_age, datetime.now(timezone.utc))
    except (OSError, ValueError, HTTPException):
        pass
    return unavailable(fields)


def authorize(connection, request, token):
    if request.path != "/status":
        return connection.respond(HTTPStatus.NOT_FOUND, "Expected /status\n")
    headers = request.headers.get_all("Authorization")
    if len(headers) != 1 or not hmac.compare_digest(headers[0].encode(), f"Bearer {token}".encode()):
        return connection.respond(HTTPStatus.UNAUTHORIZED, "A bearer token is required\n")
    return None


def message(pickup, placement):
    return json.dumps({"type": "status", "schema_version": 1, "sent_at": datetime.now(timezone.utc).isoformat(),
                       "pickup": pickup, "placement": placement}, allow_nan=False)


async def run(token, pickup_age, placement_age, *, host="0.0.0.0", port=8098,
              pickup_url=PICKUP_URL, placement_url=PLACEMENT_URL):
    from websockets.asyncio.server import broadcast, serve
    from websockets.exceptions import ConnectionClosed

    latest = message(unavailable(PICKUP_FIELDS), unavailable(PLACEMENT_FIELDS))

    async def subscribe(connection):
        try:
            await connection.send(latest)
            async for _ in connection:
                await connection.close(code=1008, reason="Status feed is read-only")
                break
        except ConnectionClosed:
            pass

    async with serve(subscribe, host, port, process_request=lambda c, r: authorize(c, r, token),
                     max_size=1024, max_queue=1, ping_interval=10, ping_timeout=5) as server:
        print(f"Robot status WebSocket listening on port {port} /status", flush=True)
        while True:
            pickup, placement = await asyncio.gather(
                asyncio.to_thread(fetch, pickup_url, PICKUP_FIELDS, pickup_age),
                asyncio.to_thread(fetch, placement_url, PLACEMENT_FIELDS, placement_age),
            )
            latest = message(pickup, placement)
            broadcast(server.connections, latest)
            await asyncio.sleep(1)


def main():
    token = os.environ.get("ROBOT_STATUS_TOKEN", "")
    if not token.strip():
        raise SystemExit("Set ROBOT_STATUS_TOKEN before starting the WebSocket.")
    names = ("ROBOT_PICKUP_MAX_AGE_S", "ROBOT_PLACEMENT_MAX_AGE_S")
    try:
        ages = tuple(float(os.environ.get(name, "120")) for name in names)
        if not all(math.isfinite(age) and age > 0 for age in ages):
            raise ValueError
    except ValueError:
        raise SystemExit(f"Set {' and '.join(names)} to positive seconds.") from None
    try:
        asyncio.run(run(token, *ages))
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
