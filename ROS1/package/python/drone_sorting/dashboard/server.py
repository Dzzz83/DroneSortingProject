"""Small same-origin local service with bounded, read-only WebSocket snapshots."""

import argparse
import asyncio
import json
from pathlib import Path
import socket
from urllib.parse import urlsplit

from aiohttp import web

from drone_sorting.dashboard.metrics import FlightMetrics
from drone_sorting.dashboard.telemetry import load_course


def add_workspace(app, assets):
    """Serve the same buildless pages from the live and archive processes."""
    async def workspace(request):
        headers = {"Cache-Control": "no-cache", "X-Frame-Options": "DENY"}
        return web.FileResponse(assets / "workspace.html", headers=headers)

    for route in ("/history", "/comparison", "/analysis", "/diagnostics", "/ppo"):
        app.router.add_get(route, workspace)
    app.router.add_static("/assets/", str(assets), show_index=False)


class DashboardServer:
    def __init__(self, metrics, assets, *, maximum_clients=2):
        self.metrics = metrics
        self.assets = Path(assets)
        self.maximum_clients = maximum_clients
        self.clients = set()

    def application(self):
        app = web.Application(client_max_size=4096)
        app.router.add_get("/", self.index)
        app.router.add_get("/live", self.index)
        app.router.add_get("/api/diagnostics", self.diagnostics)
        app.router.add_get("/api/course", self.course)
        app.router.add_get("/api/snapshot", self.snapshot)
        app.router.add_get("/ws", self.websocket)
        add_workspace(app, self.assets)
        app.on_shutdown.append(self.shutdown)
        return app

    async def diagnostics(self, request):
        return web.json_response(self.metrics.latest_inspection(), headers={"Cache-Control": "no-store"})

    async def index(self, request):
        return web.FileResponse(self.assets / "index.html", headers={"Cache-Control": "no-cache"})

    async def course(self, request):
        return web.json_response(self.metrics.course)

    async def snapshot(self, request):
        return web.json_response(self.metrics.snapshot(), headers={"Cache-Control": "no-store"})

    async def websocket(self, request):
        origin = request.headers.get("Origin")
        if origin:
            parsed = urlsplit(origin)
            if parsed.scheme not in ("http", "https") or parsed.netloc != request.host:
                raise web.HTTPForbidden(text="Same-origin connections only")
        if len(self.clients) >= self.maximum_clients:
            raise web.HTTPServiceUnavailable(text="Two dashboard viewers are already connected")
        ws = web.WebSocketResponse(heartbeat=15, max_msg_size=4096)
        # Reserve before the first await so simultaneous handshakes cannot exceed the limit.
        self.clients.add(ws)
        try:
            await ws.prepare(request)
        except BaseException:
            self.clients.discard(ws)
            raise
        previous_trail = None
        previous_trial = None
        revision = 0
        try:
            # Poll only the close/error channel; incoming data never becomes ROS commands.
            receiver = asyncio.ensure_future(ws.receive())
            try:
                while not ws.closed and not receiver.done():
                    snapshot = self.metrics.snapshot()
                    trail = snapshot.pop("trail")
                    trial = snapshot["trial"]
                    if previous_trail is None or trial != previous_trial or not self.can_append(previous_trail,trail):
                        snapshot["trail"] = trail
                    elif trail != previous_trail:
                        segment = len(previous_trail)-1
                        offset = len(previous_trail[-1]) if previous_trail else 0
                        snapshot["trail_delta"] = dict(segment=segment, offset=offset,
                            segments=[trail[segment][offset:]]+trail[segment+1:])
                    snapshot["revision"] = revision
                    encoded = json.dumps(snapshot, allow_nan=False, separators=(",", ":"))
                    if len(encoded.encode()) > 2*1024*1024:
                        raise ValueError("Dashboard snapshot exceeds limit")
                    await asyncio.wait_for(ws.send_str(encoded), timeout=1.0)
                    previous_trail, previous_trial = trail, trial
                    revision += 1
                    await asyncio.sleep(.1)
            finally:
                receiver.cancel()
                await asyncio.gather(receiver, return_exceptions=True)
        except (asyncio.TimeoutError, ConnectionError, RuntimeError):
            pass
        finally:
            self.clients.discard(ws)
            await ws.close()
        return ws

    @staticmethod
    def can_append(previous, current):
        if not previous or len(current) < len(previous):
            return False
        return previous[:-1] == current[:len(previous)-1] and current[len(previous)-1][:len(previous[-1])] == previous[-1]

    async def shutdown(self, app):
        for client in list(self.clients):
            await client.close(code=1001, message=b"Dashboard stopped")


def package_root():
    # Works from the source tree; ROS entry point supplies rospkg's install-space path.
    return Path(__file__).resolve().parents[3]


def preflight(port, course_path):
    load_course(course_path)
    with socket.socket() as probe:
        probe.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        probe.bind(("127.0.0.1",port))


def main():
    parser = argparse.ArgumentParser(description="Local course dashboard; standalone mode observes no ROS topics.")
    parser.add_argument("--port", type=int, default=10002)
    parser.add_argument("--course", default=str(package_root()/"config/course_maps/two_warehouse.json"))
    parser.add_argument("--check", action="store_true", help="Validate map/dependency and check the loopback port, then exit")
    args = parser.parse_args()
    preflight(args.port,args.course)
    if args.check:
        print("Dashboard preflight passed")
        return
    metrics = FlightMetrics(load_course(args.course))
    server = DashboardServer(metrics,package_root()/"web/dashboard")
    web.run_app(server.application(), host="127.0.0.1", port=args.port)


if __name__ == "__main__":
    main()
