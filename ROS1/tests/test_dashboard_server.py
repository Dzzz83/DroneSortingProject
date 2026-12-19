"""Exercise real local HTTP/WebSocket and reconnection without a mission graph."""
import asyncio
import json
from pathlib import Path
import unittest

try:
    from aiohttp import ClientSession, web
    from drone_sorting.dashboard.server import DashboardServer
except ImportError:
    ClientSession=None
from drone_sorting.dashboard.metrics import FlightMetrics
from drone_sorting.dashboard.telemetry import load_course
from test_dashboard_metrics import sample

ROOT=Path(__file__).resolve().parents[2]


@unittest.skipIf(ClientSession is None,"Requires the dashboard aiohttp dependency")
class DashboardServerTests(unittest.TestCase):
    def test_http_websocket_recovery_origin_and_client_limit(self):
        asyncio.run(self.exercise_transport())

    async def exercise_transport(self):
        course=load_course(ROOT/"ROS1/package/config/course_maps/two_warehouse.json")
        metrics=FlightMetrics(course)
        server=DashboardServer(metrics,ROOT/"ROS1/package/web/dashboard")
        runner=web.AppRunner(server.application())
        await runner.setup()
        site=web.TCPSite(runner,"127.0.0.1",0)
        await site.start()
        port=site._server.sockets[0].getsockname()[1]
        base=f"http://127.0.0.1:{port}"
        try:
            async with ClientSession() as client:
                async with client.get(base) as response:
                    self.assertEqual(response.status,200)
                    self.assertIn("<title>Live Monitor · Drone Sorting</title>", await response.text())
                async with client.get(base+"/live") as response:
                    self.assertEqual(response.status, 200)
                    self.assertIn('aria-current="page"', await response.text())
                for route in ('analysis', 'history', 'comparison', 'diagnostics'):
                    async with client.get(base + '/' + route) as response:
                        self.assertEqual(response.status, 200)
                        self.assertIn('workspace.js', await response.text())
                async with client.get(base + '/api/diagnostics') as response:
                    self.assertIsNone(await response.json())
                async with client.post(base + '/api/history/delete') as response:
                    self.assertEqual(response.status, 404)
                async with client.get(base+"/api/course") as response:
                    self.assertEqual((await response.json())["revision"],course["revision"])
                async with client.get(base+"/ws",headers={"Origin":"http://other.invalid"}) as response:
                    self.assertEqual(response.status,403)
                metrics.accept(sample())
                first=await client.ws_connect(base+"/ws",origin=base)
                snapshot=json.loads((await first.receive(timeout=2)).data)
                self.assertEqual(len(snapshot["trail"]),1)
                metrics.accept(sample(1,.1,(34.,50.1,3.)))
                update=json.loads((await first.receive(timeout=2)).data)
                self.assertEqual(update["revision"],snapshot["revision"]+1)
                self.assertIn("trail_delta",update)
                second=await client.ws_connect(base+"/ws",origin=base)
                await second.receive(timeout=2)
                async with client.get(base+"/ws") as response:
                    self.assertEqual(response.status,503)
                await first.close();await second.close()
                await asyncio.sleep(.2)
                async with client.ws_connect(base+"/ws",origin=base) as resumed:
                    result=json.loads((await resumed.receive(timeout=2)).data)
                    self.assertAlmostEqual(result["distance_m"],.1)
                    self.assertEqual(len(result["trail"][0]),2)
        finally:
            await runner.cleanup()
