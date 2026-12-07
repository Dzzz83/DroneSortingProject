#!/usr/bin/env python3
"""Run the optional observer without adding any movement authority."""

import asyncio
import os
from pathlib import Path
import sys
import traceback

from drone_sorting.dashboard.diagnostics import record, runtime_details


async def serve(rospy, rospkg, web, diagnostic_path):
    record(diagnostic_path, "dashboard_imports")
    from drone_sorting.dashboard.metrics import FlightMetrics
    from drone_sorting.dashboard.observer import DashboardObserver
    from drone_sorting.dashboard.server import DashboardServer
    from drone_sorting.dashboard.telemetry import load_course, number

    root = Path(rospkg.RosPack().get_path("drone_sorting"))
    course_path = rospy.get_param("~course", str(root / "config/course_maps/two_warehouse.json"))
    assets = root / "web/dashboard"
    record(diagnostic_path, "dashboard_paths", package=str(root), course=course_path, assets=str(assets))
    course = load_course(course_path)
    speed = number(rospy.get_param("~maximum_physical_speed", 10.0))
    port = rospy.get_param("~port", 10002)
    if type(port) is not int or not 1024 <= port <= 65535:
        raise ValueError("Dashboard port must be an integer from 1024 to 65535")
    metrics = FlightMetrics(course, maximum_speed=speed)
    record(diagnostic_path, "dashboard_http_setup", host="127.0.0.1", port=port)
    server = DashboardServer(metrics, assets)
    runner = web.AppRunner(server.application())
    observer = None
    try:
        record(diagnostic_path, "dashboard_observer_setup")
        observer = DashboardObserver(metrics)
        await runner.setup()
        site = web.TCPSite(runner, "127.0.0.1", port)
        await site.start()
        record(diagnostic_path, "dashboard_listening", url=f"http://127.0.0.1:{port}")
        rospy.loginfo("COURSE_DASHBOARD_READY http://127.0.0.1:%s", port)
        while not rospy.is_shutdown():
            await asyncio.sleep(.1)
    finally:
        if observer is not None:
            observer.close()
        await runner.cleanup()


def main():
    diagnostic_path = os.environ.get("DASHBOARD_DIAGNOSTIC_LOG", "")
    try:
        record(diagnostic_path, "dashboard_import_dependencies", **runtime_details())
        import aiohttp
        from aiohttp import web
        import rospkg
        import rospy

        record(diagnostic_path, "dashboard_ros_init", aiohttp_version=aiohttp.__version__,
               rospy_path=rospy.__file__, rospkg_version=rospkg.__version__,
               master_uri=os.environ.get("ROS_MASTER_URI", "http://localhost:11311"))
        rospy.init_node("course_dashboard", disable_signals=False)
        asyncio.run(serve(rospy, rospkg, web, diagnostic_path))
    except KeyboardInterrupt:
        record(diagnostic_path, "dashboard_shutdown", reason="keyboard_interrupt")
        return 130
    except Exception:
        record(diagnostic_path, "dashboard_failed", traceback=traceback.format_exc())
        return 1
    record(diagnostic_path, "dashboard_shutdown", reason="ros_shutdown")
    return 0


if __name__ == "__main__":
    sys.exit(main())
