#!/usr/bin/env python3
"""Run the optional observer without adding any movement authority."""

import asyncio
from pathlib import Path

from aiohttp import web
import rospkg
import rospy

from drone_sorting.dashboard.metrics import FlightMetrics
from drone_sorting.dashboard.observer import DashboardObserver
from drone_sorting.dashboard.server import DashboardServer
from drone_sorting.dashboard.telemetry import load_course, number


async def serve():
    root = Path(rospkg.RosPack().get_path("drone_sorting"))
    course = load_course(rospy.get_param("~course",str(root/"config/course_maps/two_warehouse.json")))
    speed = number(rospy.get_param("~maximum_physical_speed",10.0))
    port = rospy.get_param("~port",10002)
    host = rospy.get_param("~host", "127.0.0.1")
    if not isinstance(host, str) or host not in ("127.0.0.1", "0.0.0.0"):
        raise ValueError("Dashboard host must be 127.0.0.1 or 0.0.0.0")
    if type(port) is not int or not 1024 <= port <= 65535:
        raise ValueError("Dashboard port must be an integer from 1024 to 65535")
    metrics = FlightMetrics(course,maximum_speed=speed)
    observer = DashboardObserver(metrics)
    server = DashboardServer(metrics,root/"web/dashboard")
    runner = web.AppRunner(server.application())
    try:
        await runner.setup()
        site = web.TCPSite(runner,host,port)
        await site.start()
        rospy.loginfo("COURSE_DASHBOARD_READY http://%s:%s",host,port)
        while not rospy.is_shutdown():
            await asyncio.sleep(.1)
    finally:
        observer.close()
        await runner.cleanup()


if __name__ == "__main__":
    rospy.init_node("course_dashboard",disable_signals=False)
    try:
        asyncio.run(serve())
    except (OSError,ValueError) as error:
        rospy.logerr("Dashboard unavailable: %s",error)
        raise SystemExit(1)
