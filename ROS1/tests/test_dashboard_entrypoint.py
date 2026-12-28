"""Keep native dashboard binding local and allow explicit container binding."""
import asyncio
import importlib.util
from pathlib import Path
import unittest
from unittest.mock import AsyncMock, Mock, patch


ROOT = Path(__file__).resolve().parents[2]
spec = importlib.util.spec_from_file_location("dashboard_node", ROOT / "ROS1/package/nodes/dashboard.py")
assert spec is not None and spec.loader is not None
node = importlib.util.module_from_spec(spec)
spec.loader.exec_module(node)


class DashboardBindingTests(unittest.TestCase):
    def test_default_binding_stays_on_loopback(self):
        self.check_binding(None, "127.0.0.1")

    def test_container_binding_is_explicit(self):
        self.check_binding("0.0.0.0", "0.0.0.0")

    def check_binding(self, configured, expected):
        def parameter(name, default):
            return configured if name == "~host" and configured is not None else default

        runner = Mock(setup=AsyncMock(), cleanup=AsyncMock())
        site = Mock(start=AsyncMock())
        with patch.object(node.rospkg.RosPack, "get_path", return_value=str(ROOT / "ROS1/package")), \
                patch.object(node.rospy, "get_param", side_effect=parameter), \
                patch.object(node.rospy, "is_shutdown", return_value=True), \
                patch.object(node.rospy, "loginfo"), \
                patch.object(node, "DashboardObserver") as observer, \
                patch.object(node.web, "AppRunner", return_value=runner), \
                patch.object(node.web, "TCPSite", return_value=site) as create_site:
            asyncio.run(node.serve())
        create_site.assert_called_once_with(runner, expected, 10002)
        site.start.assert_awaited_once()
        runner.cleanup.assert_awaited_once()
        observer.return_value.close.assert_called_once()

    def test_invalid_binding_is_rejected_before_subscribing(self):
        with patch.object(node.rospkg.RosPack, "get_path", return_value=str(ROOT / "ROS1/package")), \
                patch.object(node.rospy, "get_param", side_effect=lambda name, default: "bad-host" if name == "~host" else default), \
                patch.object(node, "DashboardObserver") as observer:
            with self.assertRaisesRegex(ValueError, "Dashboard host"):
                asyncio.run(node.serve())
        observer.assert_not_called()
