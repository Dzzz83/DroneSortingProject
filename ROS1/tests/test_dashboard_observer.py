"""The optional observer follows current navigation topics without motion authority."""
import json
import unittest
from unittest.mock import Mock, patch
from drone_sorting.dashboard.observer import DashboardObserver


class DashboardObserverTests(unittest.TestCase):
    def test_current_navigation_supplies_workflow_and_diagnostics(self):
        metrics=Mock()
        with patch('rospy.Subscriber') as subscribe:
            observer=DashboardObserver(metrics)
        self.assertEqual(len(subscribe.call_args_list),4)
        self.assertNotIn('/drone/local_planner/status',[c.args[0] for c in subscribe.call_args_list])
        data=dict(reset_sequence=0,state='NAVIGATING',reason='MOVING')
        observer.receive_navigation(json.dumps(data))
        metrics.accept_workflow.assert_called_once_with(data)
        metrics.accept_diagnostic.assert_called_once_with(data)
        observer.close()
        self.assertEqual(subscribe.return_value.unregister.call_count,4)
