"""The optional observer follows current navigation topics without motion authority."""
import json
import unittest
from unittest.mock import Mock, patch
from drone_sorting.dashboard.observer import DashboardObserver
from drone_sorting.interfaces import ros_topics


class DashboardObserverTests(unittest.TestCase):
    def test_current_navigation_supplies_workflow_and_diagnostics(self):
        metrics=Mock()
        with patch('rospy.Subscriber') as subscribe:
            observer=DashboardObserver(metrics)
        self.assertEqual(len(subscribe.call_args_list),6)
        subscribed_topics = [c.args[0] for c in subscribe.call_args_list]
        self.assertNotIn('/drone/local_planner/status', subscribed_topics)
        self.assertIn(ros_topics.PPO_VISUAL, subscribed_topics)
        data=dict(reset_sequence=0,state='NAVIGATING',reason='MOVING')
        observer.receive_navigation(json.dumps(data))
        metrics.accept_workflow.assert_called_once_with(data)
        metrics.accept_diagnostic.assert_called_once_with(data)
        ppo_callback = next(c.args[2] for c in subscribe.call_args_list if c.args[0] == ros_topics.PPO_VISUAL)
        ppo_payload = dict(session='s', reset_sequence=0, stamp=1., active=False, reason='initial',
                           heading_rad=0., chosen_turn_deg=0., slice_probs=[0.] * 5)
        ppo_callback(Mock(data=json.dumps(ppo_payload)))
        metrics.accept_ppo_visual.assert_called_once_with(ppo_payload)
        with patch('rospy.logwarn_throttle') as warn:
            ppo_callback(Mock(data='not-json'))
        warn.assert_called_once()
        observer.close()
        self.assertEqual(subscribe.return_value.unregister.call_count,6)
