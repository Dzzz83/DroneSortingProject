"""Pilot tensor and hybrid-action boundaries, independent of the native runtime."""
from types import SimpleNamespace
import unittest
from unittest.mock import patch
import numpy as np
from drone_sorting.mapping import ppo_pilot_policy


def tensor(name, shape):
    return SimpleNamespace(name=name, shape=['batch', *shape])


class PilotPolicyTests(unittest.TestCase):
    def setUp(self):
        self.runtime_patch = patch.object(ppo_pilot_policy, 'import_module')
        self.runtime = self.runtime_patch.start().return_value
        self.addCleanup(self.runtime_patch.stop)
        self.session = self.runtime.InferenceSession.return_value
        self.session.get_inputs.return_value = [tensor('obs_0', (5, 64, 64)),
            tensor('obs_1', (28,)), tensor('action_masks', (2,))]
        self.session.get_outputs.return_value = [tensor('deterministic_continuous_actions', (1,)),
                                                tensor('deterministic_discrete_actions', (1,))]
        self.session.run.return_value = [np.array([[.25]], dtype=np.float32), np.array([[1]])]

    def test_signed_spatial_values_and_both_action_branches_survive(self):
        grid = np.zeros((1, 5, 64, 64), dtype=np.float32)
        grid[0, 2, 0, 0], grid[0, 3, 0, 0] = -.5, .75
        vector = np.zeros((1, 28), dtype=np.float32)
        policy = ppo_pilot_policy.PilotPolicy('unused')
        for choice in (0, 1):
            self.session.run.return_value[1] = np.array([[choice]])
            turn, move = policy([vector, grid])
            self.assertEqual((turn.item(), move.item()), (.25, choice))
        feed = self.session.run.call_args[0][1]
        self.assertEqual(feed['obs_0'][0, 2, 0, 0], -.5)
        self.assertEqual(feed['obs_0'][0, 3, 0, 0], .75)
        np.testing.assert_array_equal(feed['action_masks'], [[1., 1.]])

    def test_shared_48_model_requires_matching_spatial_shape(self):
        self.session.get_inputs.return_value = [tensor('obs_0', (5, 48, 48)), tensor('obs_1', (28,))]
        policy = ppo_pilot_policy.PilotPolicy('unused')
        self.assertEqual(policy.side, 48)
        vector = np.zeros((1, 28), dtype=np.float32)
        grid = np.zeros((1, 5, 48, 48), dtype=np.float32)
        grid[0, 2, 12, 18] = -.75
        policy([vector, grid])
        self.assertEqual(self.session.run.call_args[0][1]['obs_0'][0, 2, 12, 18], -.75)
        with self.assertRaises(ValueError):
            policy([vector, np.zeros((1, 5, 64, 64))])
        self.session.get_inputs.return_value = [tensor('obs_0', (5, 47, 47)), tensor('obs_1', (28,))]
        with self.assertRaises(ValueError):
            ppo_pilot_policy.PilotPolicy('unused')

    def test_recovery_network_is_separate_and_never_pads_v1(self):
        self.session.get_inputs.return_value = [tensor('obs_0', (5, 48, 48)), tensor('obs_1', (32,))]
        policy = ppo_pilot_policy.PilotPolicy('unused')
        self.assertEqual(policy.vector_size, 32)
        policy([np.zeros((1, 5, 48, 48)), np.zeros((1, 32))])
        with self.assertRaises(ValueError):
            policy([np.zeros((1, 5, 48, 48)), np.zeros((1, 28))])

    def test_stacked_mlp_does_not_require_a_grid(self):
        self.session.get_inputs.return_value = [tensor('obs_0', (76,)), tensor('action_masks', (2,))]
        policy = ppo_pilot_policy.PilotPolicy('unused')
        self.assertFalse(policy.cnn)
        policy([np.zeros((1, 76))])

    def test_rejects_malformed_or_nonfinite_inputs(self):
        policy = ppo_pilot_policy.PilotPolicy('unused')
        for arrays in ([np.zeros((1, 28))], [np.zeros((1, 5, 64, 64)), np.zeros((2, 28))],
                       [np.zeros((1, 5, 64, 64)), np.full((1, 28), np.nan)]):
            with self.subTest(shapes=[a.shape for a in arrays]):
                with self.assertRaises(ValueError):
                    policy(arrays)

    def test_rejects_invalid_discrete_or_nonfinite_turns(self):
        policy = ppo_pilot_policy.PilotPolicy('unused')
        for turn, move in ((np.nan, 0), (.2, -1), (.2, 2), (.2, .5)):
            self.session.run.return_value = [np.array([[turn]]), np.array([[move]])]
            with self.subTest(turn=turn, move=move):
                with self.assertRaisesRegex(ValueError, 'Invalid pilot'):
                    policy([np.zeros((1, 5, 64, 64)), np.zeros((1, 28))])

    def test_rejects_wrong_model_contract(self):
        self.session.get_inputs.return_value = [tensor('obs_0', (39,))]
        with self.assertRaisesRegex(ValueError, 'observation contract'):
            ppo_pilot_policy.PilotPolicy('unused')

    def test_distribution_inspection_exposes_mu_log_sigma_and_softmax_probs(self):
        self.session.get_inputs.return_value = [tensor('obs_0', (5, 48, 48)), tensor('obs_1', (28,))]
        self.session.get_outputs.return_value = [
            tensor('deterministic_continuous_actions', (1,)),
            tensor('deterministic_discrete_actions', (1,)),
            tensor('/_continuous_distribution/mu/Gemm_output_0', (1,)),
            tensor('/_continuous_distribution/Add_output_0', (1,)),
            tensor('/_discrete_distribution/Softmax_output_0', (2,)),
        ]
        self.session.run.return_value = [
            np.array([[1.]], np.float32),
            np.array([[0]], np.int32),
            np.array([[3.4]], np.float32),
            np.array([[-.2]], np.float32),
            np.array([[.72, .28]], np.float32),
        ]
        policy = ppo_pilot_policy.PilotPolicy('unused', inspect_distribution=True)
        turn, move, mu, log_sigma, probs = policy.predict_distribution(
            [np.zeros((1, 28), np.float32), np.zeros((1, 5, 48, 48), np.float32)])
        self.assertEqual((turn.item(), move.item()), (1., 0))
        self.assertAlmostEqual(float(mu[0, 0]), 3.4, places=5)
        self.assertAlmostEqual(float(log_sigma[0, 0]), -.2, places=5)
        np.testing.assert_allclose(probs, [[.72, .28]], atol=1e-6)

        plain = ppo_pilot_policy.PilotPolicy('unused', inspect_distribution=False)
        with self.assertRaisesRegex(ValueError, 'not enabled'):
            plain.predict_distribution([np.zeros((1, 28), np.float32), np.zeros((1, 5, 48, 48), np.float32)])

    def test_real_pilot_onnx_softmax_and_mu_match_reference(self):
        import math
        from pathlib import Path
        candidate = Path(__file__).resolve().parents[1] / 'build/i9-recovery-transfer-20261223/experiment/attempt-001-stage-1/model.onnx'
        if not candidate.is_file():
            self.skipTest('Local pilot ONNX checkpoint not present')
        self.runtime_patch.stop()
        try:
            policy = ppo_pilot_policy.PilotPolicy(str(candidate), inspect_distribution=True)
            obs = [np.zeros((1, policy.vector_size), np.float32),
                   np.zeros((1, 5, policy.side, policy.side), np.float32)]
            turn, move, mu, log_sigma, probs = policy.predict_distribution(obs)
            self.assertAlmostEqual(float(turn[0, 0]), float(np.clip(mu[0, 0] / 3., -1., 1.)), places=6)
            self.assertAlmostEqual(float(probs.sum()), 1., places=6)
            self.assertEqual(int(move[0, 0]), int(np.argmax(probs[0])))
            self.assertTrue(math.isfinite(float(log_sigma[0, 0])))
        finally:
            self.runtime_patch.start()


if __name__ == '__main__':
    unittest.main()
