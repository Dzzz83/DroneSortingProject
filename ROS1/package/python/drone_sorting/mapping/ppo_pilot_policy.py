"""Strict CPU adapter for checkpoint pilot exports; has no movement authority.

Pilot tensors are CHW: occupancy, loaded restriction, signed ROS X/Y velocity,
validity. Branch 0 waits and branch 1 moves. Round 6 uses its existing adapter.
"""
from importlib import import_module
from pathlib import Path
import numpy as np

from drone_sorting.mapping.ppo_policy import expose_distribution_outputs


class PilotPolicy:
    def __init__(self, path, inspect_distribution=False):
        runtime = import_module('onnxruntime')
        options = runtime.SessionOptions()
        options.intra_op_num_threads = 1
        options.inter_op_num_threads = 1
        self.inspect_distribution = bool(inspect_distribution)
        self.mu_output = None
        self.log_sigma_output = None
        self.softmax_output = None
        model_source = str(path)
        if self.inspect_distribution and Path(model_source).is_file():
            model_source, self.mu_output, self.log_sigma_output, self.softmax_output = (
                expose_distribution_outputs(Path(model_source).read_bytes(), discrete=True))
        self.session = runtime.InferenceSession(model_source, sess_options=options,
                                                providers=['CPUExecutionProvider'])
        self.inputs = self.session.get_inputs()
        shapes = [tuple(value.shape[1:]) for value in self.inputs if value.name != 'action_masks']
        if sorted(shapes, key=len) not in ([(28,), (5, 64, 64)], [(28,), (5, 48, 48)], [(32,), (5, 48, 48)], [(76,)]):
            raise ValueError('Unsupported pilot observation contract')
        self.vector_size = next(shape[0] for shape in shapes if len(shape) == 1)
        self.cnn = len(shapes) == 2
        self.side = next((shape[1] for shape in shapes if len(shape) == 3), None)
        outputs = {value.name: tuple(value.shape[1:]) for value in self.session.get_outputs()}
        self.outputs = ['deterministic_continuous_actions', 'deterministic_discrete_actions']
        if any(outputs.get(name) != (1,) for name in self.outputs):
            raise ValueError('Pilot requires one deterministic turn and one Move/Wait branch')
        masks = [value for value in self.inputs if value.name == 'action_masks']
        if masks and tuple(masks[0].shape[1:]) != (2,):
            raise ValueError('Pilot requires exactly two Move/Wait choices')
        if self.inspect_distribution:
            if self.mu_output is None:
                self.mu_output = next(
                    (n for n in ('/_continuous_distribution/mu/Gemm_output_0', 'mu') if n in outputs), None)
            if self.log_sigma_output is None:
                self.log_sigma_output = next(
                    (n for n in ('/_continuous_distribution/Add_output_0', 'log_sigma') if n in outputs), None)
            if self.softmax_output is None:
                self.softmax_output = next(
                    (n for n in ('/_discrete_distribution/Softmax_output_0', 'discrete_probs') if n in outputs), None)
            if not (self.mu_output in outputs and self.log_sigma_output in outputs and self.softmax_output in outputs):
                raise ValueError('Pilot distribution outputs unavailable')

    def _build_feed(self, observations):
        values = {tuple(array.shape[1:]): np.asarray(array, dtype=np.float32)
                  for array in observations}
        if len(values) != len(observations):
            raise ValueError('Duplicate pilot observation shapes')
        feed = {}
        batches = {len(array) for array in values.values()}
        if len(batches) != 1 or not batches or next(iter(batches)) <= 0:
            raise ValueError('Invalid pilot batch sizes')
        batch = next(iter(batches))
        for value in self.inputs:
            shape = tuple(value.shape[1:])
            if value.name == 'action_masks':
                feed[value.name] = np.ones((batch, 2), dtype=np.float32)
            elif shape in values and np.isfinite(values[shape]).all():
                feed[value.name] = values.pop(shape)
            else:
                raise ValueError('Missing, malformed or nonfinite pilot observation')
        if values:
            raise ValueError('Unexpected pilot observation')
        return feed, batch

    def __call__(self, observations):
        """Accept ML-Agents batched observations, preserving signed float channels."""
        feed, batch = self._build_feed(observations)
        turn, move = self.session.run(self.outputs, feed)
        if (turn.shape != (batch, 1) or move.shape != (batch, 1)
                or not np.isfinite(turn).all() or not np.isfinite(move).all()
                or not np.isin(move, (0, 1)).all()):
            raise ValueError('Invalid pilot turn or Move/Wait action')
        return np.clip(turn, -1., 1.), move.astype(np.int32)

    def predict_distribution(self, observations):
        """Return deterministic actions plus unclipped mu, log_sigma, and Move/Wait Softmax probs."""
        if not self.inspect_distribution or self.mu_output is None or self.log_sigma_output is None or self.softmax_output is None:
            raise ValueError('Pilot distribution inspection is not enabled')
        feed, batch = self._build_feed(observations)
        turn, move, mu, log_sigma, probs = self.session.run(
            [*self.outputs, self.mu_output, self.log_sigma_output, self.softmax_output], feed)
        if (turn.shape != (batch, 1) or move.shape != (batch, 1)
                or not np.isfinite(turn).all() or not np.isfinite(move).all()
                or not np.isin(move, (0, 1)).all()
                or mu.shape != (batch, 1) or not np.isfinite(mu).all()
                or not np.isfinite(log_sigma).all()
                or probs.shape != (batch, 2) or not np.isfinite(probs).all()
                or np.any(probs < 0.)):
            raise ValueError('Invalid pilot distribution output')
        # Fixed log_sigma may retain shape (1, 1) when batch > 1.
        log_sigma_arr = np.broadcast_to(log_sigma, (batch, 1)).astype(np.float32)
        return np.clip(turn, -1., 1.), move.astype(np.int32), mu, log_sigma_arr, probs
