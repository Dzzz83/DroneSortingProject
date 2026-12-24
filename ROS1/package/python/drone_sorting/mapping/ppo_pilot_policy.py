"""Strict CPU adapter for checkpoint pilot exports; has no movement authority.

Pilot tensors are CHW: occupancy, loaded restriction, signed ROS X/Y velocity,
validity. Branch 0 waits and branch 1 moves. Round 6 uses its existing adapter.
"""
from importlib import import_module
import numpy as np


class PilotPolicy:
    def __init__(self, path):
        runtime = import_module('onnxruntime')
        options = runtime.SessionOptions()
        options.intra_op_num_threads = 1
        options.inter_op_num_threads = 1
        self.session = runtime.InferenceSession(str(path), sess_options=options,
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

    def __call__(self, observations):
        """Accept ML-Agents batched observations, preserving signed float channels."""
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
        turn, move = self.session.run(self.outputs, feed)
        if (turn.shape != (batch, 1) or move.shape != (batch, 1)
                or not np.isfinite(turn).all() or not np.isfinite(move).all()
                or not np.isin(move, (0, 1)).all()):
            raise ValueError('Invalid pilot turn or Move/Wait action')
        return np.clip(turn, -1., 1.), move.astype(np.int32)
