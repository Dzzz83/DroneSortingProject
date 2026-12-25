"""Round 6 observation encoding and deterministic CPU inference.

Unity bearings and turns are clockwise about +Y; ROS headings are
counter-clockwise about +Z. This module has no navigation or movement authority.
"""
from importlib import import_module
import math
from pathlib import Path
from typing import Dict, List, Optional, Tuple

import numpy as np

# Must match SafetyBox.cs, TrailMemory.cs and DroneAvoidanceAgent.cs (round 6).
DIRECTIONS = 16
TRAVEL_RANGE = 2.0
TRAVEL_STEP = .125
# The live loaded box. The shipped round 6 policy trained with a smaller one (1.55 x 1.40 m, .47 m
# above) and was then checked offline and live with this box; new training uses this box.
VALIDATED_ENVELOPE = dict(half_x=1.58, half_y=1.58, below=1.50, above=.772)
MAX_TURN_RATE = math.radians(120.)
TRAINED_SPEEDS = (.3, .6)
GOAL_SCALE = 20.
BASE_INPUTS = DIRECTIONS + 5          # round 5 models stop here
INPUTS = BASE_INPUTS + DIRECTIONS + 2  # plus TrailMemory
# Five 4.8 deg sectors across [-12, +12] deg correspond to [-3, -1.8, -0.6, 0.6, 1.8, 3]
# in the actor's unclipped Gaussian space; tails beyond [-3, 3] fold into edge slices.
_SLICE_BOUNDARIES = (-1.8, -0.6, 0.6, 1.8)
_INV_SQRT2 = 1.0 / math.sqrt(2.0)


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def slice_probabilities(mu: float, log_sigma: float) -> Tuple[float, float, float, float, float]:
    """Exact 5-slice steering probabilities from unclipped Gaussian (mu, log_sigma)."""
    if not math.isfinite(mu) or not math.isfinite(log_sigma):
        raise ValueError('Nonfinite PPO distribution parameters')
    if log_sigma < -50.0:
        cdfs = [0.0 if boundary < mu else 1.0 for boundary in _SLICE_BOUNDARIES]
    else:
        sigma = math.exp(log_sigma)
        scale = _INV_SQRT2 / sigma
        cdfs = [0.5 * (1.0 + math.erf((boundary - mu) * scale)) for boundary in _SLICE_BOUNDARIES]
    raw = (
        max(0.0, cdfs[0]),
        max(0.0, cdfs[1] - cdfs[0]),
        max(0.0, cdfs[2] - cdfs[1]),
        max(0.0, cdfs[3] - cdfs[2]),
        max(0.0, 1.0 - cdfs[3]),
    )
    total = sum(raw)
    if total <= 0.0:
        return (0.2, 0.2, 0.2, 0.2, 0.2)
    return (
        raw[0] / total,
        raw[1] / total,
        raw[2] / total,
        raw[3] / total,
        raw[4] / total,
    )


def build_visual_payload(
    heading_rad: float,
    turn: float,
    period: float,
    mu: float,
    log_sigma: float,
    *,
    move_prob: Optional[float] = None,
    wait_prob: Optional[float] = None,
) -> dict:
    """Build display-only PPO fan state around pre-turn ROS heading."""
    payload = dict(
        heading_rad=float(heading_rad),
        chosen_turn_deg=float(turn * math.degrees(MAX_TURN_RATE * period)),
        slice_probs=list(slice_probabilities(mu, log_sigma)),
    )
    if move_prob is not None and wait_prob is not None:
        payload['move_prob'] = float(move_prob)
        payload['wait_prob'] = float(wait_prob)
    return payload


def _iter_protobuf_fields(buf: bytes, decoder):
    pos = 0
    end = len(buf)
    while pos < end:
        tag, pos = decoder._DecodeVarint(buf, pos)
        field_num, wire_type = tag >> 3, tag & 7
        if wire_type == 0:
            value, pos = decoder._DecodeVarint(buf, pos)
            yield field_num, wire_type, value
        elif wire_type == 2:
            length, pos = decoder._DecodeVarint(buf, pos)
            yield field_num, wire_type, buf[pos:pos + length]
            pos += length
        elif wire_type == 5:
            yield field_num, wire_type, buf[pos:pos + 4]
            pos += 4
        elif wire_type == 1:
            yield field_num, wire_type, buf[pos:pos + 8]
            pos += 8
        else:
            raise ValueError(f'Unsupported protobuf wire type: {wire_type}')


def _encode_ld(field_num: int, payload: bytes, encoder) -> bytes:
    return (encoder._VarintBytes((field_num << 3) | 2)
            + encoder._VarintBytes(len(payload))
            + payload)


def _float_value_info(name: str, encoder) -> bytes:
    # ValueInfoProto(name=1, type=TypeProto(tensor_type=1 -> Tensor(elem_type=1 -> FLOAT)))
    tensor_type = encoder._VarintBytes((1 << 3) | 0) + encoder._VarintBytes(1)
    type_proto = _encode_ld(1, tensor_type, encoder)
    return _encode_ld(1, name.encode('utf-8'), encoder) + _encode_ld(2, type_proto, encoder)


def _decode_graph_nodes(graph_bytes: bytes, decoder) -> Tuple[Dict[str, Tuple[str, List[str]]], set]:
    producers: Dict[str, Tuple[str, List[str]]] = {}
    outputs = set()
    for field_num, _, value in _iter_protobuf_fields(graph_bytes, decoder):
        if field_num == 1:
            inputs: List[str] = []
            node_outputs: List[str] = []
            op_type = ''
            for node_field, _, node_value in _iter_protobuf_fields(value, decoder):
                if node_field == 1:
                    inputs.append(node_value.decode('utf-8'))
                elif node_field == 2:
                    node_outputs.append(node_value.decode('utf-8'))
                elif node_field == 4:
                    op_type = node_value.decode('utf-8')
            for out_name in node_outputs:
                producers[out_name] = (op_type, inputs)
        elif field_num == 12:
            for info_field, _, info_value in _iter_protobuf_fields(value, decoder):
                if info_field == 1:
                    outputs.add(info_value.decode('utf-8'))
    return producers, outputs


def _trace_continuous_tensors(producers: Dict[str, Tuple[str, List[str]]]) -> Tuple[Optional[str], Optional[str]]:
    mu_name: Optional[str] = None
    tensor = 'deterministic_continuous_actions'
    while tensor in producers and producers[tensor][0] == 'Identity':
        tensor = producers[tensor][1][0]
    if tensor in producers and producers[tensor][0] == 'Div':
        tensor = producers[tensor][1][0]
    if tensor in producers and producers[tensor][0] == 'Clip':
        mu_name = producers[tensor][1][0]
    if mu_name is None and '/_continuous_distribution/mu/Gemm_output_0' in producers:
        mu_name = '/_continuous_distribution/mu/Gemm_output_0'

    log_sigma_name: Optional[str] = None
    sample_tensor = 'continuous_actions'
    while sample_tensor in producers and producers[sample_tensor][0] == 'Identity':
        sample_tensor = producers[sample_tensor][1][0]
    if sample_tensor in producers and producers[sample_tensor][0] == 'Div':
        sample_tensor = producers[sample_tensor][1][0]
    if sample_tensor in producers and producers[sample_tensor][0] == 'Clip':
        sample_tensor = producers[sample_tensor][1][0]
    if sample_tensor in producers and producers[sample_tensor][0] == 'Add':
        for branch_in in producers[sample_tensor][1]:
            if branch_in in producers and producers[branch_in][0] == 'Mul':
                for mul_in in producers[branch_in][1]:
                    if mul_in in producers and producers[mul_in][0] == 'Exp':
                        log_sigma_name = producers[mul_in][1][0]
    if log_sigma_name is None and '/_continuous_distribution/Add_output_0' in producers:
        log_sigma_name = '/_continuous_distribution/Add_output_0'
    return mu_name, log_sigma_name


def _trace_softmax_tensor(producers: Dict[str, Tuple[str, List[str]]]) -> Optional[str]:
    tensor = 'deterministic_discrete_actions'
    while tensor in producers and producers[tensor][0] in ('Identity', 'Concat'):
        tensor = producers[tensor][1][0]
    if tensor in producers and producers[tensor][0] == 'ArgMax':
        tensor = producers[tensor][1][0]
    if tensor in producers and producers[tensor][0] == 'Softmax':
        return tensor
    if '/_discrete_distribution/Softmax_output_0' in producers:
        return '/_discrete_distribution/Softmax_output_0'
    return None


def expose_distribution_outputs(
    raw_bytes: bytes, *, discrete: bool = False
) -> Tuple[bytes, str, str, Optional[str]]:
    """Expose ML-Agents unclipped mu, log_sigma, and optional Softmax outputs in-memory."""
    try:
        decoder = import_module('google.protobuf.internal.decoder')
        encoder = import_module('google.protobuf.internal.encoder')
    except (ImportError, OSError) as error:
        raise ValueError('PPO visual needs protobuf: pip3 install "protobuf<4"') from error

    mu_name: Optional[str] = None
    log_sigma_name: Optional[str] = None
    softmax_name: Optional[str] = None
    out_chunks: List[bytes] = []
    found_graph = False
    for field_num, wire_type, value in _iter_protobuf_fields(raw_bytes, decoder):
        if field_num == 7 and wire_type == 2:
            found_graph = True
            producers, existing_outputs = _decode_graph_nodes(value, decoder)
            mu_name, log_sigma_name = _trace_continuous_tensors(producers)
            if mu_name is None or log_sigma_name is None:
                raise ValueError('Cannot locate PPO continuous distribution outputs in ONNX model')
            extra_outputs = [mu_name, log_sigma_name]
            if discrete:
                softmax_name = _trace_softmax_tensor(producers)
                if softmax_name is None:
                    raise ValueError('Cannot locate PPO discrete Softmax output in ONNX model')
                extra_outputs.append(softmax_name)
            graph_chunks = [value]
            for name in extra_outputs:
                if name not in existing_outputs:
                    graph_chunks.append(_encode_ld(12, _float_value_info(name, encoder), encoder))
            out_chunks.append(_encode_ld(7, b''.join(graph_chunks), encoder))
        elif wire_type == 0:
            out_chunks.append(encoder._VarintBytes((field_num << 3) | 0) + encoder._VarintBytes(value))
        elif wire_type == 2:
            out_chunks.append(_encode_ld(field_num, value, encoder))
        elif wire_type == 5:
            out_chunks.append(encoder._VarintBytes((field_num << 3) | 5) + value)
        elif wire_type == 1:
            out_chunks.append(encoder._VarintBytes((field_num << 3) | 1) + value)
    if not found_graph or mu_name is None or log_sigma_name is None:
        raise ValueError('Invalid ONNX model graph for PPO distribution inspection')
    return b''.join(out_chunks), mu_name, log_sigma_name, softmax_name


def volumes_free(clearance, points):
    """ObservedClearance.volume_free for an (N, 3) array of positions at once."""
    e, r = clearance.envelope, clearance.resolution
    epsilon = r * 1e-8
    below = np.array((e.half_x, e.half_y, e.below))
    above = np.array((e.half_x, e.half_y, e.above))
    low = np.floor((points - below + epsilon) / r).astype(int) - clearance.lower
    high = np.floor((points + above - epsilon) / r).astype(int) - clearance.lower + 1
    shape = np.array(clearance.prefix.shape) - 1
    inside = np.all((low >= 0) & (high <= shape), axis=1)
    free = np.zeros(len(points), dtype=bool)
    (x, y, z), (X, Y, Z) = low[inside].T, high[inside].T
    p = clearance.prefix
    count = (p[X, Y, Z] - p[x, Y, Z] - p[X, y, Z] - p[X, Y, z]
             + p[x, y, Z] + p[x, Y, z] + p[X, y, z] - p[x, y, z])
    free[inside] = count == (X - x) * (Y - y) * (Z - z)
    return free


def free_travel(clearance, position, heading, travel_range=TRAVEL_RANGE):
    """Metres the envelope can move in each direction: heading first, then clockwise
    seen from above, in TRAVEL_STEP increments up to travel_range."""
    angles = heading - np.arange(DIRECTIONS) * 2 * math.pi / DIRECTIONS
    steps = np.arange(1, round(travel_range / TRAVEL_STEP) + 1) * TRAVEL_STEP
    offsets = np.stack((np.outer(np.cos(angles), steps), np.outer(np.sin(angles), steps),
                        np.zeros((DIRECTIONS, len(steps)))), axis=2)
    free = volumes_free(clearance, (np.asarray(position) + offsets).reshape(-1, 3))
    reached = np.cumprod(free.reshape(DIRECTIONS, -1), axis=1).sum(axis=1)
    return reached * TRAVEL_STEP


def observation(travel, bearing_ros, goal_distance, speed, last_turn, speeds=TRAINED_SPEEDS, travel_range=TRAVEL_RANGE):
    """Build the vector exactly as DroneAvoidanceAgent.CollectObservations."""
    bearing_unity = -bearing_ros
    low, high = speeds
    return np.asarray([
        *(travel / travel_range), math.sin(bearing_unity), math.cos(bearing_unity),
        min(max(goal_distance / GOAL_SCALE, 0.), 1.),
        min(max((speed - low) / (high - low), 0.), 1.), last_turn], dtype=np.float32)


class OnnxPolicy:
    """Deterministic action from an ML-Agents ONNX export."""

    def __init__(self, path, sizes=(BASE_INPUTS, INPUTS), inspect_distribution=False):
        try:
            onnxruntime = import_module('onnxruntime')  # Optional outside PPO.
        except (ImportError, OSError) as error:
            raise ValueError('PPO needs onnxruntime: pip3 install onnxruntime==1.9.0 "protobuf<4"') from error
        self.inspect_distribution = bool(inspect_distribution)
        self.mu_output: Optional[str] = None
        self.log_sigma_output: Optional[str] = None
        model_source: object = path
        if self.inspect_distribution and Path(str(path)).is_file():
            model_source, self.mu_output, self.log_sigma_output, _ = (
                expose_distribution_outputs(Path(str(path)).read_bytes(), discrete=False))
        # Native runtime errors do not inherit ValueError. Convert them at the
        # boundary so the controller reports a hold instead of losing its node.
        try:
            self.session = onnxruntime.InferenceSession(model_source, providers=['CPUExecutionProvider'])
        except Exception as error:
            raise ValueError(f'Cannot load PPO model {path}: {error}') from error
        inputs = self.session.get_inputs()
        if len(inputs) != 1 or len(inputs[0].shape) != 2 or inputs[0].shape[-1] not in sizes:
            raise ValueError('PPO expects one input with %s features' % ' or '.join(map(str, sizes)))
        self.input = inputs[0].name
        self.size = inputs[0].shape[-1]
        self.output = 'deterministic_continuous_actions'
        outputs = {output.name: output.shape for output in self.session.get_outputs()}
        shape = outputs.get(self.output, [])
        if len(shape) != 2 or shape[-1] != 1:
            raise ValueError('PPO expects one deterministic continuous turn action')
        if self.inspect_distribution:
            if self.mu_output is None:
                self.mu_output = next(
                    (n for n in ('/_continuous_distribution/mu/Gemm_output_0', 'mu') if n in outputs), None)
            if self.log_sigma_output is None:
                self.log_sigma_output = next(
                    (n for n in ('/_continuous_distribution/Add_output_0', 'log_sigma') if n in outputs), None)
            if not (self.mu_output in outputs and self.log_sigma_output in outputs):
                raise ValueError('PPO distribution outputs unavailable')

    def __call__(self, values):
        try:
            action = self.session.run([self.output], {self.input: values[None, :self.size]})[0]
        except Exception as error:
            raise ValueError(f'PPO inference failed: {error}') from error
        if action.shape != (1, 1) or not math.isfinite(action[0, 0]):
            raise ValueError('Invalid PPO turn action')
        return float(np.clip(action[0, 0], -1., 1.))

    def predict_distribution(self, values) -> Tuple[float, float, float]:
        """Return (clipped_turn, unclipped_mu, log_sigma) from the same forward pass."""
        if not self.inspect_distribution or self.mu_output is None or self.log_sigma_output is None:
            raise ValueError('PPO distribution inspection is not enabled')
        try:
            action, mu, log_sigma = self.session.run(
                [self.output, self.mu_output, self.log_sigma_output],
                {self.input: values[None, :self.size]})
        except Exception as error:
            raise ValueError(f'PPO inference failed: {error}') from error
        if (action.shape != (1, 1) or not math.isfinite(action[0, 0])
                or mu.shape != (1, 1) or not math.isfinite(mu[0, 0])
                or log_sigma.shape != (1, 1) or not math.isfinite(log_sigma[0, 0])):
            raise ValueError('Invalid PPO distribution output')
        return float(np.clip(action[0, 0], -1., 1.)), float(mu[0, 0]), float(log_sigma[0, 0])
