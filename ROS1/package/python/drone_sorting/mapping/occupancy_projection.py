"""Five world-aligned CHW channels from the current 3D evidence only.

Channels are raw occupancy, loaded clearance restriction, ROS X/Y m/s and
validity. Spatial axes are ROS Y then X. Unknown footprint edges are restricted.
No scaling, memory, future path or movement authorization is introduced here.
"""
import math
import numpy as np


def project_loaded_grid(evidence, altitude, envelope, resolution=.25):
    """Project one loaded vertical span, retaining signed instantaneous velocity.

    Candidate roots lie at horizontal cell centres and the measured ROS altitude.
    Validity requires the complete loaded footprint and known velocity throughout
    the raw vertical column. Unknown velocity does not erase physical occupancy.
    """
    if not math.isfinite(altitude):
        raise ValueError('projection altitude must be finite')
    extents = (envelope.half_x, envelope.half_y, envelope.below, envelope.above)
    if not all(math.isfinite(value) and value > 0 for value in extents):
        raise ValueError('projection requires positive finite loaded extents')
    states = evidence.states
    nx, ny, nz = states.shape
    channels = np.zeros((5, ny, nx), dtype=np.float32)
    channels[1] = 1
    low = math.floor((altitude - envelope.below + resolution * 1e-8) / resolution) - evidence.lower[2]
    high = math.floor((altitude + envelope.above - resolution * 1e-8) / resolution) - evidence.lower[2]
    if low < 0 or high >= nz:
        return channels
    column = states[:, :, low:high + 1]
    occupied = np.any(column == 2, axis=2)
    known = np.all(column != 0, axis=2)
    channels[0] = occupied.T
    # Integral image of blocked columns gives the same full rectangular footprint
    # as ObservedClearance, without a Python call per candidate root.
    blocked = ~np.all(column == 1, axis=2)
    prefix = np.pad(blocked.astype(np.int32), ((1, 0), (1, 0))).cumsum(0).cumsum(1)
    x = np.arange(nx)
    y = np.arange(ny)
    xlo = np.floor(x + .5 - envelope.half_x / resolution + 1e-8).astype(int)
    xhi = np.floor(x + .5 + envelope.half_x / resolution - 1e-8).astype(int) + 1
    ylo = np.floor(y + .5 - envelope.half_y / resolution + 1e-8).astype(int)
    yhi = np.floor(y + .5 + envelope.half_y / resolution - 1e-8).astype(int) + 1
    covered = ((xlo >= 0) & (xhi <= nx))[:, None] & ((ylo >= 0) & (yhi <= ny))[None, :]
    a, b = np.clip(xlo, 0, nx), np.clip(xhi, 0, nx)
    c, d = np.clip(ylo, 0, ny), np.clip(yhi, 0, ny)
    counts = prefix[b[:, None], d] - prefix[a[:, None], d] - prefix[b[:, None], c] + prefix[a[:, None], c]
    channels[1] = ((counts != 0) | ~covered).T
    if evidence.velocity_indices is None:
        return channels  # Legacy evidence has no velocity validity claim.
    references = evidence.velocity_indices[:, :, low:high + 1]
    table = evidence.velocities
    valid = np.all(evidence.velocity_valid[references], axis=2)
    speeds = np.sum(table * table, axis=1)
    # Equal speeds retain the first (lowest Z) voxel; voxel overlaps were already
    # resolved by the producer's stable collider-ID tie break.
    selected = np.argmax(speeds[references], axis=2)
    index = np.take_along_axis(references, selected[:, :, None], axis=2)[:, :, 0]
    channels[2] = table[index, 0].T
    channels[3] = table[index, 1].T
    channels[4] = (known & covered & valid).T
    return channels
