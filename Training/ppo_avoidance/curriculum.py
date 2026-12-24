"""Frozen curriculum targets and fail-closed evaluation gates (no trainer imports)."""
import math

STAGES = (
    ('open_navigation', .98, 500_000),
    ('static_clutter', .95, 1_000_000),
    ('complex_layouts', .90, 2_000_000),
    ('one_mover', .90, 2_000_000),
    ('multiple_movers', .85, 3_000_000),
    ('mixed_traffic_layouts', .90, 5_000_000),
)
CONTRACT = dict(name='shared_move_wait_v1', vector=28, grid=[5, 48, 48],
                voxel_shape=[48, 48, 24], resolution_m=.25, decision_seconds=.1,
                channels=['occupancy', 'loaded_restriction', 'ros_vx_m_s', 'ros_vy_m_s', 'validity'],
                spatial_axes=['ROS_Y', 'ROS_X'], turn='clockwise Unity Y, 120 degrees/s',
                branches=['Wait', 'Move'], speed_m_s=[.3, 2.], timeout_seconds=300,
                transition_seconds=.08, rehearsal_probability=.2)


def evaluation_passes(report, stage, seed):
    """Require a complete, unique 100-episode set, target success and no contacts.

    No inference from terminal/interrupted flags: Unity supplies explicit outcome
    metrics because contact and simulation timeout both call EndEpisode.
    """
    if stage < 1 or stage > len(STAGES):
        return False
    records = report.get('episodes', [])
    if report.get('stage') != stage or report.get('seed') != seed or len(records) != 100:
        return False
    if {record.get('episode') for record in records} != set(range(100)):
        return False
    for record in records:
        if record.get('stage') != stage or record.get('outcome') not in ('goal', 'timeout'):
            return False
        for key in ('seconds', 'waiting_seconds', 'rejections'):
            value = record.get(key)
            if not isinstance(value, (int, float)) or not math.isfinite(value) or value < 0:
                return False
    successes = sum(record['outcome'] == 'goal' for record in records)
    return successes >= math.ceil(STAGES[stage - 1][1] * 100)


def paired_evaluations_pass(reports, stage, seeds):
    if len(reports) != 2 or len(seeds) != 2 or seeds[0] == seeds[1]:
        return False
    hashes = [report.get('model_sha256') for report in reports]
    return bool(hashes[0]) and hashes[0] == hashes[1] and all(
        evaluation_passes(report, stage, seed) for report, seed in zip(reports, seeds))

# Separate network; never load a v1 checkpoint into this contract.
RECOVERY_CONTRACT = dict(CONTRACT, name='shared_move_wait_v2', vector=32,
    recovery=dict(progress_metres=.5, progress_seconds=30., revisit_seconds=30.,
                  return_metres=.2, departure_metres=.4, revisit_divisor=3.,
                  turning_seconds=10., turning_degrees=720., minimum_path_metres=.05))
LOOP_SETTINGS = dict(window_seconds=10., net_degrees=360., minimum_path_metres=1.,
                     maximum_efficiency=.25, minimum_returns=1, route_progress_metres=.5,
                     cost_per_second=.02, translation_only=True)
