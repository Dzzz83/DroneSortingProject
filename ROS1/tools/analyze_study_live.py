#!/usr/bin/env python3
"""Summarize observed passive study timing; never certify continuous motion safety."""
import argparse
import json
import math
from pathlib import Path

from analyze_study_capture import read_completed_capture, verify_physical_trace


def finite_number(value):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise ValueError('Nonfinite or nonnumeric timing value')
    return value


def summarize(configuration, records, samples):
    """Use the same-session steady window, retaining never-ready and stale samples.

    Age is recomputed from integrated acquisition stamps even when readiness is
    false and the publisher's ready-only age field is null. This is sampled
    evidence; intervals between status publications remain unobserved.
    """
    names = {head['id'] for head in configuration['sources']}
    required = [head['id'] for head in configuration['sources'] if head['required']]
    first = records[0]
    known, previous_capture = {}, {}
    for record in records:
        name, sequence = record['source'], record['sequence']
        acquired = finite_number(record['acquired_utc_s'])
        if (record['session'] != first['session'] or record['reset_sequence'] != first['reset_sequence']
                or record['loaded'] != first['loaded'] or record['configuration'] != configuration['id']
                or name not in names
                or type(sequence) is not int or sequence < 0):
            raise ValueError('Mixed or invalid retained capture identity')
        previous = previous_capture.get(name)
        if previous is not None and (sequence <= previous[0] or acquired <= previous[1]):
            raise ValueError('Unordered retained source captures')
        previous_capture[name] = sequence, acquired
        known[name, sequence] = acquired
    last_acquired = {name: max(record['acquired_utc_s'] for record in records if record['source'] == name)
                     for name in required}
    statuses = []
    previous_publication = -math.inf
    previous_receipt = -math.inf
    for sample in samples:
        status = sample['status']
        if status.get('session') != first['session']:
            continue
        published = finite_number(status['published_utc_s'])
        received = finite_number(sample['received_utc_s'])
        if (status.get('schema_version') != 1 or status.get('motion_admitted') is not False
                or type(status.get('capture_ready')) is not bool
                or type(status.get('setup_fault')) is not bool
                or type(status.get('rejected')) is not int or status['rejected'] < 0
                or published <= previous_publication or received < previous_receipt
                or received < published-1e-5):
            raise ValueError('Invalid, unordered or motion-admitting passive status')
        previous_publication, previous_receipt = published, received
        integrated = status['integrated']
        for name, source in integrated.items():
            acquired = finite_number(source['acquired_utc_s'])
            sequence = source['sequence']
            if (type(sequence) is not int or known.get((name, sequence)) != acquired or acquired > published+1e-5):
                raise ValueError('Integrated capture does not match retained acquisition')
        sweep = finite_number(status['processing_sweep_ms'])
        if sweep < 0:
            raise ValueError('Negative sweep duration')
        ready = status['capture_ready']
        oldest = min((integrated[name]['acquired_utc_s'] for name in required), default=None) if all(
            name in integrated for name in required) else None
        if ready and (oldest is None or status['setup_fault']
                      or abs(finite_number(status['oldest_required_acquired_utc_s'])-oldest) > 1e-5
                      or abs(finite_number(status['maximum_required_age_s'])-(published-oldest)) > 1e-5
                      or published-oldest > .5):
            raise ValueError('Ready status contradicts required acquisition age')
        statuses.append((published, received, status, oldest))
    if not statuses:
        raise ValueError('No statuses for completed capture session')
    map_settings = statuses[0][2].get('map_settings')
    if any(row[2].get('map_settings') != map_settings for row in statuses):
        raise ValueError('Mapping settings changed during recorded run')
    if map_settings is not None:
        if map_settings.get('ray_traversal') not in (None, 'numpy', 'native'):
            raise ValueError('Unknown recorded ray traversal backend')
        for key in ('resolution_m', 'radius_m', 'vertical_radius_m'):
            if finite_number(map_settings[key]) <= 0:
                raise ValueError('Invalid recorded mapping dimensions')
    ready_times = [published for published, _, status, _ in statuses if status['capture_ready']]
    start = (ready_times[0] if ready_times else first['acquired_utc_s'])+5
    end = min(last_acquired.values())
    # Bracket the entire declared window; a healthy prefix cannot pass a truncated run.
    window_covered = statuses[0][0] <= start < end <= statuses[-1][0]
    window = [row for row in statuses if start <= row[0] <= end]
    ages = [(published-oldest, received-oldest) for published, received, _, oldest in window if oldest is not None]
    missing = sum(oldest is None for _, _, _, oldest in window)
    unready = sum(not status['capture_ready'] for _, _, status, _ in window)
    maximum_age = max((age[0] for age in ages), default=None)
    # Observe natural fixture shutdown separately from steady acquisition.
    loss = [status for published, _, status, _ in statuses if published > max(last_acquired.values())+.5]
    rejected = max(status['rejected'] for _, _, status, _ in statuses)
    fault = any(status['setup_fault'] for _, _, status, _ in statuses)
    return dict(configuration=configuration['id'], session=first['session'], captures=len(records),
                map_settings=map_settings,
                ever_ready=bool(ready_times), window_start=start,
                window_start_basis='first ready +5 seconds' if ready_times else 'first acquisition +5 seconds (never ready)',
                window_end=end, publication_samples=len(window), unready_samples=unready,
                missing_required_samples=missing, maximum_publication_age_s=maximum_age,
                maximum_observer_age_s=max((age[1] for age in ages), default=None),
                maximum_publication_gap_s=max((b[0]-a[0] for a, b in zip(window, window[1:])), default=None),
                rejected=rejected, setup_fault=fault,
                metadata_received=max(row[2]['metadata_received'] for row in statuses),
                images_received=max(row[2]['images_received'] for row in statuses),
                observed_integrated_sequences={name: len({row[2]['integrated'][name]['sequence'] for row in statuses
                                                          if name in row[2]['integrated']}) for name in sorted(names)},
                maximum_sweep_ms=max((row[2]['processing_sweep_ms'] for row in window), default=None),
                source_loss_samples=len(loss), source_loss_all_unready=bool(loss) and all(not s['capture_ready'] for s in loss),
                observer_window_covered=window_covered,
                observed_publication_freshness_passed=window_covered and bool(window) and not missing and not unready
                    and maximum_age is not None and maximum_age <= .5 and not rejected and not fault,
                scope='Observed passive depth/range publications only; no continuous freshness, RGB/detector or motion acceptance')


def analyze(folder, status_path):
    configuration, _, files = read_completed_capture(folder)
    records = [record for _, record in files]
    final = records[-1]
    physical = [json.loads(line) for line in (folder/'physical.jsonl').read_text().splitlines()]
    verify_physical_trace(physical, records[0], final['acquired_utc_s']+final['capture_ms']/1000)
    samples = [json.loads(line) for line in status_path.read_text().splitlines()]
    return summarize(configuration, records, samples)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folder', type=Path)
    parser.add_argument('status', type=Path)
    parser.add_argument('--output', type=Path)
    args = parser.parse_args()
    result = json.dumps(analyze(args.folder, args.status), indent=2)+'\n'
    if args.output:
        args.output.write_text(result)
    print(result)


if __name__ == '__main__':
    main()
