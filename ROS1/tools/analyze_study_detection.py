#!/usr/bin/env python3
"""Observed same-camera RGB inference timing; no recognition or motion acceptance."""
import argparse
import json
from pathlib import Path

from analyze_study_capture import read_completed_capture, verify_physical_trace
from analyze_study_live import finite_number
from drone_sorting.perception.study_detection import validate_detections


def summarize(configuration, records, samples):
    rgb_records = [record for record in records if record.get('rgb_encoding') == 'rgb8']
    sources = {record['source'] for record in rgb_records}
    if len(sources) != 1:
        raise ValueError('Expected one recorded RGB source')
    source = next(iter(sources))
    if any(record.get('rgb_encoding') != 'rgb8' for record in records if record['source'] == source):
        raise ValueError('RGB mode changed during capture')
    head = next(head for head in configuration['sources'] if head['id'] == source)
    first = rgb_records[0]
    known = {record['sequence']: record['acquired_utc_s'] for record in rgb_records}
    rows = []
    previous_publish = previous_receipt = -float('inf')
    for sample in samples:
        result = sample['detection']
        if result.get('session') != first['session']:
            continue
        published, received = finite_number(result['published_utc_s']), finite_number(sample['received_utc_s'])
        if (result.get('schema_version') != 1 or result.get('configuration') != configuration['id']
                or result.get('source') != source or result.get('reset_sequence') != first['reset_sequence']
                or result.get('loaded') is not first['loaded'] or result.get('motion_admitted') is not False
                or result.get('state') not in ('PROCESSED', 'UNAVAILABLE', 'UNRELIABLE', 'STALE')
                or type(result.get('rejected')) is not int or result['rejected'] < 0
                or type(result.get('setup_fault')) is not bool
                or published < previous_publish or received < previous_receipt or received < published-1e-5):
            raise ValueError('Invalid study detection identity/order')
        previous_publish, previous_receipt = published, received
        age = None
        if 'sequence' in result:
            acquired = finite_number(result['acquired_utc_s'])
            if type(result['sequence']) is not int or known.get(result['sequence']) != acquired:
                raise ValueError('Detection does not match retained acquisition')
            age = published-acquired
            if age < 0 or abs(finite_number(result['observation_age_s'])-age) > 1e-5:
                raise ValueError('Detection acquisition age mismatch')
        if result['state'] == 'PROCESSED':
            if age is None or age > .5 or result['setup_fault']:
                raise ValueError('Processed detection contradicts freshness/setup')
            validate_detections(dict(sequence=str(result['sequence']), detections=result['detections']),
                                result['sequence'], head['width'], head['height'])
            if finite_number(result['processing_ms']) < 0:
                raise ValueError('Negative inference duration')
        elif result.get('detections') != []:
            raise ValueError('Unavailable/stale inference retains boxes')
        rows.append((published, received, result, age))
    if not rows:
        raise ValueError('No detection observations for capture session')
    processed = [row[0] for row in rows if row[2]['state'] == 'PROCESSED']
    start = (processed[0] if processed else first['acquired_utc_s'])+5
    end = rgb_records[-1]['acquired_utc_s']
    # Bracket the entire declared window; a healthy prefix cannot pass a truncated run.
    window_covered = rows[0][0] <= start < end <= rows[-1][0]
    window = [row for row in rows if start <= row[0] <= end]
    unready = sum(row[2]['state'] != 'PROCESSED' for row in window)
    rejected = max(row[2]['rejected'] for row in rows)
    fault = any(row[2]['setup_fault'] for row in rows)
    loss = [row for row in rows if row[0] > end+.5]
    return dict(configuration=configuration['id'], session=first['session'], source=source,
                rgb_captures=len(rgb_records), ever_processed=bool(processed), window_start=start, window_end=end,
                window_start_basis='first processed +5 seconds' if processed else 'first acquisition +5 seconds (never processed)',
                publication_samples=len(window), unready_samples=unready,
                maximum_publication_age_s=max((row[3] for row in window if row[3] is not None), default=None),
                maximum_observer_age_s=max((row[1]-row[2]['acquired_utc_s'] for row in window if row[3] is not None), default=None),
                maximum_processing_ms=max((row[2]['processing_ms'] for row in window if 'processing_ms' in row[2]), default=None),
                maximum_publication_gap_s=max((b[0]-a[0] for a, b in zip(window, window[1:])), default=None),
                processed_frames_with_boxes=sum(bool(row[2]['detections']) for row in window if row[2]['state'] == 'PROCESSED'),
                rgb_received=max(row[2]['rgb_received'] for row in rows),
                source_loss_samples=len(loss), source_loss_all_unready=bool(loss) and all(row[2]['state'] != 'PROCESSED' for row in loss),
                rejected=rejected, setup_fault=fault,
                observer_window_covered=window_covered,
                observed_inference_freshness_passed=window_covered and bool(window) and not unready and not rejected and not fault,
                scope='Sampled RGB/inference timing only; boxes do not prove recognition, localization, grasp or motion safety')


def analyze(folder, detection_path):
    configuration, _, files = read_completed_capture(folder)
    records = [record for _, record in files]
    final = records[-1]
    verify_physical_trace([json.loads(line) for line in (folder/'physical.jsonl').read_text().splitlines()],
                          records[0], final['acquired_utc_s']+final['capture_ms']/1000)
    for path, record in files:
        if record.get('rgb_encoding') == 'rgb8':
            if path.with_suffix('.rgb').stat().st_size != record['width']*record['height']*3:
                raise ValueError('Recorded RGB byte count mismatch')
    samples = [json.loads(line) for line in detection_path.read_text().splitlines()]
    return summarize(configuration, records, samples)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folder', type=Path)
    parser.add_argument('detections', type=Path)
    parser.add_argument('--output', type=Path)
    args = parser.parse_args()
    report = json.dumps(analyze(args.folder, args.detections), indent=2)+'\n'
    if args.output:
        args.output.write_text(report)
    print(report)


if __name__ == '__main__':
    main()
