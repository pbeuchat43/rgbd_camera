#!/usr/bin/env python3
"""Test whether a full six-axis SDK signature identifies exactly one raw MCU report."""
# Copyright (c) 2026 Paul N. Beuchat. MIT License.
import argparse
from collections import Counter, defaultdict
import csv
import json
from pathlib import Path


def read(path):
    with path.open() as stream:
        return list(csv.DictReader(stream))


def audit(reports, batch):
    candidates = defaultdict(list)
    for row in reports:
        if int(row['invalid']):
            continue
        gx, gy, gz, ax, ay, az = [int(row[k]) for k in ('gx', 'gy', 'gz', 'ax', 'ay', 'az')]
        candidates[(gy, gx, -gz, ay, ax, -az)].append(int(row['tick']))
    outcomes = Counter()
    paired = []
    for sample in batch:
        keys = ('uncal_gx', 'uncal_gy', 'uncal_gz', 'uncal_ax', 'uncal_ay', 'uncal_az')
        raw = [float(sample[key])/scale for key, scale in zip(keys, [1000/32768]*3 + [9.80665*8/32768]*3)]
        axes = tuple(round(x) for x in raw)
        if any(abs(x-y) > .001 for x,y in zip(raw, axes)):
            outcomes['off_lattice'] += 1
            continue
        ticks = candidates.get(axes, [])
        if len(ticks) != 1:
            outcomes['ambiguous' if ticks else 'no_match'] += 1
            continue
        outcomes['unique_signature'] += 1
        paired.append((int(sample['imu_ns']), ticks[0]))
    sdk_times_per_tick = defaultdict(set)
    for stamp, tick in paired:
        sdk_times_per_tick[tick].add(stamp)
    raw_ticks = [int(r['tick']) for r in reports if not int(r['invalid'])]
    return dict(raw_reports=len(reports), valid_reports=len(raw_ticks), sdk_entries=len(batch),
                signature_outcomes=dict(outcomes), distinct_paired_ticks=len(sdk_times_per_tick),
                ticks_with_multiple_sdk_times=sum(len(v)>1 for v in sdk_times_per_tick.values()),
                raw_tick_deltas=dict(Counter(b-a for a,b in zip(raw_ticks,raw_ticks[1:]))),
                matched_tick_deltas=dict(Counter(b[1]-a[1] for a,b in zip(paired,paired[1:]))),
                distinct_video_sync_counts=len({r['frame_sync_count'] for r in reports}))


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('reports', type=Path)
    p.add_argument('batch', type=Path)
    a = p.parse_args()
    print(json.dumps(audit(read(a.reports),read(a.batch)), indent=2))
