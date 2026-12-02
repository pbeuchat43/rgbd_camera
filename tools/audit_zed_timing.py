#!/usr/bin/env python3
"""Audit live UVC/SDK associations and independently decoded lossless SVO2 frames."""
# Copyright (c) 2026 Paul N. Beuchat. MIT License.
import argparse
from bisect import bisect_left
import csv
import hashlib
import json
import math
from pathlib import Path
import statistics


def rows(path):
    with path.open() as stream:
        return list(csv.DictReader(stream))


def distribution(values):
    if not values:
        return None
    ordered = sorted(values)
    return dict(min=ordered[0], median=statistics.median(ordered),
                p95=ordered[math.ceil(.95 * len(ordered)) - 1], max=ordered[-1])


def rate(times):
    return (len(times) - 1) * 1e9 / (times[-1] - times[0]) if len(times) > 1 and times[-1] > times[0] else None


def audit(live, replay):
    frames, decoded = rows(live / 'captures.csv'), rows(replay / 'decoded.csv')
    imu = rows(live / 'imu.csv')
    stamps = [int(f['image_ns']) for f in frames]
    ticks = [int(s['imu_ns']) for s in imu]
    distinct_ticks = set(ticks)
    unique = sorted(distinct_ticks)
    matched = [f for f in frames if f['uvc_sequence']]
    seq = [int(f['uvc_sequence']) for f in matched]
    gaps = [((b - a) % (2 ** 32)) - 1 for a, b in zip(seq, seq[1:])]
    brackets = []
    for stamp in stamps:
        i = bisect_left(unique, stamp)
        if 0 < i < len(unique):
            brackets.append(unique[i] - unique[i - 1])
    pairs = list(zip(frames, decoded))
    crc_matches = sum(a['left_crc'] == b['left_crc'] and a['right_crc'] == b['right_crc'] for a, b in pairs)
    differences = [int(a['image_ns']) - int(b['image_ns']) for a, b in pairs]
    hashes = {}
    for p in (live/'stereo.svo2', live/'captures.csv', live/'imu.csv', live/'session.txt', live/'factory.conf', replay/'decoded.csv'):
        with p.open('rb') as stream:
            hashes[p.name] = hashlib.file_digest(stream, 'sha256').hexdigest()
    report = dict(frames=len(frames), image_hz=rate(stamps), unique_uvc_matches=len(matched),
                  uvc_sequence_gaps=sum(gaps), sdk_drops_in_window=int(frames[-1]['sdk_drop_count']) - int(frames[0]['sdk_drop_count']),
                  sdk_image_minus_uvc_ns=distribution([int(f['image_ns']) - int(f['uvc_ns']) for f in matched]),
                  image_to_grab_ms=distribution([(int(f['host_receive_ns']) - int(f['image_ns']))/1e6 for f in frames]),
                  sdk_current_outside_host_bracket_ns=distribution([max(0, int(f['host_before_ns']) - int(f['sdk_current_ns']),
                         int(f['sdk_current_ns']) - int(f['host_after_ns'])) for f in frames]),
                  nonzero_center_queries=sum(int(f['sdk_center_ns']) != 0 for f in frames),
                  exposure_control_range=distribution([int(f['exposure_control']) for f in frames]),
                  observed_left_mean_range=distribution([float(f['left_mean']) for f in frames]),
                  imu_batch_records=len(imu), imu_distinct=len(unique), imu_hz=rate(unique),
                  duplicate_imu_times=len(imu)-len(unique), imu_regressions=sum(b < a for a,b in zip(ticks,ticks[1:])),
                  images_imu_bracketed=len(brackets), imu_bracket_width_ms=distribution([b/1e6 for b in brackets]),
                  latched_times_in_batch=sum(int(f['latched_imu_ns']) in distinct_ticks for f in frames),
                  replay_pairs=len(decoded), replay_both_eye_crc_matches=crc_matches,
                  live_minus_replay_image_ns=distribution(differences), replay_imu_rows=sum(int(f['imu_samples']) for f in decoded),
                  file_sha256=hashes)
    if (replay/'imu.csv').exists():
        replayed = rows(replay/'imu.csv')
        fields = ('gx_deg_s','gy_deg_s','gz_deg_s','ax_m_s2','ay_m_s2','az_m_s2')
        # Batches may repeat a boundary. Preserve the raw ledger and reject conflicting payloads.
        by_stamp = {}
        conflicts = 0
        for sample in imu:
            payload = tuple(sample[k] for k in fields)
            if by_stamp.setdefault(int(sample['imu_ns']), payload) != payload:
                conflicts += 1
        replay_times = [int(s['imu_ns']) for s in replayed]
        exact = sum(by_stamp.get(t) == tuple(s[k] for k in fields) for t,s in zip(replay_times,replayed))
        report.update(duplicate_imu_payload_conflicts=conflicts, replay_imu_exact_time_and_axes=exact,
                      imu_round_trip_pass=not conflicts and replay_times == unique and exact == len(unique))
    report['pixel_round_trip_pass'] = (len(frames) == len(decoded) == crc_matches and len(frames) > 1
                                       and max(map(abs, differences)) <= 1000
                                       and all(a < b for a,b in zip(stamps,stamps[1:])))
    return report


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('live', type=Path)
    parser.add_argument('replay', type=Path)
    args = parser.parse_args()
    result = audit(args.live, args.replay)
    print(json.dumps(result, indent=2, allow_nan=False))
    raise SystemExit(0 if result['pixel_round_trip_pass'] and result.get('imu_round_trip_pass', True) else 1)
