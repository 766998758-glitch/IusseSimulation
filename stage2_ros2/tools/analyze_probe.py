#!/usr/bin/env python3
"""Report world-frame acceleration response from a completed single-axis probe."""
import argparse
import csv
import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'src'/'diffphys_sim'))
from diffphys_sim.policy_core import quaternion_matrix


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run_dir', type=Path)
    parser.add_argument('--axis', required=True, choices=['x', 'y', 'z'])
    args = parser.parse_args()
    root = args.run_dir
    result = json.loads((root/'result.json').read_text())
    if result['mode'] != 'probe':
        parser.error('Only mode=probe can be analyzed here')
    rows = list(csv.DictReader((root/'trace.csv').open()))
    times, velocity = [], []
    for row in rows:
        if row['id'] != 'uav_0':
            continue
        t = float(row['t'])
        if times and t <= times[-1]:
            raise ValueError('Non-monotonic odometry timestamp')
        r = quaternion_matrix([float(row[k]) for k in ('qx','qy','qz','qw')])
        v = r @ np.array([float(row[k]) for k in ('vx_body','vy_body','vz_body')])
        times.append(t)
        velocity.append(v)
    times, velocity = np.array(times), np.array(velocity)
    if len(times) < 10:
        raise ValueError('Insufficient odometry samples')
    accel = np.diff(velocity, axis=0)/np.diff(times)[:, None]
    relative = (times[1:]+times[:-1])*0.5-result['start_time']
    index = 'xyz'.index(args.axis)
    plateaus = {}
    sign_ok = True
    for name, lo, hi, expected in [('positive', 2.5, 2.9, .5), ('negative', 3.5, 3.9, -.5)]:
        samples = accel[(relative >= lo) & (relative <= hi)]
        if not len(samples):
            raise ValueError('Missing plateau samples: '+name)
        mean = samples.mean(axis=0)
        sign_ok &= (mean[index]*expected > 0)
        plateaus[name] = dict(expected_axis_acceleration=expected,
                             measured_mean_world=mean.tolist(),
                             commanded_axis_error=float(mean[index]-expected))
    application_errors = []
    for line in (root/'actuator.jsonl').read_text().splitlines():
        event = json.loads(line)
        if 'apply_error' in event:
            application_errors.append(abs(event['apply_error']))
    print(json.dumps(dict(status=result['status'], axis=args.axis,
        plateaus=plateaus, axis_signs_correct=bool(sign_ok),
        max_command_apply_error=max(application_errors) if application_errors else None,
        actuator_health=result['actuator_health'],
        qualification='Response diagnostic, not a flight performance or full dynamics equivalence certificate.'), indent=2))
    if result['status'] != 'probe_complete' or not sign_ok or not application_errors:
        raise SystemExit(1)


if __name__ == '__main__':
    main()
