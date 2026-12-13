#!/usr/bin/env python3
"""Summarize completed runs without silently dropping infrastructure failures."""
import argparse
import collections
import json
import math
from pathlib import Path


def wilson(k, n):
    if not n:
        return None
    z, p = 1.959963984540054, k / n
    scale = 1 + z * z / n
    mid = (p + z * z / (2 * n)) / scale
    half = z * math.sqrt(p * (1-p) / n + z * z / (4*n*n)) / scale
    return [mid-half, mid+half]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('root', type=Path)
    args = parser.parse_args()
    groups = collections.defaultdict(list)
    for path in sorted(args.root.rglob('result.json')):
        item = json.loads(path.read_text())
        scene = item['scene']
        if scene['mode'] != 'policy':
            continue
        key = (len(scene['agents']), scene['speed'], scene.get('checkpoint_sha256'))
        groups[key].append((str(path.parent), item))
    for (agents, speed, checkpoint), rows in groups.items():
        counts = collections.Counter(row['status'] for _, row in rows)
        excluded = counts['infrastructure_failure'] + counts['interrupted']
        valid = len(rows) - excluded
        successes = counts['success']
        identities = collections.Counter((r['scene']['seed'], r['scene']['duration']) for _, r in rows)
        print(json.dumps(dict(agents=agents, speed=speed, checkpoint_sha256=checkpoint,
            recorded_runs=len(rows), statuses=dict(counts), valid_runs=valid,
            valid_success_rate=successes/valid if valid else None,
            wilson95=wilson(successes, valid),
            success_fraction_all_recorded=successes/len(rows),
            repeated_seed_conditions=[list(k) for k, n in identities.items() if n>1],
            run_directories=[p for p, _ in rows],
            note='Separate debug and formal roots; repeated seeds/retries are not independent trials.'),
            ensure_ascii=False))
    if not groups:
        print('No policy result.json files found.')


if __name__ == '__main__':
    main()
