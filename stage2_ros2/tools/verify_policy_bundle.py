#!/usr/bin/env python3
"""Compare the ROS policy adapter to the author-model reference on CPU."""
import argparse
import hashlib
import json
import sys
from pathlib import Path

import numpy as np
import torch

# Permit running from an unpacked workspace before colcon, as well as after it.
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src' / 'diffphys_sim'))
from diffphys_sim.policy_core import Policy, build_inputs, decode_action


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--bundle', required=True, type=Path)
    args = parser.parse_args()
    meta = json.loads((args.bundle/'manifest.json').read_text(encoding='utf-8'))
    for name, key in [('policy.pth', 'policy_sha256'), ('reference.npz', 'reference_sha256')]:
        actual = hashlib.sha256((args.bundle/name).read_bytes()).hexdigest()
        if actual != meta[key]:
            raise ValueError('Bundle hash mismatch: '+name)
    ref = np.load(args.bundle/'reference.npz', allow_pickle=False)
    torch.set_num_threads(1)
    policy = Policy(str(args.bundle/'policy.pth'), max_speed=meta['vmax'], margin=meta['margin'])
    expected_keys = {'input': 'features', 'state': 'state', 'hidden': 'hidden', 'action': 'output6'}
    maxima = {key: 0.0 for key in [*expected_keys, 'acceleration_world']}
    # Two passes explicitly test that reset restores the initial recurrent state.
    for repeat in range(2):
        policy.reset()
        for i in range(meta['frames']):
            acceleration, details = policy.step(ref['depth'][i], ref['rotation'][i],
                ref['velocity_world'][i], ref['goal'][i]-ref['position_depth'][i])
            for name, ref_name in expected_keys.items():
                actual = details[name]
                if isinstance(actual, torch.Tensor):
                    actual = actual.detach().cpu().numpy()
                expected = ref[ref_name][i]
                actual = np.asarray(actual).reshape(expected.shape)
                np.testing.assert_allclose(actual, expected, rtol=1e-4, atol=1e-5,
                    err_msg=f'pass={repeat}, frame={i}, field={name}')
                maxima[name] = max(maxima[name], float(np.max(np.abs(actual-expected))))
            expected = ref['acceleration_world'][i]
            np.testing.assert_allclose(acceleration, expected, rtol=1e-4, atol=1e-5,
                err_msg=f'pass={repeat}, frame={i}, world acceleration')
            maxima['acceleration_world'] = max(maxima['acceleration_world'],
                float(np.max(np.abs(acceleration-expected))))
    print('POLICY_PARITY_PASSED', json.dumps(maxima))
    print('Scope: preprocessing, state axes/order, GRU, action decoding and reset; no simulator timing or flight claim.')


if __name__ == '__main__':
    main()
