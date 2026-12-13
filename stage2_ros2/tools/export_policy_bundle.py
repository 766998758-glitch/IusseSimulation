#!/usr/bin/env python3
"""Export a CPU policy and deterministic multi-frame inference reference.

Uses only model.py and a completed checkpoint. Never imports env_cuda or touches
training output. Reference inputs are synthetic; this is not a flight test.
"""
import argparse
import hashlib
import importlib.util
import json
import shutil
from pathlib import Path

import numpy as np
import torch
import torch.nn.functional as F


def digest(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def rotation(yaw, pitch, roll):
    cy, sy, cp, sp, cr, sr = (np.cos(yaw), np.sin(yaw), np.cos(pitch),
                             np.sin(pitch), np.cos(roll), np.sin(roll))
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]], dtype=np.float32)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source-model', type=Path, required=True)
    parser.add_argument('--checkpoint', type=Path, required=True)
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--seed', type=int, default=1337)
    args = parser.parse_args()
    if args.out.exists():
        parser.error('--out must be a new directory; existing bundles are immutable')
    if not args.source_model.is_file() or not args.checkpoint.is_file():
        parser.error('source model and completed checkpoint must exist')
    torch.set_num_threads(1)
    spec = importlib.util.spec_from_file_location('author_reference_model', args.source_model)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    model = module.Model(10, 6).cpu().eval()
    weights = torch.load(args.checkpoint, map_location='cpu', weights_only=True)
    model.load_state_dict(weights, strict=True)
    if not all(torch.isfinite(v).all() for v in model.state_dict().values()):
        raise ValueError('checkpoint contains non-finite parameters')

    rng = np.random.default_rng(args.seed)
    frames, dt, margin, vmax = 24, 1.0 / 15.0, 0.2, 2.0
    data = {key: [] for key in ('depth', 'rotation', 'velocity_world',
                              'position_depth', 'goal', 'features', 'state',
                              'output6', 'hidden', 'acceleration_world')}
    h = None
    with torch.inference_mode():
        for i in range(frames):
            d = rng.uniform(0.1, 30.0, (48, 64)).astype(np.float32)
            r = rotation(-1.2 + 0.11 * i, 0.2 * np.sin(i), 0.13 * np.cos(i))
            v = rng.normal(0, 0.8, 3).astype(np.float32)
            p = rng.normal(0, 1.0, 3).astype(np.float32)
            goal = np.array([4., 1., 1.4], dtype=np.float32)
            if i == frames - 1:
                p = goal.copy()  # Defined zero-goal extension avoids division by zero.
            rt, vt, delta = torch.from_numpy(r), torch.from_numpy(v), torch.from_numpy(goal-p)
            forward = rt[:, 0].clone()
            forward[2] = 0
            forward = F.normalize(forward, dim=0)
            up = torch.tensor([0., 0., 1.])
            heading = torch.stack([forward, torch.cross(up, forward, dim=0), up], dim=-1)
            norm = delta.norm()
            target = delta * (min(float(norm), vmax) / float(norm)) if norm > 1e-8 else torch.zeros(3)
            state = torch.cat([vt @ heading, target @ heading, rt[2], torch.tensor([margin])])
            features = F.max_pool2d((3 / torch.from_numpy(d).clamp(0.3, 24) - 0.6)[None, None], 4, 4)
            output, _, h = model(features, state[None], h)
            heads = heading @ output.reshape(3, 2)
            acceleration = heads[:, 0] - heads[:, 1]
            values = (d, r, v, p, goal, features[0].numpy(), state.numpy(),
                      output[0].numpy(), h[0].numpy(), acceleration.numpy())
            for key, value in zip(data, values):
                data[key].append(value)
    arrays = {k: np.stack(v) for k, v in data.items()}
    arrays.update(depth_time=np.arange(frames)*dt, state_time=(np.arange(frames)+1)*dt,
                  command_time=(np.arange(frames)+2)*dt)
    args.out.mkdir(parents=True)
    torch.save(model.state_dict(), args.out / 'policy.pth')
    np.savez_compressed(args.out / 'reference.npz', **arrays)
    shutil.copy2(args.source_model, args.out / 'source_model.py')
    manifest = {
        'schema_version': 1, 'source_checkpoint_sha256': digest(args.checkpoint),
        'policy_sha256': digest(args.out/'policy.pth'),
        'source_model_sha256': digest(args.source_model),
        'reference_sha256': digest(args.out/'reference.npz'),
        'reference_kind': 'synthetic_multi_frame_cpu_inference_not_flight',
        'frames': frames, 'seed': args.seed, 'state_dim': 10, 'action_dim': 6,
        'hidden_dim': 192, 'depth_width': 64, 'depth_height': 48,
        'depth_unit': 'metre_optical_axis', 'depth_clamp': [0.3, 24.0],
        'fov_x_half_tan': 0.82, 'camera_elevation_deg': 10,
        'dt': dt, 'margin': margin, 'vmax': vmax,
        'preprocessing': '3/clamp(depth,0.3,24)-0.6 then max_pool2d(4,4); no noise',
        'zero_goal_rule': 'target velocity zero when target distance <= 1e-8',
        'torch_version': torch.__version__, 'numpy_version': np.__version__,
    }
    (args.out/'manifest.json').write_text(json.dumps(manifest, indent=2), encoding='utf-8')
    print('POLICY_BUNDLE_EXPORTED', args.out.resolve())
    print('This verifies file export only; run the independent verifier in Ubuntu.')


if __name__ == '__main__':
    main()
