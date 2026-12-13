"""Pure CPU policy contract. Coordinates: world z-up, body FLU."""
import numpy as np
import torch
from torch.nn import functional as F
from .model import Model


def quaternion_matrix(q_xyzw):
    q = np.asarray(q_xyzw, dtype=np.float64)
    norm = np.linalg.norm(q)
    if not np.isfinite(q).all() or norm < 1e-8:
        raise ValueError('Invalid orientation quaternion')
    x, y, z, w = q / norm
    return np.array([
        [1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
        [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
        [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]], dtype=np.float32)


def build_inputs(depth_m, R_world_body, velocity_world, target_raw_world,
                 max_speed=2.0, margin=0.2):
    depth = np.asarray(depth_m, dtype=np.float32)
    if depth.shape != (48, 64):
        raise ValueError(f'Expected 48x64 depth, got {depth.shape}')
    # +Inf is the configured sensor far/no-return convention; NaN and <=0 are faults.
    if np.isnan(depth).any() or np.isneginf(depth).any() or np.any(depth <= 0):
        raise ValueError('Invalid depth: NaN, negative infinity or non-positive pixel')
    R = np.asarray(R_world_body, dtype=np.float32)
    vel = np.asarray(velocity_world, dtype=np.float32)
    target = np.asarray(target_raw_world, dtype=np.float32)
    if R.shape != (3, 3) or not all(np.isfinite(a).all() for a in (R, vel, target)):
        raise ValueError('Invalid state')
    forward = R[:, 0].copy()
    forward[2] = 0.0
    norm = np.linalg.norm(forward)
    if norm < 1e-4:
        raise ValueError('Undefined horizontal heading')
    forward /= norm
    up = np.array([0., 0., 1.], dtype=np.float32)
    H = np.stack((forward, np.cross(up, forward), up), axis=-1)
    distance = np.linalg.norm(target)
    target_v = target * (min(distance, max_speed) / distance) if distance > 1e-6 else target * 0
    state = np.concatenate((vel @ H, target_v @ H, R[2, :], [margin])).astype(np.float32)
    d = torch.from_numpy(np.ascontiguousarray(depth)).clamp(0.3, 24.0)
    x = F.max_pool2d((3.0 / d - 0.6)[None, None], 4, 4)
    return x, torch.from_numpy(state[None]), H


def decode_action(action_tensor, H):
    raw = action_tensor.detach().cpu().numpy().reshape(3, 2)
    world = H @ raw
    acceleration = world[:, 0] - world[:, 1]
    if not np.isfinite(acceleration).all():
        raise ValueError('Non-finite policy action')
    return acceleration


class Policy:
    def __init__(self, checkpoint, max_speed=2.0, margin=0.2):
        torch.set_num_threads(1)
        self.model = Model(10, 6).eval()
        weights = torch.load(checkpoint, map_location='cpu', weights_only=True)
        self.model.load_state_dict(weights, strict=True)
        self.max_speed, self.margin = max_speed, margin
        self.reset()

    def reset(self):
        self.hidden = None

    @torch.inference_mode()
    def step(self, depth_m, R_world_body, velocity_world, target_raw_world):
        x, state, H = build_inputs(depth_m, R_world_body, velocity_world,
                                  target_raw_world, self.max_speed, self.margin)
        action, _, self.hidden = self.model(x, state, self.hidden)
        if not torch.isfinite(self.hidden).all():
            raise ValueError('Non-finite hidden state')
        return decode_action(action, H), {
            'input': x.numpy(), 'state': state.numpy(), 'H': H,
            'hidden': self.hidden.numpy().copy(), 'action': action.numpy()}
