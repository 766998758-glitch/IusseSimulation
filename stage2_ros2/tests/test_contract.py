"""CPU-only numerical checks for the deployment contract; no ROS required."""
import sys
import unittest
from pathlib import Path

import numpy as np
import torch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src' / 'diffphys_sim'))
from diffphys_sim.policy_core import build_inputs, decode_action, quaternion_matrix


class ContractTests(unittest.TestCase):
    def test_inverse_depth_pool_preserves_nearest_obstacle(self):
        d = np.full((48, 64), 12.0, np.float32)
        d[0, 0] = 0.5
        x, state, h = build_inputs(d, np.eye(3), np.zeros(3), np.zeros(3))
        self.assertEqual(tuple(x.shape), (1, 1, 12, 16))
        self.assertAlmostEqual(x[0, 0, 0, 0].item(), 5.4, places=5)
        self.assertAlmostEqual(x[0, 0, 0, 1].item(), -0.35, places=5)
        np.testing.assert_allclose(state.numpy()[0, 3:6], 0)

    def test_yaw_state_projection(self):
        r = quaternion_matrix([0, 0, np.sqrt(.5), np.sqrt(.5)])
        _, state, h = build_inputs(np.ones((48, 64)), r,
                                   np.array([0., 2., 0.]), np.array([0., 5., 0.]))
        np.testing.assert_allclose(state.numpy()[0, :6], [2, 0, 0, 2, 0, 0], atol=1e-6)

    def test_interleaved_action_heads_and_world_rotation(self):
        # Rows are [a_x,v_x], [a_y,v_y], [a_z,v_z], not two consecutive XYZ vectors.
        action = torch.tensor([[1., .1, 2., .2, 3., .3]])
        h = np.array([[0., -1., 0.], [1., 0., 0.], [0., 0., 1.]])
        np.testing.assert_allclose(decode_action(action, h), [-1.8, .9, 2.7], atol=1e-6)

    def test_depth_fault_rejection(self):
        for invalid in (np.nan, -np.inf, 0., -1.):
            d = np.ones((48, 64), np.float32)
            d[0, 0] = invalid
            with self.assertRaises(ValueError):
                build_inputs(d, np.eye(3), np.zeros(3), np.zeros(3))

    def test_far_return_convention(self):
        x, _, _ = build_inputs(np.full((48, 64), np.inf), np.eye(3), np.zeros(3), np.zeros(3))
        np.testing.assert_allclose(x.numpy(), 3.0/24.0-.6, atol=1e-6)

    def test_undefined_heading_and_quaternion_rejected(self):
        with self.assertRaises(ValueError):
            quaternion_matrix([0., 0., 0., 0.])
        r = np.array([[0., 0., 1.], [0., 1., 0.], [-1., 0., 0.]])
        with self.assertRaises(ValueError):
            build_inputs(np.ones((48, 64)), r, np.zeros(3), np.zeros(3))


if __name__ == '__main__':
    unittest.main()
