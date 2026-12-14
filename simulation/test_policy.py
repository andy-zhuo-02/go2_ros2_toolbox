"""CPU regression tests. Run with python -m unittest simulation.test_policy."""

from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest

import torch

from .policy import CHECKPOINT, load_actor, observation


def lab_arrays(**tensors):
    """Mirror the public ProxyArray.torch interface without launching Kit."""
    return SimpleNamespace(**{key: SimpleNamespace(torch=tensor) for key, tensor in tensors.items()})


def sample():
    zero = torch.zeros(1, 12)
    robot = lab_arrays(
        root_lin_vel_b=zero[:, :3], root_ang_vel_b=zero[:, :3],
        projected_gravity_b=torch.tensor([[0., 0., -1.]]),
        joint_pos=zero, default_joint_pos=zero,
        joint_vel=zero, default_joint_vel=zero,
    )
    scanner = lab_arrays(pos_w=torch.tensor([[0., 0., 0.4]]), ray_hits_w=torch.zeros(1, 187, 3))
    return robot, scanner


class PolicyTest(unittest.TestCase):
    def test_order_offsets_and_height_clipping(self):
        robot, scanner = sample()
        robot.joint_pos.torch = torch.full((1, 12), 2.)
        robot.default_joint_pos.torch = torch.ones(1, 12)
        robot.joint_vel.torch = torch.full((1, 12), 3.)
        scanner.ray_hits_w.torch[0, :2, 2] = torch.tensor([-2., 2.])
        command = torch.tensor([[0.1, 0.2, 0.3]])
        obs = observation(robot, scanner, command, torch.full((1, 12), 4.))
        expected = [0.] * 8 + [-1., 0.1, 0.2, 0.3] + [1.] * 12 + [3.] * 12 + [4.] * 12
        expected += [1., -1.] + [-0.1] * 185
        torch.testing.assert_close(obs, torch.tensor([expected]))

    def test_rejects_damaged_cache(self):
        with TemporaryDirectory() as directory:
            path = Path(directory) / "damaged.pt"
            path.write_bytes(b"not a checkpoint")
            with self.assertRaisesRegex(ValueError, "SHA-256"):
                load_actor("cpu", path)

    @unittest.skipUnless(CHECKPOINT.is_file(), "run python -m simulation.policy to cache the model")
    def test_checkpoint(self):
        obs = observation(*sample(), torch.zeros(1, 3), torch.zeros(1, 12))
        actual = load_actor("cpu")(obs)
        expected = torch.tensor([[
            -1.27665, 0.99305, -1.42211, 1.49951, -0.07816, -0.32491,
            -0.33532, -0.82454, 1.45575, 1.97726, 0.83699, 1.00258,
        ]])
        torch.testing.assert_close(actual, expected, rtol=0, atol=1e-4)


if __name__ == "__main__":
    unittest.main()
