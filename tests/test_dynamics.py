import unittest

from quadrotor.config import QuadrotorConfig
from quadrotor.dynamics import ControlInput, QuadrotorDynamics, QuadrotorState


class DynamicsTests(unittest.TestCase):
    def test_hover_thrust_keeps_height_near_constant(self):
        cfg = QuadrotorConfig()
        dynamics = QuadrotorDynamics(cfg)
        state = QuadrotorState(z=1.0)
        u = ControlInput(thrust=cfg.mass * cfg.gravity, moments=(0.0, 0.0, 0.0))

        for _ in range(200):
            state = dynamics.step(state, u, 0.01)

        self.assertAlmostEqual(state.z, 1.0, places=2)


if __name__ == "__main__":
    unittest.main()
