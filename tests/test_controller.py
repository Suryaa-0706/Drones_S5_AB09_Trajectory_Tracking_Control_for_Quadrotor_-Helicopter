import unittest

from quadrotor.config import QuadrotorConfig
from quadrotor.controller import BacksteppingController
from quadrotor.dynamics import QuadrotorState
from quadrotor.trajectory import hover_trajectory


class ControllerTests(unittest.TestCase):
    def test_hover_reference_produces_positive_thrust(self):
        cfg = QuadrotorConfig()
        controller = BacksteppingController(cfg)
        state = QuadrotorState(z=0.0)
        ref = hover_trajectory((0.0, 0.0, 1.0))(0.0)

        u = controller.control(state, ref)

        self.assertGreater(u.thrust, 0.0)


if __name__ == "__main__":
    unittest.main()
