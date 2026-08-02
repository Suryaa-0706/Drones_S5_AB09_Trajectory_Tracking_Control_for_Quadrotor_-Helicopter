import unittest

from quadrotor.simulation import simulate
from quadrotor.trajectory import hover_trajectory


class SimulationTests(unittest.TestCase):
    def test_simulation_returns_history(self):
        history = simulate(hover_trajectory())
        self.assertTrue(len(history) > 1)
        self.assertIn("state", history[0])


if __name__ == "__main__":
    unittest.main()
