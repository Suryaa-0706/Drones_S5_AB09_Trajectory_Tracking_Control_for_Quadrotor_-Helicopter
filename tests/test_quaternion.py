import math
import unittest

from quadrotor.quaternion import from_euler, multiply, normalize, rotate_vector


class QuaternionTests(unittest.TestCase):
    def test_normalize(self):
        q = normalize((2.0, 0.0, 0.0, 0.0))
        self.assertEqual(q, (1.0, 0.0, 0.0, 0.0))

    def test_multiply_identity(self):
        q = from_euler(0.1, -0.2, 0.3)
        out = multiply((1.0, 0.0, 0.0, 0.0), q)
        self.assertAlmostEqual(out[0], q[0])
        self.assertAlmostEqual(out[1], q[1])
        self.assertAlmostEqual(out[2], q[2])
        self.assertAlmostEqual(out[3], q[3])

    def test_rotate_vector_z_90(self):
        q = from_euler(0.0, 0.0, math.pi / 2.0)
        v = rotate_vector(q, (1.0, 0.0, 0.0))
        self.assertAlmostEqual(v[0], 0.0, places=6)
        self.assertAlmostEqual(v[1], 1.0, places=6)


if __name__ == "__main__":
    unittest.main()
