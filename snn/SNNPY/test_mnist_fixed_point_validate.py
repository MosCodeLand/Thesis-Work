import unittest

import numpy as np

from mnist_fixed_point_validate import dense_lif, read_hex_signed


class MnistFixedPointValidateTests(unittest.TestCase):
    def test_dense_lif_threshold_reset(self):
        spikes = np.array([[1, 1]], dtype=np.int16)
        weights = np.array([[16, 16]], dtype=np.int32)
        bias = np.array([0], dtype=np.int32)
        membrane = np.array([[255]], dtype=np.int32)
        output, new_membrane = dense_lif(spikes, weights, bias, membrane)
        self.assertEqual(output[0, 0], 1)
        self.assertEqual(int(new_membrane[0, 0]), 18)


if __name__ == "__main__":
    unittest.main()
