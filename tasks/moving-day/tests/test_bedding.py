import sys
import unittest
from pathlib import Path
from types import SimpleNamespace

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from env.cloth import HEAD, L, W, NX, NY, measure
from env.move import smooth


class BeddingTest(unittest.TestCase):
    def setUp(self):
        self.grid = np.zeros((NX, NY, 3))
        self.grid[:, :, 0] = np.linspace(HEAD - L, HEAD, NX)[:, None]
        self.grid[:, :, 1] = np.linspace(-W / 2, W / 2, NY)
        self.grid[:, :, 2] = 0.745

    def stats(self):
        return measure(SimpleNamespace(flexvert_xpos=self.grid.reshape(-1, 3)))

    def test_middle_matters_even_with_aligned_corners(self):
        self.assertTrue(smooth(self.stats()))
        self.grid[0, NY // 2, 0] += 0.06
        self.assertFalse(smooth(self.stats()))

    def test_double_layer_does_not_double_coverage(self):
        self.grid[:10] = self.grid[20:10:-1]
        self.assertLess(self.stats()["coverage"], 0.5)

    def test_wrinkles(self):
        self.grid[::2, :, 2] += 0.012
        self.assertFalse(smooth(self.stats()))
