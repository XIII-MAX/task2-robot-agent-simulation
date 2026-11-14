import unittest
import numpy as np
from tools_v8.export_nurec_compat import pad_sh_coefficients


class TestSHCompatibility(unittest.TestCase):
    def test_sh0_padding_adds_no_directional_radiance(self):
        actual=pad_sh_coefficients(np.empty((4,0),np.float32),0,3)
        self.assertEqual(actual.shape,(4,45))
        self.assertFalse(actual.any())

    def test_existing_directional_coefficients_preserved_exactly(self):
        source=np.arange(18,dtype=np.float32).reshape(2,9)
        actual=pad_sh_coefficients(source,1,3)
        np.testing.assert_array_equal(actual[:,:9],source)
        self.assertFalse(actual[:,9:].any())

    def test_no_silent_truncation_or_incorrect_layout(self):
        with self.assertRaises(ValueError):pad_sh_coefficients(np.zeros((2,45)),3,0)
        with self.assertRaises(ValueError):pad_sh_coefficients(np.zeros((2,9)),0,3)
