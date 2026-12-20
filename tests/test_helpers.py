"""Small helpers that need no ETABS."""

import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from pzbox.etabs import BOX_DRAW_SIZE, color_int  # noqa: E402
from pzbox.model import Settings  # noqa: E402


class ColourTests(unittest.TestCase):
    def test_hex_colour_becomes_the_etabs_integer(self):
        self.assertEqual(color_int("#FF0000"), 255)
        self.assertEqual(color_int("#0000FF"), 16711680)
        self.assertEqual(color_int("#B2182B"), 178 + 24 * 256 + 43 * 65536)

    def test_no_colour_means_the_etabs_default(self):
        self.assertEqual(color_int(""), -1)

    def test_a_malformed_colour_is_refused(self):
        with self.assertRaises(ValueError):
            color_int("#12345")

    def test_the_default_box_colour_is_valid(self):
        self.assertGreater(color_int(Settings().box_color), 0)


class BoxSectionTests(unittest.TestCase):
    def test_the_box_is_drawn_thin(self):
        self.assertLessEqual(BOX_DRAW_SIZE, 1.0)


if __name__ == "__main__":
    unittest.main()
