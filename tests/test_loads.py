"""Tests for moving loads off the removed lengths. No ETABS needed."""

import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from pzbox import geometry as g  # noqa: E402


def moment_of(shares, stations):
    where = {tag: s for s, tag in stations}
    return sum(force * where[tag] for tag, force in shares.items())


class ProjectedLoads(unittest.TestCase):
    def test_gravity_projected(self):
        self.assertAlmostEqual(g.projection_factor(11, (6000.0, 0.0, 0.0)), 1.0)   # beam: all of it
        self.assertAlmostEqual(g.projection_factor(11, (0.0, 0.0, 3500.0)), 0.0)   # column: none
        self.assertAlmostEqual(g.projection_factor(11, (3000.0, 0.0, 4000.0)), 0.6)  # a 3:4 slope

    def test_x_projected(self):
        self.assertAlmostEqual(g.projection_factor(7, (6000.0, 0.0, 0.0)), 0.0)    # beam along X
        self.assertAlmostEqual(g.projection_factor(7, (0.0, 0.0, 3500.0)), 1.0)    # column

    def test_other_directions_are_not_reduced(self):
        for direction in (1, 2, 3, 4, 5, 6, 10):
            self.assertEqual(g.projection_factor(direction, (0.0, 0.0, 3500.0)), 1.0)


class StationsOnTheAxis(unittest.TestCase):
    def test_centred_box_beam_and_column(self):
        box = g.make_box((0.0, 0.0, 0.0), (1.0, 0.0, 0.0), 400.0, 600.0)
        self.assertEqual(g.axis_stations(box.points, (0.0, 0.0, 0.0), (1.0, 0.0, 0.0)),
                         [(-200.0, "W"), (200.0, "E")])
        # a column below the joint, from its I end at the base
        self.assertEqual(g.axis_stations(box.points, (0.0, 0.0, -4000.0), (0.0, 0.0, 1.0)),
                         [(3700.0, "S"), (4300.0, "N")])

    def test_top_flush_beam_axis_is_the_top_edge(self):
        box = g.make_box((0.0, 0.0, 0.0), (1.0, 0.0, 0.0), 400.0, 600.0, g.TOP_FLUSH)
        self.assertEqual([t for _, t in g.axis_stations(box.points, (0.0, 0.0, 0.0), (1.0, 0.0, 0.0))],
                         ["NW", "N", "NE"])


class Shares(unittest.TestCase):
    stations = [(-186.5, "W"), (186.5, "E")]

    def test_uniform_load_on_half_the_box(self):
        piece = (0.0, 186.5, 20.0, 20.0)
        shares = g.line_load_shares(self.stations, piece)
        self.assertAlmostEqual(shares["W"], 0.25 * 3730.0)
        self.assertAlmostEqual(shares["E"], 0.75 * 3730.0)

    def test_total_and_moment_are_kept(self):
        for piece in [(0.0, 186.5, 10.0, 25.0), (20.0, 150.0, -4.0, 9.0), (-100.0, 186.5, 3.0, 3.0)]:
            shares = g.line_load_shares(self.stations, piece)
            self.assertAlmostEqual(sum(shares.values()), g.piece_resultant(piece), places=9)
            self.assertAlmostEqual(moment_of(shares, self.stations), g.piece_first_moment(piece), places=6)

    def test_a_load_that_changes_sign_becomes_a_couple(self):
        piece = (0.0, 186.5, -10.0, 10.0)
        shares = g.line_load_shares(self.stations, piece)
        self.assertAlmostEqual(sum(shares.values()), 0.0, places=9)
        self.assertAlmostEqual(moment_of(shares, self.stations), g.piece_first_moment(piece), places=6)
        self.assertNotAlmostEqual(g.piece_first_moment(piece), 0.0)

    def test_a_load_across_a_station(self):
        stations = [(0.0, "N"), (200.0, "NE"), (400.0, "X")]
        piece = (100.0, 300.0, 5.0, 15.0)
        shares = g.line_load_shares(stations, piece)
        self.assertEqual(set(shares), {"N", "NE", "X"})
        self.assertAlmostEqual(sum(shares.values()), g.piece_resultant(piece), places=9)
        self.assertAlmostEqual(moment_of(shares, stations), g.piece_first_moment(piece), places=6)

    def test_outside_the_stations(self):
        self.assertIsNone(g.line_load_shares(self.stations, (0.0, 300.0, 1.0, 1.0)))
        self.assertIsNone(g.line_load_shares([(0.0, "N")], (0.0, 1.0, 1.0, 1.0)))
        self.assertIsNone(g.point_load_shares(self.stations, 250.0))

    def test_point_load(self):
        self.assertEqual(g.point_load_shares(self.stations, 93.25), {"W": 0.25, "E": 0.75})
        self.assertEqual(g.point_load_shares(self.stations, 186.5), {"W": 0.0, "E": 1.0})

    def test_split_gives_the_removed_pieces(self):
        split = g.split_line_load(0.0, 6000.0, 10.0, 10.0, 186.0, 5814.0)
        self.assertEqual(split.start_piece, (0.0, 186.0, 10.0, 10.0))
        self.assertEqual(split.end_piece, (5814.0, 6000.0, 10.0, 10.0))
        self.assertIsNone(g.split_line_load(500.0, 1000.0, 1.0, 1.0, 186.0, 5814.0).start_piece)


if __name__ == "__main__":
    unittest.main()
