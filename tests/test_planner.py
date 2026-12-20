"""Tests that need no ETABS: geometry, load splitting and joint planning."""

import math
import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from pzbox import geometry as g  # noqa: E402
from pzbox.model import BEAM, COLUMN, Frame, PointInfo, Section, Settings, Snapshot  # noqa: E402
from pzbox.planner import plan_boxes  # noqa: E402

COL = Section("COL", "I", depth=372.0, width=374.0, area=25000.0, i33=6.4e8, i22=2.1e8,
              e=200000.0, unit_weight=7.85e-5, unit_mass=8.0e-9)
BM = Section("BM", "I", depth=600.0, width=228.0, area=12900.0, i33=7.6e8, i22=2.9e7,
             e=200000.0, unit_weight=7.85e-5, unit_mass=8.0e-9)
BM_SMALL = Section("BMS", "I", depth=530.0, width=210.0, area=11000.0, i33=5.0e8, i22=2.0e7,
                   e=200000.0, unit_weight=7.85e-5, unit_mass=8.0e-9)


def frame_model(bays=2, storeys=2, bay=6000.0, height=4000.0, beam_sections=None):
    """A planar frame in the X-Z plane, columns strong axis in the plane."""

    points, frames = {}, {}
    for s in range(storeys + 1):
        for c in range(bays + 1):
            name = f"P{s}{c}"
            points[name] = PointInfo(name, (c * bay, 0.0, s * height), story=f"S{s}",
                                     restrained=(s == 0))
    for s in range(1, storeys + 1):
        for c in range(bays + 1):
            name = f"C{s}{c}"
            frames[name] = Frame(name, "COL", f"S{s}", f"P{s-1}{c}", f"P{s}{c}",
                                 points[f"P{s-1}{c}"].xyz, points[f"P{s}{c}"].xyz, COLUMN,
                                 local1=(0, 0, 1), local2=(1, 0, 0), local3=(0, 1, 0))
        for c in range(bays):
            name = f"B{s}{c}"
            section = (beam_sections or {}).get(name, "BM")
            frames[name] = Frame(name, section, f"S{s}", f"P{s}{c}", f"P{s}{c+1}",
                                 points[f"P{s}{c}"].xyz, points[f"P{s}{c+1}"].xyz, BEAM,
                                 local1=(1, 0, 0), local2=(0, 0, 1), local3=(0, -1, 0))
    return Snapshot(points=points, frames=frames,
                    sections={"COL": COL, "BM": BM, "BMS": BM_SMALL})


class BoxedModelTests(unittest.TestCase):
    def test_a_boxed_model_gives_one_clear_message(self):
        pts = {"P0": (0.0, 0.0, 0.0), "S": (0.0, 0.0, 3700.0), "SE": (186.0, 0.0, 3700.0),
               "E": (186.0, 0.0, 4000.0), "NE": (186.0, 0.0, 4300.0), "N": (0.0, 0.0, 4300.0),
               "NW": (-186.0, 0.0, 4300.0), "W": (-186.0, 0.0, 4000.0), "SW": (-186.0, 0.0, 3700.0),
               "Q": (6000.0, 0.0, 4000.0)}
        points = {n: PointInfo(n, xyz, restrained=(n == "P0")) for n, xyz in pts.items()}
        frames = {
            "C1": Frame("C1", "COL", "S1", "P0", "S", pts["P0"], pts["S"], COLUMN,
                        local1=(0, 0, 1), local2=(1, 0, 0), local3=(0, 1, 0)),
            "B1": Frame("B1", "BM", "S1", "E", "Q", pts["E"], pts["Q"], BEAM,
                        local1=(1, 0, 0), local2=(0, 0, 1), local3=(0, -1, 0)),
        }
        ring = ["S", "SE", "E", "NE", "N", "NW", "W", "SW"]
        for a, b in zip(ring, ring[1:] + ring[:1]):
            kind = COLUMN if pts[a][0] == pts[b][0] else BEAM
            frames[f"R_{a}-{b}"] = Frame(f"R_{a}-{b}", "PZBOX_RIGID", "S1", a, b, pts[a], pts[b], kind)
        snap = Snapshot(points=points, frames=frames, sections={"COL": COL, "BM": BM})
        plan = plan_boxes(snap, Settings())
        self.assertEqual(plan.joints, [])
        self.assertEqual(plan.skipped, [])
        self.assertFalse(plan.ok)
        self.assertEqual(len(plan.errors), 1)
        self.assertIn("already has 8 box members", plan.errors[0])


class GeometryTests(unittest.TestCase):
    def test_centred_box(self):
        box = g.make_box((1000.0, 0.0, 4000.0), (1.0, 0.0, 0.0), 372.0, 600.0, g.CENTRED)
        self.assertEqual(len(box.points), 8)
        self.assertEqual(len(box.ring), 8)
        self.assertEqual(box.xyz("E"), (1186.0, 0.0, 4000.0))
        self.assertEqual(box.xyz("N"), (1000.0, 0.0, 4300.0))
        self.assertEqual(box.xyz("SW"), (814.0, 0.0, 3700.0))
        # the ring is closed and visits every point once
        self.assertEqual([a for a, _ in box.ring], [b for _, b in box.ring][-1:] + [b for _, b in box.ring][:-1])

    def test_top_flush_box_with_a_shallower_beam(self):
        box = g.make_box((0.0, 0.0, 4000.0), (1.0, 0.0, 0.0), 372.0, 600.0, g.TOP_FLUSH,
                         face_levels={"E": [4000.0 - 265.0], "W": [3700.0]})
        self.assertEqual(box.xyz("N"), (0.0, 0.0, 4000.0))
        self.assertEqual(box.xyz("S"), (0.0, 0.0, 3400.0))
        self.assertEqual(box.xyz("E1"), (186.0, 0.0, 3735.0))
        self.assertEqual(len(box.ring), 9)
        self.assertEqual(g.face_tag(box, "E", 3735.0), "E1")
        self.assertEqual(g.face_tag(box, "W", 3700.0), "W")

    def test_box_along_y(self):
        box = g.make_box((0.0, 0.0, 0.0), (0.0, 1.0, 0.0), 400.0, 500.0)
        self.assertEqual(box.xyz("E"), (0.0, 200.0, 0.0))

    def test_split_uniform_load(self):
        split = g.split_line_load(0.0, 6000.0, 10.0, 10.0, 186.0, 5814.0)
        self.assertEqual(split.kept, (0.0, 5628.0, 10.0, 10.0))
        self.assertAlmostEqual(split.lost_start, 1860.0)
        self.assertAlmostEqual(split.lost_end, 1860.0)

    def test_split_triangular_load_keeps_the_total(self):
        split = g.split_line_load(0.0, 6000.0, 0.0, 12.0, 300.0, 5700.0)
        d1, d2, v1, v2 = split.kept
        kept = 0.5 * (v1 + v2) * (d2 - d1)
        self.assertAlmostEqual(kept + split.lost_start + split.lost_end, 0.5 * 12.0 * 6000.0)
        self.assertAlmostEqual(v1, 0.6)

    def test_hidden_connections(self):
        self.assertAlmostEqual(g.point_inside_segment((5, 0, 0), (0, 0, 0), (10, 0, 0), 0.1), 5.0)
        self.assertIsNone(g.point_inside_segment((0, 0, 0), (0, 0, 0), (10, 0, 0), 0.1))
        self.assertTrue(g.segments_cross((0, 0, 0), (10, 0, 0), (5, 0, -5), (5, 0, 5), 0.1))
        self.assertFalse(g.segments_cross((0, 0, 0), (10, 0, 0), (0, 0, 0), (0, 0, 5), 0.1))

    def test_names(self):
        self.assertEqual(g.point_name("12", "NE"), "12_PZ_NE")
        self.assertEqual(g.ring_frame_name("12", "NW", "N"), "12_PZ_NW-N")
        self.assertLessEqual(len(g.point_name("x" * 40, "NE")), g.MAX_NAME_LENGTH)


class PlannerTests(unittest.TestCase):
    def test_centred_plan(self):
        plan = plan_boxes(frame_model(), Settings())
        self.assertEqual(plan.errors, [])
        self.assertEqual(len(plan.joints), 6)
        self.assertEqual(len(plan.changes), 4 + 6)
        beam = plan.changes["B10"]
        self.assertAlmostEqual(beam.cut_start, 186.0)
        self.assertAlmostEqual(beam.cut_end, 186.0)
        self.assertEqual(beam.new_i, "P10_PZ_E")
        lower = plan.changes["C10"]
        self.assertEqual(lower.new_j, "P10_PZ_S")
        self.assertAlmostEqual(lower.cut_end, 300.0)
        upper = plan.changes["C20"]
        self.assertEqual((upper.new_i, upper.new_j), ("P10_PZ_N", "P20_PZ_S"))
        self.assertAlmostEqual(upper.cut_start, 300.0)
        self.assertAlmostEqual(plan.rigid["i33"], 100.0 * 7.6e8)

    def test_top_flush_plan(self):
        plan = plan_boxes(frame_model(), Settings(placement=g.TOP_FLUSH))
        self.assertEqual(len(plan.joints), 6)
        jp = next(j for j in plan.joints if j.joint == "P11")
        self.assertEqual(jp.names["N"], "P11")
        self.assertEqual(jp.box.xyz("E")[2], 3700.0)
        upper = plan.changes["C21"]
        self.assertEqual(upper.new_i, "P11")          # column above stays on the joint
        self.assertEqual(upper.new_j, "P21_PZ_S")
        self.assertAlmostEqual(plan.changes["C11"].cut_end, 600.0)

    def test_top_flush_needs_both_beam_ends_boxed(self):
        snap = frame_model()
        for name in ("P10", "P11", "P12"):
            snap.points[name].selected = True
        plan = plan_boxes(snap, Settings(placement=g.TOP_FLUSH, scope="selected"))
        self.assertEqual(sorted(j.joint for j in plan.joints), ["P10", "P11", "P12"])
        # without P10, beam B10 would slope at P11; P12 then loses its neighbour too
        snap.points["P10"].selected = False
        plan = plan_boxes(snap, Settings(placement=g.TOP_FLUSH, scope="selected"))
        self.assertEqual(plan.joints, [])
        self.assertEqual({s.code for s in plan.skipped}, {"FAR_END_NOT_BOXED"})
        # the centred placement keeps beams level, so a partial selection is fine
        plan = plan_boxes(snap, Settings(scope="selected"))
        self.assertEqual(sorted(j.joint for j in plan.joints), ["P11", "P12"])

    def test_unequal_beams_top_flush(self):
        snap = frame_model(beam_sections={"B10": "BMS", "B20": "BMS"})
        plan = plan_boxes(snap, Settings(placement=g.TOP_FLUSH))
        jp = next(j for j in plan.joints if j.joint == "P11")
        self.assertEqual(jp.box.height, 600.0)
        self.assertIn("W1", jp.box.tags)          # the shallower beam on the west face
        self.assertAlmostEqual(jp.box.xyz("W1")[2], 4000.0 - 265.0)
        beam_end = next(e for e in jp.member_ends if e.frame == "B10")
        self.assertEqual(beam_end.tag, "W1")

    def test_pinned_beam_from_another_direction(self):
        snap = frame_model()
        snap.points["Q"] = PointInfo("Q", (6000.0, 5000.0, 4000.0))
        snap.frames["G1"] = Frame("G1", "BM", "S1", "P11", "Q", (6000.0, 0.0, 4000.0),
                                  (6000.0, 5000.0, 4000.0), BEAM, release_i=(False,) * 5 + (True,),
                                  release_j=(False,) * 5 + (True,), local2=(0, 0, 1))
        centred = plan_boxes(snap, Settings())
        self.assertIn("P11", {s.joint for s in centred.skipped if s.code == "OUT_OF_PLANE"})
        flush = plan_boxes(snap, Settings(placement=g.TOP_FLUSH))
        jp = next(j for j in flush.joints if j.joint == "P11")
        self.assertIn("G1", jp.kept_on_joint)

    def test_weak_axis_and_rotated_columns(self):
        snap = frame_model()
        snap.frames["C11"].local2 = (0.0, 1.0, 0.0)
        snap.frames["C21"].local2 = (0.0, 1.0, 0.0)
        plan = plan_boxes(snap, Settings())
        jp = next(j for j in plan.joints if j.joint == "P11")
        self.assertEqual(jp.box.width, 374.0)
        snap.frames["C11"].local2 = (math.cos(0.5), math.sin(0.5), 0.0)
        plan = plan_boxes(snap, Settings())
        self.assertIn("P11", {s.joint for s in plan.skipped if s.code == "COLUMN_ROTATED"})

    def test_rerun_is_refused(self):
        snap = frame_model()
        snap.points["P11_PZ_NE"] = PointInfo("P11_PZ_NE", (6186.0, 0.0, 4300.0))
        plan = plan_boxes(snap, Settings())
        self.assertTrue(any("already exists" in e for e in plan.errors))
        self.assertFalse(plan.ok)


if __name__ == "__main__":
    unittest.main()
