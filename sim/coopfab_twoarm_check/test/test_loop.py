# SPDX-License-Identifier: Apache-2.0
"""Parser, placement, and geometric-check tests. No Gazebo."""

import os
import tempfile
import unittest

from coopfab_twoarm_check.loop import (
    CHECK_KIND,
    REACHABLE_SIZE_MM,
    UNREACHABLE_SIZE_MM,
    build_report,
    compare_paths,
    extrusion_layers,
    parse_gcode,
    rejection_detail,
    to_world,
    world_layers,
    write_box_stl,
)
from coopfab_twoarm_check.toolpath import in_band

HERE = os.path.dirname(os.path.abspath(__file__))
PARTS = os.path.join(HERE, "..", "parts")

SMALL_GCODE = """
G90
M82
G21
G1 Z0.2 F600
G1 X0 Y0
G1 X8 Y0 E0.2 F600
G1 X8 Y6 E0.4
G1 X0 Y6 E0.6
G1 X0 Y0 E0.8
G1 Z0.4 F600
G1 X8 Y0 E1.0
G1 X8 Y6 E1.2
G1 X0 Y6 E1.4
G1 X0 Y0 E1.6
"""

TALL_GCODE = """
G90
M82
G1 Z0.2 F600
G1 X0 Y0
G1 X8 Y0 E0.2
G1 X8 Y80 E1.0
G1 X0 Y80 E1.2
G1 X0 Y0 E1.4
"""


class LoopGeometryTest(unittest.TestCase):
    def test_committed_stl_matches_the_generator(self):
        for name, size, solid in (
            ("test_plate.stl", REACHABLE_SIZE_MM, "coopfab_test_plate"),
            ("unreachable_plate.stl", UNREACHABLE_SIZE_MM, "coopfab_unreachable_plate"),
        ):
            with tempfile.TemporaryDirectory() as tmp:
                generated = os.path.join(tmp, name)
                write_box_stl(generated, size, solid)
                with open(generated, encoding="ascii") as handle:
                    expected = handle.read()
            with open(os.path.join(PARTS, name), encoding="ascii") as handle:
                committed = handle.read()
            self.assertEqual(committed, expected)

    def test_small_plate_stays_in_band_and_tall_plate_does_not(self):
        small = world_layers(extrusion_layers(parse_gcode(SMALL_GCODE)))
        self.assertGreaterEqual(len(small), 2)
        self.assertIsNone(rejection_detail(small))
        for point in small[0]["points"]:
            self.assertTrue(in_band(point), point)
        self.assertAlmostEqual(small[0]["z_m"], 0.1610, places=4)
        self.assertAlmostEqual(small[1]["z_m"], 0.1612, places=4)
        tall = world_layers(extrusion_layers(parse_gcode(TALL_GCODE)))
        self.assertEqual(rejection_detail(tall), "out_of_bounds")

    def test_retraction_is_not_extrusion(self):
        gcode = "G90\nM82\nG1 X0 Y0 Z0.2\nG1 X8 Y0 E0.2\nG1 E0.0\nG1 X0 Y0\n"
        segments = parse_gcode(gcode)
        extruding = [segment for segment in segments if segment["extrude"]]
        self.assertEqual(len(extruding), 1)
        self.assertEqual(extruding[0]["end"][0], 8.0)

    def test_empty_deposit_fails_and_a_close_trace_passes(self):
        layers = world_layers(extrusion_layers(parse_gcode(SMALL_GCODE)))
        empty = compare_paths(layers, [])
        self.assertFalse(empty["pass"])
        self.assertEqual(empty["reason"], "no_deposited_path")
        measured = []
        for layer in layers:
            measured.extend(layer["points"])
        close = compare_paths(layers, measured)
        self.assertTrue(close["pass"], close)
        report = build_report(close, layers, None)
        self.assertEqual(report["check_kind"], CHECK_KIND)
        self.assertFalse(report["camera_inspection"])
        self.assertEqual(report["tolerance"]["label"], "sim-derived")
        self.assertTrue(report["pass"])
        dropped = build_report(empty, layers, "dropped_extrusion_rate")
        self.assertFalse(dropped["pass"])
        self.assertEqual(dropped["fault"], "dropped_extrusion_rate")
        self.assertEqual(dropped["commanded_extrusion_rate_m_s"], 0.0)

    def test_g92_keeps_the_second_layer(self):
        gcode = """
G90
M82
G92 E0
G1 Z0.200 F600
G1 X0.200 Y0.200 F600
G1 X7.800 Y0.200 E0.22565
G1 X7.800 Y5.800 E0.39193
G1 X0.200 Y5.800 E0.61758
G1 X0.200 Y0.260 E0.78207
G1 Z0.400 F600
G92 E0
G1 X0.200 Y0.200 F600
G1 X7.800 Y0.200 E0.22565
G1 X7.800 Y5.800 E0.39193
G1 X0.200 Y5.800 E0.61758
G1 X0.200 Y0.260 E0.78207
"""
        layers = world_layers(extrusion_layers(parse_gcode(gcode)))
        self.assertEqual(len(layers), 2)
        self.assertIsNone(rejection_detail(layers))
        self.assertLess(max(point[1] for point in layers[0]["points"]), -0.010)
        self.assertGreater(min(point[0] for point in layers[0]["points"]), 0.180)

    def test_world_origin_maps_the_plate_corner(self):
        point = to_world((0.0, 0.0, 0.2))
        self.assertAlmostEqual(point[0], 0.180, places=6)
        self.assertAlmostEqual(point[1], -0.016, places=6)
        self.assertAlmostEqual(point[2], 0.1610, places=6)


if __name__ == "__main__":
    unittest.main()
