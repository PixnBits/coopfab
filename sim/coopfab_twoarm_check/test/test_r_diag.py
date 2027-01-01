# SPDX-License-Identifier: Apache-2.0
"""Check R diagnostics. No Gazebo and no pass/fail change."""

import os
import tempfile
import unittest

from coopfab_twoarm_check.r_diag import (
    counter_delta,
    empty_r_diag,
    format_r_diag_summary,
    format_r_sample_line,
    note_r_sample,
    parse_cpu_stat,
    parse_loadavg,
    parse_steal,
    public_r_diag,
    read_host_snapshot,
)
from coopfab_twoarm_check.tools import (
    TOOL_TRACK_PEAK_BUDGET_M,
    TOOL_TRACK_RMS_BUDGET_M,
    ToolChanger,
    build_swap_report,
    execute_swap,
    object_id,
)


class RDiagParseTest(unittest.TestCase):
    def test_load_steal_and_throttle_parse(self):
        self.assertEqual(parse_loadavg("1.50 0.80 0.40 2/100 9\n"), (1.5, 0.8, 0.4))
        line = "cpu  10 20 30 40 50 60 70 80 90 100\n"
        self.assertEqual(parse_steal(line), 80)
        counters = parse_cpu_stat(
            "usage_usec 5\nnr_periods 2\nnr_throttled 3\nthrottled_usec 400\n"
        )
        self.assertEqual(counters, {"nr_throttled": 3, "throttled_usec": 400})

    def test_missing_cpu_stat_does_not_raise(self):
        root = tempfile.mkdtemp()
        load_path = os.path.join(root, "loadavg")
        stat_path = os.path.join(root, "stat")
        with open(load_path, "w", encoding="utf-8") as handle:
            handle.write("0.10 0.20 0.30 1/2 3\n")
        with open(stat_path, "w", encoding="utf-8") as handle:
            handle.write("cpu  1 2 3 4 5 6 7 8 9 10\n")
        snap = read_host_snapshot(
            load_path=load_path,
            stat_path=stat_path,
            cpu_stat_path=os.path.join(root, "missing"),
            now=10.0,
        )
        self.assertEqual(snap["load1"], 0.1)
        self.assertEqual(snap["steal"], 8)
        self.assertIsNone(snap["nr_throttled"])
        self.assertIn("cpu.stat", snap["error"])

    def test_snapshot_reads_throttle_counters(self):
        root = tempfile.mkdtemp()
        load_path = os.path.join(root, "loadavg")
        stat_path = os.path.join(root, "stat")
        cpu_path = os.path.join(root, "cpu.stat")
        with open(load_path, "w", encoding="utf-8") as handle:
            handle.write("2.00 1.00 0.50 1/2 3\n")
        with open(stat_path, "w", encoding="utf-8") as handle:
            handle.write("cpu  1 2 3 4 5 6 7 9 0 0\n")
        with open(cpu_path, "w", encoding="utf-8") as handle:
            handle.write("nr_throttled 4\nthrottled_usec 50\n")
        snap = read_host_snapshot(load_path, stat_path, cpu_path, now=1.5)
        self.assertEqual(snap["steal"], 9)
        self.assertEqual(snap["nr_throttled"], 4)
        self.assertEqual(snap["throttled_usec"], 50)
        self.assertIsNone(snap["error"])


class RDiagSampleTest(unittest.TestCase):
    def test_worst_index_is_the_first_maximum(self):
        state = empty_r_diag()
        calls = []

        def snap():
            calls.append(len(calls))
            return {"n": len(calls)}

        errors = [0.0002, 0.001717, 0.001717, 0.0004]
        for index, error in enumerate(errors):
            note_r_sample(state, index, error, 0.1 * index, 2.0, 1000.0 + index, snap)
        self.assertEqual(state["worst_i"], 1)
        self.assertEqual(state["worst_error_m"], 0.001717)
        self.assertEqual(state["worst_t_wall"], 1001.0)
        self.assertEqual(len(state["times"]), 4)
        self.assertEqual(state["worst_snap"]["n"], 2)

    def test_midpoint_reads_once_and_shares_a_new_peak_read(self):
        state = empty_r_diag()
        calls = []

        def snap():
            calls.append(1)
            return {"nr_throttled": len(calls)}

        note_r_sample(state, 0, 0.0001, 0.0, 2.0, 10.0, snap)
        note_r_sample(state, 1, 0.0009, 1.0, 2.0, 11.0, snap)
        note_r_sample(state, 2, 0.0003, 1.5, 2.0, 12.0, snap)
        self.assertEqual(len(calls), 2)
        self.assertEqual(state["mid_i"], 1)
        self.assertIs(state["mid_snap"], state["worst_snap"])

    def test_summary_and_report_do_not_change_the_budget(self):
        state = empty_r_diag()

        def snap():
            return {
                "t_wall": 20.0,
                "load1": 1.0,
                "load5": 1.0,
                "load15": 1.0,
                "steal": 5,
                "nr_throttled": 1,
                "throttled_usec": 10,
                "error": None,
            }

        errors = [0.0004, 0.0009]
        note_r_sample(state, 0, errors[0], 0.0, 2.0, 20.0, snap)
        note_r_sample(state, 1, errors[1], 1.2, 2.0, 21.2, snap)
        state["before"] = {
            "t_wall": 1.0,
            "load1": 0.5,
            "load5": 0.4,
            "load15": 0.3,
            "steal": 4,
            "nr_throttled": 1,
            "throttled_usec": 8,
        }
        state["segment_before"] = dict(state["before"])
        state["segment_after"] = {
            "t_wall": 22.0,
            "load1": 1.5,
            "load5": 1.0,
            "load15": 1.0,
            "steal": 7,
            "nr_throttled": 3,
            "throttled_usec": 30,
        }
        line = format_r_diag_summary(state, errors)
        self.assertIn("worst_i=1", line)
        self.assertIn("worst_t_wall=21.200000", line)
        self.assertIn("worst_error_m=0.000900000", line)
        self.assertIn("segment_delta_nr_throttled=2", line)
        self.assertIn("segment_delta_throttled_usec=22", line)
        self.assertIn("segment_delta_steal=3", line)
        self.assertEqual(
            format_r_sample_line(1, 21.2, 1.2, 0.0009),
            "R sample i=1 t_wall=21.200000 t_sim=1.200000 error_m=0.000900000",
        )
        document = public_r_diag(state, errors)
        self.assertEqual(document["worst_i"], 1)
        self.assertEqual(len(document["samples"]), 2)
        self.assertEqual(TOOL_TRACK_PEAK_BUDGET_M, 0.0017)
        self.assertEqual(TOOL_TRACK_RMS_BUDGET_M, 0.0011)
        self.assertIsNone(counter_delta(None, state["before"], "steal"))


class SwapReportUntouchedTest(unittest.TestCase):
    def test_diagnostics_are_attached_after_the_pass_bit(self):
        changer = ToolChanger()
        changer.set_mounted("left", "gripper")
        changer.set_mounted("right", "none")
        result = execute_swap(
            changer,
            "left",
            "print_head",
            lambda step, bay: None,
            lambda op, tool: None,
        )
        tracking = {
            "peak_m": 0.0004,
            "rms_m": 0.0002,
            "samples": 8,
            "length_m": 0.02,
            "in_band": True,
        }
        report = build_swap_report(
            changer,
            result["steps"],
            [0.0003, 0.0004],
            [0.0002],
            tracking,
            object_id("print_head"),
            {"label": "placeholder"},
            goals=6,
        )
        self.assertIs(report["pass"], True)
        self.assertEqual(report["tolerance"]["track_peak_m"], 0.0017)
        self.assertNotIn("diagnostics", report)
        report["diagnostics"] = public_r_diag(empty_r_diag(), [])
        self.assertIs(report["pass"], True)
        self.assertEqual(report["tolerance"]["track_peak_m"], TOOL_TRACK_PEAK_BUDGET_M)
