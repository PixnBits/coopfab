# SPDX-License-Identifier: Apache-2.0
"""Phase 5 job gates. No Gazebo and no motion."""

import unittest

from coopfab_twoarm_check.pipeline import (
    PIPELINE_PLACEMENT_BUDGET_M,
    PIPELINE_PRINT_PEAK_BUDGET_M,
    PIPELINE_PRINT_RMS_BUDGET_M,
    PIPELINE_SOLDER_BUDGET_M,
    STAGE_NAMES,
    STAGE_TOOLS,
    TEMP_FAULT_C,
    TEMP_NOMINAL_C,
    TEMP_WINDOW_C,
    build_pipeline_report,
    functional_verdict,
    make_stage,
    placement_ok,
    run_pipeline,
    select_pose,
    solder_pad_ok,
    solder_refusal,
    temperature_in_band,
    tracking_ok,
)
from coopfab_twoarm_check.tools import (
    TOOL_SEAT_BUDGET_M,
    TOOL_TRACK_PEAK_BUDGET_M,
    TOOL_TRACK_RMS_BUDGET_M,
)


def _pass(name, mounted=None):
    tool = mounted or STAGE_TOOLS[name]
    return make_stage(
        name,
        ok=True,
        reason=None,
        entry_mounted=tool,
        exit_mounted=tool,
        verified=True,
        metrics={"label": "sim-derived"},
        goals=1,
    )


class PipelineGateTest(unittest.TestCase):
    def test_budgets_are_the_frozen_tool_gates(self):
        self.assertEqual(PIPELINE_PRINT_PEAK_BUDGET_M, TOOL_TRACK_PEAK_BUDGET_M)
        self.assertEqual(PIPELINE_PRINT_RMS_BUDGET_M, TOOL_TRACK_RMS_BUDGET_M)
        self.assertEqual(PIPELINE_PLACEMENT_BUDGET_M, TOOL_SEAT_BUDGET_M)
        self.assertEqual(PIPELINE_SOLDER_BUDGET_M, TOOL_SEAT_BUDGET_M)
        self.assertEqual(PIPELINE_PLACEMENT_BUDGET_M, 0.0009)
        self.assertEqual(PIPELINE_PRINT_PEAK_BUDGET_M, 0.0017)

    def test_temperature_window_is_closed_and_simulated(self):
        low, high = TEMP_WINDOW_C
        self.assertTrue(temperature_in_band(low))
        self.assertTrue(temperature_in_band(high))
        self.assertTrue(temperature_in_band(TEMP_NOMINAL_C))
        self.assertFalse(temperature_in_band(low - 0.1))
        self.assertFalse(temperature_in_band(high + 0.1))
        self.assertFalse(temperature_in_band(TEMP_FAULT_C))
        self.assertIsNone(solder_refusal(TEMP_NOMINAL_C, fault=None))
        self.assertEqual(
            solder_refusal(TEMP_NOMINAL_C, fault="solder_temperature"),
            "solder_temperature_out_of_band",
        )
        self.assertEqual(
            solder_refusal(TEMP_FAULT_C, fault=None),
            "solder_temperature_out_of_band",
        )

    def test_success_runs_every_stage_in_order(self):
        seen = []

        def perform(name):
            seen.append(name)
            return _pass(name)

        job = run_pipeline(perform, fault=None)
        self.assertEqual(seen, list(STAGE_NAMES))
        self.assertIs(job["pass"], True)
        self.assertEqual(job["status"], "completed")
        self.assertIsNone(job["failing_stage"])
        self.assertEqual(job["not_run"], [])
        self.assertIsNone(job["fault"])

    def test_solder_fault_does_not_call_the_functional_test(self):
        seen = []

        def perform(name):
            seen.append(name)
            if name == "solder":
                return make_stage(
                    name,
                    ok=False,
                    reason="solder_temperature_out_of_band",
                    entry_mounted="gripper",
                    exit_mounted="soldering_iron",
                    verified=True,
                    metrics={"pad_moved": False, "temperature_c": TEMP_FAULT_C},
                    goals=4,
                )
            return _pass(name)

        job = run_pipeline(perform, fault="solder_temperature")
        self.assertEqual(seen, ["print", "post_process", "assemble", "solder"])
        self.assertNotIn("functional_test", seen)
        self.assertIs(job["pass"], False)
        self.assertEqual(job["status"], "halted")
        self.assertEqual(job["failing_stage"], "solder")
        self.assertEqual(job["reason"], "solder_temperature_out_of_band")
        self.assertEqual(job["fault"], "solder_temperature_out_of_band")
        self.assertEqual(job["not_run"], ["functional_test"])

    def test_report_labels_sim_budgets_and_a_placeholder_jig(self):
        job = run_pipeline(lambda name: _pass(name), fault=None)
        job["functional_test"] = {"label": "simulated", "pass": True}
        document = build_pipeline_report(
            "U",
            job,
            {"left": "soldering_iron", "right": "none"},
            {"label": "placeholder"},
            goals=3,
            refusal={"temperature_c": TEMP_NOMINAL_C, "in_band": True, "pad_moved": True},
            dock={"label": "placeholder"},
        )
        self.assertEqual(document["check_kind"], "simulated_geometric_check")
        self.assertIs(document["camera_inspection"], False)
        self.assertEqual(document["tolerance"]["label"], "sim-derived")
        self.assertEqual(document["tolerance"]["placement_m"], TOOL_SEAT_BUDGET_M)
        self.assertEqual(document["tolerance"]["print_peak_m"], TOOL_TRACK_PEAK_BUDGET_M)
        self.assertIs(document["pass"], True)
        self.assertEqual(document["status"], "completed")
        self.assertEqual(len(document["stages"]), 5)
        self.assertIs(document["temperature"]["heater_physics"], False)
        self.assertEqual(document["temperature"]["label"], "simulated")
        self.assertIs(document["placeholder"], True)
        self.assertTrue(placement_ok(TOOL_SEAT_BUDGET_M))
        self.assertFalse(placement_ok(TOOL_SEAT_BUDGET_M + 0.0001))
        self.assertTrue(solder_pad_ok(0.0))
        self.assertFalse(tracking_ok({"peak_m": 0.01, "rms_m": 0.0, "samples": 5, "in_band": True}))

    def test_functional_verdict_and_fixture_spacing(self):
        ok, fields = functional_verdict(
            "pass=true continuity=true voltage_v=3.300 reason=none simulated=true"
        )
        self.assertTrue(ok)
        self.assertEqual(fields["voltage_v"], "3.300")
        failed, failed_fields = functional_verdict(
            "pass=false continuity=false voltage_v=0.000 reason=continuity_open"
        )
        self.assertFalse(failed)
        self.assertEqual(failed_fields["reason"], "continuity_open")
        near = {"tip": (0.20, -0.10, 0.18)}
        far = {"tip": (0.20, -0.22, 0.18)}
        chosen = select_pose([near, far], [(0.20, -0.12, 0.18)], 0.08, prefer_high_y=True)
        self.assertEqual(chosen["tip"], far["tip"])
        self.assertIsNone(select_pose([near], [(0.20, -0.12, 0.18)], 0.08))


if __name__ == "__main__":
    unittest.main()
