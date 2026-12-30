# SPDX-License-Identifier: Apache-2.0
"""Phase 5 placeholder job: print, post-process, assemble, solder, test.

No filament, solder, or heater physics. The soldering-iron temperature
and the functional-test jig are simulated. Print tracking reuses the
sim-derived tool-segment gates. Placement and the solder pad reuse the
sim-derived dock-seat gate. Those constants are not loosened here.
"""

import math

from coopfab_twoarm_check.tools import (
    BUDGET_LABEL,
    TOOL_SEAT_BUDGET_M,
    TOOL_TRACK_PEAK_BUDGET_M,
    TOOL_TRACK_RMS_BUDGET_M,
    tool_geometry,
)

STAGE_NAMES = (
    "print",
    "post_process",
    "assemble",
    "solder",
    "functional_test",
)

# Tool that must be mounted and verified before the stage body runs.
STAGE_TOOLS = {
    "print": "print_head",
    "post_process": "gripper",
    "assemble": "gripper",
    "solder": "soldering_iron",
    "functional_test": "soldering_iron",
}

# Metres. The numbers are the frozen tool gates, not a new measurement
# and not a hardware spec.
PIPELINE_PRINT_PEAK_BUDGET_M = TOOL_TRACK_PEAK_BUDGET_M
PIPELINE_PRINT_RMS_BUDGET_M = TOOL_TRACK_RMS_BUDGET_M
PIPELINE_PLACEMENT_BUDGET_M = TOOL_SEAT_BUDGET_M
PIPELINE_SOLDER_BUDGET_M = TOOL_SEAT_BUDGET_M

TEMP_TOPIC = "/coopfab/solder_tip_temperature"
TEMP_NOMINAL_C = 350.0
TEMP_FAULT_C = 25.0
TEMP_WINDOW_C = (330.0, 370.0)
TEMP_LABEL = "simulated"

FUNCTIONAL_TRIGGER_TOPIC = "/coopfab/functional_test_trigger"
FUNCTIONAL_RESULT_TOPIC = "/coopfab/functional_test"
FUNCTIONAL_LABEL = "simulated"

FAULT_SOLDER_TEMP = "solder_temperature"
FAULT_FUNCTIONAL = "functional_test"

# Wall-clock hold after the tip is on the pad. Not a thermal model.
SOLDER_DWELL_S = 0.4

FIXTURE_NOTE = (
    "Placeholder workcell fixture. Not a measured feeder, jig, component, "
    "or support, and not a mass."
)
PIPELINE_BUDGET_NOTE = (
    "Sim-derived. Print peak and RMS reuse the tool-segment gates "
    "(1.7 mm and 1.1 mm), which are twice a measured Gazebo segment "
    "(peak 0.847 mm, RMS 0.548 mm) rounded up to 0.1 mm. Placement and "
    "the solder pad reuse the dock-seat gate (0.9 mm), twice a measured "
    "seat error of 0.440 mm rounded up to 0.1 mm. Not a hardware spec. "
    "Checks A–T keep those same numbers."
)

FEEDER_ID = "workcell_feeder_bay"
COMPONENT_ID = "workcell_component"
SUPPORT_ID = "workcell_support_tab"
JIG_ID = "workcell_test_jig"


def _dist(a, b):
    return math.sqrt(sum((float(a[i]) - float(b[i])) ** 2 for i in range(3)))


def temperature_in_band(value_c, window=TEMP_WINDOW_C):
    """True when a simulated tip reading is inside the closed window."""
    low, high = window
    value = float(value_c)
    return low <= value <= high


def solder_refusal(temp_c, fault):
    """Reason to skip the solder-pad move, or None when the tip may go.

    An injected thermal fault refuses even if the reading is still inside
    the window. An out-of-band reading refuses on its own. The dock swap
    is not this decision.
    """
    if fault == FAULT_SOLDER_TEMP or not temperature_in_band(temp_c):
        return "solder_temperature_out_of_band"
    return None


def functional_verdict(text):
    """Parse a simulated jig reply. ``ok`` is the pass bit."""
    fields = {"raw": text}
    for token in str(text).split():
        if "=" not in token:
            continue
        key, value = token.split("=", 1)
        fields[key] = value
    ok = fields.get("pass") == "true" and fields.get("continuity") == "true"
    return ok, fields


def select_pose(candidates, blocked_tips, minimum_m, prefer_high_y=False):
    """First pose at least ``minimum_m`` from every blocked tip.

    ``prefer_high_y`` picks the candidate closest to the print band from
    below (the dock cluster sits at a much lower Y).
    """
    ranked = []
    for row in candidates:
        tip = row["tip"]
        if any(_dist(tip, block) < float(minimum_m) for block in blocked_tips):
            continue
        score = float(tip[1]) if prefer_high_y else -float(tip[1])
        ranked.append((score, row))
    if not ranked:
        return None
    ranked.sort(key=lambda item: item[0], reverse=True)
    return ranked[0][1]


def tracking_ok(tracking):
    """Print-stage numbers against the frozen sim-derived segment gates."""
    if not tracking:
        return False
    peak = tracking.get("peak_m")
    rms = tracking.get("rms_m")
    samples = int(tracking.get("samples") or 0)
    if peak is None or rms is None:
        return False
    return (
        samples >= 5
        and float(peak) <= PIPELINE_PRINT_PEAK_BUDGET_M
        and float(rms) <= PIPELINE_PRINT_RMS_BUDGET_M
        and bool(tracking.get("in_band"))
    )


def placement_ok(error_m):
    return error_m is not None and float(error_m) <= PIPELINE_PLACEMENT_BUDGET_M


def solder_pad_ok(error_m):
    return error_m is not None and float(error_m) <= PIPELINE_SOLDER_BUDGET_M


def make_stage(
    name,
    *,
    ok,
    reason,
    entry_mounted,
    exit_mounted,
    verified,
    metrics=None,
    goals=0,
):
    """One stage verdict. ``pass`` matches ``ok`` so reports read either key."""
    return {
        "name": name,
        "ok": bool(ok),
        "pass": bool(ok),
        "status": "passed" if ok else "failed",
        "reason": reason,
        "required_tool": STAGE_TOOLS[name],
        "entry_mounted": entry_mounted,
        "exit_mounted": exit_mounted,
        "mounted_tool": exit_mounted,
        "tool_verified": bool(verified),
        "metrics": metrics or {},
        "goals_sent": int(goals),
    }


def run_pipeline(perform, fault=None):
    """Run the five stages in order. Stop calling ``perform`` after a failure.

    ``perform(name)`` returns a stage dict from ``make_stage``. Later names
    are listed in ``not_run`` and are not passed to ``perform``.
    """
    records = []
    failing = None
    reason = None
    for name in STAGE_NAMES:
        outcome = perform(name)
        if not isinstance(outcome, dict) or "ok" not in outcome:
            raise RuntimeError(f"stage {name} returned no verdict")
        record = dict(outcome)
        record["name"] = name
        record.setdefault("pass", bool(outcome["ok"]))
        record.setdefault("status", "passed" if outcome["ok"] else "failed")
        records.append(record)
        if not outcome["ok"]:
            failing = name
            reason = outcome.get("reason") or "stage_failed"
            break
    seen = {item["name"] for item in records}
    not_run = [name for name in STAGE_NAMES if name not in seen]
    passed = (
        failing is None
        and not not_run
        and len(records) == len(STAGE_NAMES)
        and all(item.get("ok") for item in records)
    )
    return {
        "pass": passed,
        "status": "completed" if passed else "halted",
        "failing_stage": failing,
        "reason": reason,
        "fault": None if passed else (reason or fault),
        "stages": records,
        "not_run": not_run,
    }


def pipeline_error_job(
    completed,
    failing_stage,
    reason,
    entry_mounted=None,
    exit_mounted=None,
    goals=0,
):
    """Job dict when a stage raises instead of returning a verdict.

    ``completed`` are stages that already returned. ``failing_stage`` is
    the one in progress. Later names are ``not_run`` and are not called.
    """
    records = []
    for item in completed or []:
        record = dict(item)
        record.setdefault("pass", bool(item.get("ok")))
        record.setdefault("status", "passed" if item.get("ok") else "failed")
        records.append(record)
    seen = {item.get("name") for item in records}
    if failing_stage and failing_stage not in seen:
        records.append(
            make_stage(
                failing_stage,
                ok=False,
                reason=reason,
                entry_mounted=entry_mounted,
                exit_mounted=exit_mounted,
                verified=False,
                metrics={"label": "sim-derived"},
                goals=int(goals or 0),
            )
        )
        seen.add(failing_stage)
    not_run = [name for name in STAGE_NAMES if name not in seen]
    return {
        "pass": False,
        "status": "error",
        "failing_stage": failing_stage,
        "reason": reason,
        "fault": reason,
        "stages": records,
        "not_run": not_run,
        "events": [],
        "functional_test": None,
    }


def pipeline_error_summary(check, job, goals):
    """One status token line. Values have no spaces, so field parsers keep them."""
    prefix = "U done" if check == "U" else "V halted"
    failing = job.get("failing_stage") or "none"
    reason = str(job.get("reason") or "none")
    reason_token = reason.split(":", 1)[0].strip().split()
    reason_token = reason_token[0] if reason_token else "none"
    not_run = ",".join(job.get("not_run") or []) or "none"
    return (
        f"{prefix} pass=false status=error failing_stage={failing} "
        f"reason={reason_token} "
        f"stages={len(job.get('stages') or [])} not_run={not_run} "
        f"goals={int(goals)} refusal_goals=0 joint_span_rad=na pad_moved=false"
    )


def pipeline_error_record(
    check,
    completed,
    failing_stage,
    reason,
    mounted,
    fixtures,
    dock,
    goals,
    entry_mounted=None,
    exit_mounted=None,
    stage_goals=0,
    commit=None,
    bag=None,
):
    """Report, failing manifest, and status line for a pipeline exception."""
    job = pipeline_error_job(
        completed,
        failing_stage,
        reason,
        entry_mounted=entry_mounted,
        exit_mounted=exit_mounted,
        goals=stage_goals,
    )
    document = build_pipeline_report(
        check,
        job,
        mounted,
        fixtures,
        goals,
        None,
        dock,
    )
    manifest = build_pipeline_manifest(
        commit,
        "fail",
        bag,
        check,
        job,
        fixtures,
        dock,
    )
    summary = pipeline_error_summary(check, job, goals)
    return job, document, manifest, summary


def _round_m(value):
    if value is None:
        return None
    return round(float(value), 6)


def _tolerance():
    return {
        "label": BUDGET_LABEL,
        "print_peak_m": PIPELINE_PRINT_PEAK_BUDGET_M,
        "print_rms_m": PIPELINE_PRINT_RMS_BUDGET_M,
        "placement_m": PIPELINE_PLACEMENT_BUDGET_M,
        "solder_pad_m": PIPELINE_SOLDER_BUDGET_M,
        "note": PIPELINE_BUDGET_NOTE,
    }


def _stage_public(record):
    """JSON-ready stage. Metrics keep their own labels."""
    metrics = dict(record.get("metrics") or {})
    for key in (
        "peak_m",
        "rms_m",
        "length_m",
        "placement_error_m",
        "pad_error_m",
        "pad_distance_m",
    ):
        if key in metrics:
            metrics[key] = _round_m(metrics[key])
    return {
        "name": record.get("name"),
        "pass": bool(record.get("pass")),
        "status": record.get("status"),
        "reason": record.get("reason"),
        "required_tool": record.get("required_tool"),
        "entry_mounted": record.get("entry_mounted"),
        "exit_mounted": record.get("exit_mounted"),
        "mounted_tool": record.get("mounted_tool"),
        "tool_verified": bool(record.get("tool_verified")),
        "goals_sent": int(record.get("goals_sent") or 0),
        "wall_s": record.get("wall_s"),
        "metrics": metrics,
    }


def build_pipeline_report(
    check,
    job,
    mounted,
    fixtures,
    goals,
    refusal,
    dock,
):
    """End-to-end job report. ``refusal`` is the solder-pad gate, or None."""
    stages = [_stage_public(item) for item in job["stages"]]
    refusal = refusal or {}
    return {
        "check_kind": "simulated_geometric_check",
        "camera_inspection": False,
        "check": check,
        "pass": bool(job["pass"]),
        "status": job["status"],
        "fault": job.get("fault") if not job["pass"] else None,
        "failing_stage": job.get("failing_stage"),
        "reason": job.get("reason"),
        "refused": bool(refusal.get("refused")),
        "stages": stages,
        "not_run": list(job.get("not_run") or []),
        "mounted_tool": mounted,
        "goals_sent": int(goals),
        "refusal_goals": int(refusal.get("goals") or 0),
        "joint_span_rad": _round_m(refusal.get("joint_span_rad")),
        "pad_moved": bool(refusal.get("pad_moved")),
        "pad_distance_m": _round_m(refusal.get("pad_distance_m")),
        "tolerance": _tolerance(),
        "temperature": {
            "label": TEMP_LABEL,
            "heater_physics": False,
            "topic": TEMP_TOPIC,
            "window_c": [TEMP_WINDOW_C[0], TEMP_WINDOW_C[1]],
            "nominal_c": TEMP_NOMINAL_C,
            "value_c": refusal.get("temperature_c", job.get("temperature_c")),
            "in_band": refusal.get("in_band", job.get("temperature_in_band")),
        },
        "functional_test": job.get("functional_test"),
        "fixtures": fixtures,
        "dock": dock,
        "tools": tool_geometry(),
        "placeholder": True,
        "geometry_label": "placeholder",
        "events": list(job.get("events") or []),
    }


def build_pipeline_manifest(commit, result, bag, check, job, fixtures, dock, refusal_bag=None):
    """Manifest for one Phase 5 job. The bag is the MCAP directory."""
    document = {
        "commit": commit,
        "result": result,
        "report": "report.json",
        "bag": bag,
        "executed_path": "phase5_pipeline",
        "pipeline": {
            "label": "placeholder",
            "check": check,
            "status": job["status"],
            "pass": bool(job["pass"]),
            "failing_stage": job.get("failing_stage"),
            "reason": job.get("reason"),
            "stages": [
                {
                    "name": item.get("name"),
                    "pass": bool(item.get("pass")),
                    "status": item.get("status"),
                    "required_tool": item.get("required_tool"),
                    "entry_mounted": item.get("entry_mounted"),
                    "exit_mounted": item.get("exit_mounted"),
                    "tool_verified": bool(item.get("tool_verified")),
                }
                for item in job["stages"]
            ],
            "not_run": list(job.get("not_run") or []),
            "fixtures": fixtures,
            "dock": dock,
            "geometry": tool_geometry(),
            "tolerance": _tolerance(),
        },
    }
    if refusal_bag:
        document["refusal_bag"] = refusal_bag
    return document
