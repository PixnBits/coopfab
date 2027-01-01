# SPDX-License-Identifier: Apache-2.0
"""Check R timestamps and host counters.

These reads do not decide pass/fail and do not sleep. /proc/loadavg and
the aggregate CPU steal field are the kernel's host counters. cpu.stat
is this container's cgroup.
"""

import time


def parse_loadavg(text):
    parts = text.split()
    return float(parts[0]), float(parts[1]), float(parts[2])


def parse_steal(line):
    """Steal ticks from the aggregate `cpu` line of /proc/stat."""
    parts = line.split()
    if not parts or parts[0] != "cpu":
        raise ValueError("not the aggregate cpu line")
    return int(parts[8])


def parse_cpu_stat(text):
    found = {}
    for line in text.splitlines():
        parts = line.split()
        if len(parts) < 2:
            continue
        if parts[0] in ("nr_throttled", "throttled_usec"):
            found[parts[0]] = int(parts[1])
    return found


def empty_r_diag():
    return {
        "times": [],
        "sim": [],
        "worst_i": None,
        "worst_error_m": None,
        "worst_t_wall": None,
        "worst_t_sim": None,
        "worst_snap": None,
        "mid_i": None,
        "mid_snap": None,
        "error": None,
    }


def note_r_sample(state, index, error, elapsed, total, now, snapshot_fn):
    """Store one segment sample.

    snapshot_fn runs only when this sample sets a new peak, or the first
    time sim elapsed crosses the middle of the segment. The error is
    stored before that read.
    """
    state["times"].append(float(now))
    state["sim"].append(float(elapsed))
    need_worst = state["worst_error_m"] is None or float(error) > state["worst_error_m"]
    need_mid = (
        state["mid_snap"] is None
        and float(total) > 0.0
        and float(elapsed) >= (float(total) * 0.5)
    )
    if need_worst:
        state["worst_error_m"] = float(error)
        state["worst_i"] = index
        state["worst_t_wall"] = float(now)
        state["worst_t_sim"] = float(elapsed)
    if not (need_worst or need_mid):
        return
    snap = None
    try:
        snap = snapshot_fn()
    except Exception as exc:
        if state["error"] is None:
            state["error"] = type(exc).__name__
    if need_worst:
        state["worst_snap"] = snap
    if need_mid:
        state["mid_i"] = index
        state["mid_snap"] = snap


def read_host_snapshot(
    load_path="/proc/loadavg",
    stat_path="/proc/stat",
    cpu_stat_path="/sys/fs/cgroup/cpu.stat",
    now=None,
):
    """One non-blocking read of load, steal, and cgroup throttle counters."""
    snap = {
        "t_wall": time.time() if now is None else float(now),
        "load1": None,
        "load5": None,
        "load15": None,
        "steal": None,
        "nr_throttled": None,
        "throttled_usec": None,
        "error": None,
    }
    problems = []
    try:
        with open(load_path, encoding="utf-8") as handle:
            load1, load5, load15 = parse_loadavg(handle.read())
        snap["load1"] = load1
        snap["load5"] = load5
        snap["load15"] = load15
    except (OSError, ValueError, IndexError) as exc:
        problems.append(f"load:{type(exc).__name__}")
    try:
        with open(stat_path, encoding="utf-8") as handle:
            snap["steal"] = parse_steal(handle.readline())
    except (OSError, ValueError, IndexError) as exc:
        problems.append(f"steal:{type(exc).__name__}")
    try:
        with open(cpu_stat_path, encoding="utf-8") as handle:
            counters = parse_cpu_stat(handle.read())
        snap["nr_throttled"] = counters.get("nr_throttled")
        snap["throttled_usec"] = counters.get("throttled_usec")
        if snap["nr_throttled"] is None or snap["throttled_usec"] is None:
            problems.append("cpu.stat:missing")
    except (OSError, ValueError) as exc:
        problems.append(f"cpu.stat:{type(exc).__name__}")
    if problems:
        snap["error"] = ",".join(problems)
    return snap


def counter_delta(later, earlier, key):
    if not later or not earlier:
        return None
    after = later.get(key)
    before = earlier.get(key)
    if after is None or before is None:
        return None
    return int(after) - int(before)


def _fmt_num(value, spec):
    if value is None:
        return "na"
    return format(value, spec)


def format_snap_fields(prefix, snap):
    snap = snap or {}
    return (
        f"{prefix}_t_wall={_fmt_num(snap.get('t_wall'), '.6f')} "
        f"{prefix}_load1={_fmt_num(snap.get('load1'), '.2f')} "
        f"{prefix}_load5={_fmt_num(snap.get('load5'), '.2f')} "
        f"{prefix}_load15={_fmt_num(snap.get('load15'), '.2f')} "
        f"{prefix}_steal={_fmt_num(snap.get('steal'), 'd')} "
        f"{prefix}_nr_throttled={_fmt_num(snap.get('nr_throttled'), 'd')} "
        f"{prefix}_throttled_usec={_fmt_num(snap.get('throttled_usec'), 'd')}"
    )


def format_r_sample_line(index, t_wall, t_sim, error):
    return (
        f"R sample i={index} t_wall={t_wall:.6f} t_sim={t_sim:.6f} "
        f"error_m={error:.9f}"
    )


def format_r_diag_summary(diag, errors):
    worst_i = diag.get("worst_i")
    times = diag.get("times") or []
    sims = diag.get("sim") or []
    if worst_i is None or worst_i < 0 or worst_i >= len(errors):
        worst_error = None
        worst_t = None
        worst_sim = None
    else:
        worst_error = errors[worst_i]
        worst_t = times[worst_i] if worst_i < len(times) else diag.get("worst_t_wall")
        worst_sim = sims[worst_i] if worst_i < len(sims) else diag.get("worst_t_sim")
    before = diag.get("before")
    segment_before = diag.get("segment_before")
    segment_after = diag.get("segment_after")
    fields = [
        "R diag",
        f"worst_i={_fmt_num(worst_i, 'd')}",
        f"worst_t_wall={_fmt_num(worst_t, '.6f')}",
        f"worst_t_sim={_fmt_num(worst_sim, '.6f')}",
        f"worst_error_m={_fmt_num(worst_error, '.9f')}",
        format_snap_fields("before", before),
        format_snap_fields("segment_before", segment_before),
        f"mid_i={_fmt_num(diag.get('mid_i'), 'd')}",
        format_snap_fields("mid", diag.get("mid_snap")),
        format_snap_fields("worst", diag.get("worst_snap")),
        format_snap_fields("segment_after", segment_after),
        "swap_delta_nr_throttled="
        + _fmt_num(counter_delta(segment_before, before, "nr_throttled"), "d"),
        "swap_delta_throttled_usec="
        + _fmt_num(counter_delta(segment_before, before, "throttled_usec"), "d"),
        "swap_delta_steal="
        + _fmt_num(counter_delta(segment_before, before, "steal"), "d"),
        "segment_delta_nr_throttled="
        + _fmt_num(counter_delta(segment_after, segment_before, "nr_throttled"), "d"),
        "segment_delta_throttled_usec="
        + _fmt_num(counter_delta(segment_after, segment_before, "throttled_usec"), "d"),
        "segment_delta_steal="
        + _fmt_num(counter_delta(segment_after, segment_before, "steal"), "d"),
    ]
    if diag.get("error"):
        fields.append(f"diag_error={diag['error']}")
    return " ".join(fields)


def _snap_public(snap):
    if snap is None:
        return None
    keys = (
        "t_wall",
        "load1",
        "load5",
        "load15",
        "steal",
        "nr_throttled",
        "throttled_usec",
        "error",
    )
    return {key: snap.get(key) for key in keys}


def public_r_diag(diag, errors):
    """JSON-safe diagnostics. Omitted from the pass/fail decision."""
    times = diag.get("times") or []
    sims = diag.get("sim") or []
    samples = []
    for index, error in enumerate(errors):
        samples.append(
            {
                "i": index,
                "t_wall": times[index] if index < len(times) else None,
                "t_sim": sims[index] if index < len(sims) else None,
                "error_m": error,
            }
        )
    worst_i = diag.get("worst_i")
    if worst_i is None or worst_i < 0 or worst_i >= len(errors):
        worst_error = None
    else:
        worst_error = errors[worst_i]
    before = diag.get("before")
    segment_before = diag.get("segment_before")
    segment_after = diag.get("segment_after")
    return {
        "before": _snap_public(before),
        "segment_before": _snap_public(segment_before),
        "mid_i": diag.get("mid_i"),
        "mid": _snap_public(diag.get("mid_snap")),
        "worst_i": worst_i,
        "worst_t_wall": diag.get("worst_t_wall"),
        "worst_t_sim": diag.get("worst_t_sim"),
        "worst_error_m": worst_error,
        "worst": _snap_public(diag.get("worst_snap")),
        "segment_after": _snap_public(segment_after),
        "swap_delta_nr_throttled": counter_delta(segment_before, before, "nr_throttled"),
        "swap_delta_throttled_usec": counter_delta(segment_before, before, "throttled_usec"),
        "swap_delta_steal": counter_delta(segment_before, before, "steal"),
        "segment_delta_nr_throttled": counter_delta(
            segment_after, segment_before, "nr_throttled"
        ),
        "segment_delta_throttled_usec": counter_delta(
            segment_after, segment_before, "throttled_usec"
        ),
        "segment_delta_steal": counter_delta(segment_after, segment_before, "steal"),
        "samples": samples,
        "error": diag.get("error"),
    }
