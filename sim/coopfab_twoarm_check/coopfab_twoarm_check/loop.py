# SPDX-License-Identifier: Apache-2.0
"""STL to layered nozzle path, and the simulated geometric check.

No filament physics. The slicer is the Ubuntu noble ``slic3r`` package,
pinned in the image. World placement keeps the test plate on the left
arm's in-band line. Tolerances are sim-derived, not a camera or a
hardware spec.
"""

import hashlib
import math
import os
import re
import subprocess

from coopfab_twoarm_check.toolpath import PRINT_SPEED_M_S, in_band

# Ubuntu noble universe pin. dpkg version, not the short ``slic3r --version``.
SLICER_NAME = "slic3r"
SLICER_VERSION = "1.3.0+dfsg1-5build6"

# Millimetres. Two 0.2 mm layers, one perimeter, no infill.
REACHABLE_SIZE_MM = (8.0, 6.0, 0.4)
UNREACHABLE_SIZE_MM = (8.0, 80.0, 0.4)
LAYER_HEIGHT_MM = 0.2
EXTRUSION_WIDTH_MM = 0.4
FILAMENT_DIAMETER_MM = 1.75

# World metres. First slicer layer (z = 0.2 mm) lands at 0.1610 m, on the
# left-arm line check G traces near z = 0.161 m. The plate's +Y edge is
# that line (y = -0.010). The 80 mm plate leaves the band.
PART_ORIGIN_XY_M = (0.180, -0.016)
SURFACE_TOP_Z_M = 0.1608

# Sim-derived geometric tolerance, metres. Gazebo Harmonic with Bullet
# Featherstone, layered plate, left nozzle: peak 0.198 mm, RMS 0.108 mm.
# Twice those errors, rounded up to 0.1 mm. Not a camera inspection
# threshold and not a hardware spec.
SIM_LOOP_PEAK_BUDGET_M = 0.0004
SIM_LOOP_RMS_BUDGET_M = 0.0003

CHECK_KIND = "simulated_geometric_check"
SHA_RE = re.compile(r"^[0-9a-f]{40}$")
_WORD = re.compile(r"([A-Za-z])\s*(-?[0-9]+(?:\.[0-9]+)?(?:[eE][-+]?[0-9]+)?)")


def write_box_stl(path, size_mm, name):
    """ASCII STL of a box from the origin to ``size_mm`` (millimetres)."""
    sx, sy, sz = (float(value) for value in size_mm)
    if min(sx, sy, sz) <= 0.0:
        raise ValueError("box size must be positive")
    vertices = [
        (0.0, 0.0, 0.0),
        (sx, 0.0, 0.0),
        (sx, sy, 0.0),
        (0.0, sy, 0.0),
        (0.0, 0.0, sz),
        (sx, 0.0, sz),
        (sx, sy, sz),
        (0.0, sy, sz),
    ]
    # Outward faces. Two triangles each, right-hand winding.
    faces = [
        ((0.0, 0.0, -1.0), 0, 2, 1),
        ((0.0, 0.0, -1.0), 0, 3, 2),
        ((0.0, 0.0, 1.0), 4, 5, 6),
        ((0.0, 0.0, 1.0), 4, 6, 7),
        ((0.0, -1.0, 0.0), 0, 1, 5),
        ((0.0, -1.0, 0.0), 0, 5, 4),
        ((0.0, 1.0, 0.0), 3, 7, 6),
        ((0.0, 1.0, 0.0), 3, 6, 2),
        ((-1.0, 0.0, 0.0), 0, 4, 7),
        ((-1.0, 0.0, 0.0), 0, 7, 3),
        ((1.0, 0.0, 0.0), 1, 2, 6),
        ((1.0, 0.0, 0.0), 1, 6, 5),
    ]
    lines = [f"solid {name}"]
    for normal, a, b, c in faces:
        lines.append(f"  facet normal {normal[0]} {normal[1]} {normal[2]}")
        lines.append("    outer loop")
        for index in (a, b, c):
            x, y, z = vertices[index]
            lines.append(f"      vertex {x} {y} {z}")
        lines.append("    endloop")
        lines.append("  endfacet")
    lines.append(f"endsolid {name}")
    text = "\n".join(lines) + "\n"
    os.makedirs(os.path.dirname(path) or ".", exist_ok=True)
    with open(path, "w", encoding="ascii", newline="\n") as handle:
        handle.write(text)
    return text


def sha256_file(path):
    digest = hashlib.sha256()
    with open(path, "rb") as handle:
        for chunk in iter(lambda: handle.read(65536), b""):
            digest.update(chunk)
    return digest.hexdigest()


def sha256_text(text):
    return hashlib.sha256(text.encode("utf-8")).hexdigest()


def stl_bbox_mm(path):
    """Axis-aligned bounds of an ASCII or binary-rejected STL, in millimetres."""
    mins = [math.inf, math.inf, math.inf]
    maxs = [-math.inf, -math.inf, -math.inf]
    found = 0
    with open(path, encoding="utf-8", errors="replace") as handle:
        for line in handle:
            parts = line.split()
            if len(parts) == 4 and parts[0] == "vertex":
                point = (float(parts[1]), float(parts[2]), float(parts[3]))
                for index, value in enumerate(point):
                    mins[index] = min(mins[index], value)
                    maxs[index] = max(maxs[index], value)
                found += 1
    if found < 3:
        raise ValueError(f"{path} has no STL vertices")
    return tuple(mins), tuple(maxs)


def _fmt_mm(value):
    return f"{value:.4f}".rstrip("0").rstrip(".")


def print_center_arg(path):
    """Slic3r centres the mesh on this XY. Using the mesh centre keeps coordinates."""
    mins, maxs = stl_bbox_mm(path)
    cx = 0.5 * (mins[0] + maxs[0])
    cy = 0.5 * (mins[1] + maxs[1])
    return f"{_fmt_mm(cx)},{_fmt_mm(cy)}"


def require_slicer():
    """Return the pinned dpkg version, or raise."""
    try:
        version = subprocess.check_output(
            ["dpkg-query", "-W", "-f", "${Version}", SLICER_NAME],
            text=True,
        ).strip()
    except (OSError, subprocess.CalledProcessError) as exc:
        raise RuntimeError(f"{SLICER_NAME} is not installed") from exc
    if version != SLICER_VERSION:
        raise RuntimeError(f"{SLICER_NAME} is {version}, expected {SLICER_VERSION}")
    return version


def slice_stl(stl_path, ini_path, start_gcode, end_gcode, output_path):
    """Slice ``stl_path`` with the pinned slicer. Return (version, settings_sha, gcode)."""
    version = require_slicer()
    with open(ini_path, encoding="utf-8") as handle:
        settings = handle.read()
    if not settings.endswith("\n"):
        settings += "\n"
    center = print_center_arg(stl_path)
    command = [
        SLICER_NAME,
        "--load",
        ini_path,
        "--print-center",
        center,
        "--start-gcode",
        start_gcode,
        "--end-gcode",
        end_gcode,
        "--output",
        output_path,
        stl_path,
    ]
    # HOME is /tmp in the test container. Slic3r writes a config dir there.
    env = os.environ.copy()
    env.setdefault("HOME", "/tmp")
    completed = subprocess.run(
        command,
        check=False,
        capture_output=True,
        text=True,
        env=env,
    )
    if completed.returncode != 0 or not os.path.isfile(output_path):
        raise RuntimeError(
            f"slic3r failed ({completed.returncode}): {completed.stderr[-2000:]} {completed.stdout[-2000:]}"
        )
    with open(output_path, encoding="utf-8", errors="replace") as handle:
        gcode = handle.read()
    if "G1" not in gcode and "G0" not in gcode:
        raise RuntimeError("slic3r wrote no motion")
    stamped = settings + f"print_center = {center}\n"
    return version, sha256_text(stamped), gcode, command


def _words(line):
    found = {}
    for match in _WORD.finditer(line):
        found[match.group(1).upper()] = float(match.group(2))
    return found


def parse_gcode(text):
    """Extrusion and travel segments in slicer millimetres.

    Absolute XYZ and absolute E, which is what the pinned ini asks for.
    A move extrudes only when E increases and XYZ changes. E-only
    retractions and non-motion words are ignored.
    """
    x = y = z = 0.0
    e = 0.0
    seen_xyz = False
    segments = []
    for raw in text.splitlines():
        line = raw.split(";", 1)[0].strip()
        if not line:
            continue
        parts = line.split()
        code = parts[0].upper()
        if code in ("G90", "M82"):
            continue
        if code in ("G91", "M83"):
            raise ValueError("relative G-code is not accepted")
        if code == "G92":
            words = _words(line)
            if "X" in words:
                x = words["X"]
            if "Y" in words:
                y = words["Y"]
            if "Z" in words:
                z = words["Z"]
            if "E" in words:
                e = words["E"]
            continue
        if code not in ("G0", "G1", "G00", "G01"):
            continue
        words = _words(line)
        nx, ny, nz, ne = x, y, z, e
        if "X" in words:
            nx = words["X"]
        if "Y" in words:
            ny = words["Y"]
        if "Z" in words:
            nz = words["Z"]
        if "E" in words:
            ne = words["E"]
        moved = seen_xyz and (nx != x or ny != y or nz != z)
        extrude = moved and ne > e + 1e-9
        if moved:
            segments.append(
                {
                    "start": (x, y, z),
                    "end": (nx, ny, nz),
                    "extrude": extrude,
                    "feed_mm_min": words.get("F"),
                }
            )
        x, y, z, e = nx, ny, nz, ne
        if "X" in words or "Y" in words or "Z" in words:
            seen_xyz = True
    return segments


def extrusion_layers(segments):
    """Group extruding segments into layers keyed by end Z in millimetres."""
    layers = []
    current_z = None
    current = None
    for segment in segments:
        if not segment["extrude"]:
            continue
        z_mm = round(segment["end"][2], 4)
        if current is None or abs(z_mm - current_z) > 0.05:
            current = {"z_mm": z_mm, "segments": []}
            layers.append(current)
            current_z = z_mm
        current["segments"].append(segment)
    return layers


def to_world(point_mm):
    """Slicer millimetres to the left-nozzle world frame."""
    return (
        PART_ORIGIN_XY_M[0] + point_mm[0] * 0.001,
        PART_ORIGIN_XY_M[1] + point_mm[1] * 0.001,
        SURFACE_TOP_Z_M + point_mm[2] * 0.001,
    )


def world_layers(layers):
    """Layer polylines in world metres. Each layer is an ordered point list."""
    converted = []
    for layer in layers:
        points = []
        for segment in layer["segments"]:
            start = to_world(segment["start"])
            end = to_world(segment["end"])
            if not points:
                points.append(start)
            elif _dist(points[-1], start) > 1e-6:
                points.append(start)
            points.append(end)
        converted.append({"z_m": to_world((0.0, 0.0, layer["z_mm"]))[2], "points": points})
    return converted


def path_points(layers):
    points = []
    for layer in layers:
        points.extend(layer["points"])
    return points


def world_motions(segments):
    """Every G0/G1 in world metres, including travels."""
    motions = []
    for segment in segments:
        motions.append(
            {
                "start": to_world(segment["start"]),
                "end": to_world(segment["end"]),
                "extrude": bool(segment["extrude"]),
            }
        )
    return motions


def rejection_detail(layers):
    """``out_of_bounds`` when any commanded point leaves the shared band."""
    if not layers:
        return "no_extrusion"
    for point in path_points(layers):
        if not in_band(point):
            return "out_of_bounds"
    return None


def rejection_detail_motions(motions):
    """Band check for travels and extrusions. ``None`` when the path fits."""
    if not any(motion["extrude"] for motion in motions):
        return "no_extrusion"
    for motion in motions:
        if not in_band(motion["start"]) or not in_band(motion["end"]):
            return "out_of_bounds"
    return None


def _dist(a, b):
    return math.sqrt(sum((a[index] - b[index]) ** 2 for index in range(3)))


def _lerp(start, end, fraction):
    return tuple(start[index] + fraction * (end[index] - start[index]) for index in range(3))


def commanded_segments(layers):
    segments = []
    for layer in layers:
        points = layer["points"]
        for start, end in zip(points, points[1:]):
            if _dist(start, end) > 1e-9:
                segments.append((start, end))
    return segments


def _project_distance(point, start, end):
    length_sq = sum((end[index] - start[index]) ** 2 for index in range(3))
    if length_sq < 1e-12:
        return _dist(point, start)
    fraction = sum((point[index] - start[index]) * (end[index] - start[index]) for index in range(3)) / length_sq
    fraction = min(1.0, max(0.0, fraction))
    projected = _lerp(start, end, fraction)
    return _dist(point, projected)


def distance_to_path(point, segments):
    if not segments:
        return float("inf")
    return min(_project_distance(point, start, end) for start, end in segments)


def sample_path(segments, spacing=0.002):
    samples = []
    for start, end in segments:
        length = _dist(start, end)
        steps = max(1, int(math.ceil(length / spacing)))
        for index in range(steps + 1):
            samples.append(_lerp(start, end, index / float(steps)))
    return samples


def compare_paths(layers, measured_points):
    """Peak and RMS distance from the commanded extrusion path to the deposit.

    Empty deposits fail. The budgets are the module constants, labelled
    sim-derived by the report.
    """
    segments = commanded_segments(layers)
    samples = sample_path(segments)
    length = sum(_dist(start, end) for start, end in segments)
    if not measured_points or not samples:
        return {
            "pass": False,
            "reason": "no_deposited_path",
            "samples": len(samples),
            "deposited_points": len(measured_points),
            "peak_m": None,
            "rms_m": None,
            "commanded_length_m": length,
        }
    measured_segments = list(zip(measured_points, measured_points[1:]))
    if not measured_segments:
        measured_segments = [(measured_points[0], measured_points[0])]
    distances = [distance_to_path(point, measured_segments) for point in samples]
    peak = max(distances)
    rms = math.sqrt(sum(value * value for value in distances) / len(distances))
    ok = peak <= SIM_LOOP_PEAK_BUDGET_M and rms <= SIM_LOOP_RMS_BUDGET_M
    return {
        "pass": ok,
        "reason": None if ok else "tolerance",
        "samples": len(samples),
        "deposited_points": len(measured_points),
        "peak_m": peak,
        "rms_m": rms,
        "commanded_length_m": length,
    }


def filament_rate_m_s(tcp_speed_m_s=PRINT_SPEED_M_S):
    """Filament speed that matches the commanded bead at ``tcp_speed_m_s``."""
    width = EXTRUSION_WIDTH_MM * 0.001
    height = LAYER_HEIGHT_MM * 0.001
    radius = (FILAMENT_DIAMETER_MM * 0.001) / 2.0
    area = math.pi * radius * radius
    return tcp_speed_m_s * width * height / area


def build_unreachable_report(detail):
    """Rejection before motion. Still a simulated geometric check."""
    return {
        "check_kind": CHECK_KIND,
        "camera_inspection": False,
        "pass": False,
        "reason": "unreachable",
        "detail": detail,
        "fault": None,
        "tolerance": {
            "label": "sim-derived",
            "peak_m": SIM_LOOP_PEAK_BUDGET_M,
            "rms_m": SIM_LOOP_RMS_BUDGET_M,
            "note": (
                "The path was rejected before motion. "
                "The tolerance is the sim-derived gate used when a path does run."
            ),
        },
        "measured": None,
        "layers": 0,
        "commanded_tcp_speed_m_s": PRINT_SPEED_M_S,
        "commanded_extrusion_rate_m_s": None,
    }


def build_report(comparison, layers, fault):
    peak = comparison["peak_m"]
    rms = comparison["rms_m"]
    return {
        "check_kind": CHECK_KIND,
        "camera_inspection": False,
        "pass": bool(comparison["pass"]),
        "reason": comparison["reason"],
        "fault": fault,
        "tolerance": {
            "label": "sim-derived",
            "peak_m": SIM_LOOP_PEAK_BUDGET_M,
            "rms_m": SIM_LOOP_RMS_BUDGET_M,
            "note": (
                "Twice the measured left-nozzle error of this layered path "
                "on Gazebo Harmonic with Bullet Featherstone, rounded up to 0.1 mm. "
                "Not a camera inspection and not a hardware spec."
            ),
        },
        "measured": {
            "samples": comparison["samples"],
            "deposited_points": comparison["deposited_points"],
            "peak_m": None if peak is None else round(peak, 6),
            "rms_m": None if rms is None else round(rms, 6),
            "commanded_length_m": round(comparison["commanded_length_m"], 6),
        },
        "layers": len(layers),
        "commanded_tcp_speed_m_s": PRINT_SPEED_M_S,
        "commanded_extrusion_rate_m_s": 0.0 if fault == "dropped_extrusion_rate" else filament_rate_m_s(),
    }


def _git_sha(repo):
    try:
        output = subprocess.check_output(
            ["git", "-C", repo, "rev-parse", "HEAD"],
            text=True,
            stderr=subprocess.DEVNULL,
        ).strip()
    except (OSError, subprocess.CalledProcessError):
        return None
    if SHA_RE.match(output):
        return output
    return None


def _gitdir_sha(repo):
    pointer = os.path.join(repo, ".git")
    if not os.path.isfile(pointer):
        return None
    gitdir = None
    with open(pointer, encoding="utf-8") as handle:
        for line in handle:
            if line.startswith("gitdir:"):
                gitdir = line.split(":", 1)[1].strip()
                break
    if not gitdir:
        return None
    head_path = os.path.join(gitdir, "HEAD")
    if not os.path.isfile(head_path):
        return None
    with open(head_path, encoding="utf-8") as handle:
        head = handle.read().strip()
    if head.startswith("ref:"):
        ref = head.split(":", 1)[1].strip()
        ref_path = os.path.join(gitdir, ref)
        if not os.path.isfile(ref_path):
            return None
        with open(ref_path, encoding="utf-8") as handle:
            head = handle.read().strip()
    if SHA_RE.match(head):
        return head
    return None


def read_commit(repo):
    """Commit recorded in the manifest.

    A mounted worktree often cannot see its gitdir. Then use
    ``COOPFAB_COMMIT`` or ``artifacts/COMMIT`` when that file holds a SHA.
    """
    env = os.environ.get("COOPFAB_COMMIT", "").strip()
    if SHA_RE.match(env):
        return env
    sha = _git_sha(repo)
    if sha:
        return sha
    sha = _gitdir_sha(repo)
    if sha:
        return sha
    commit_file = os.path.join(repo, "artifacts", "COMMIT")
    if os.path.isfile(commit_file):
        with open(commit_file, encoding="utf-8") as handle:
            text = handle.read().strip()
        if SHA_RE.match(text):
            return text
    return "unavailable"


def build_manifest(
    stl_path,
    slicer_version,
    settings_sha256,
    commit,
    result,
    report_name,
    bag_dir,
    seam=None,
    executed_path=None,
    overhang=None,
):
    document = {
        "input_sha256": sha256_file(stl_path),
        "slicer": SLICER_NAME,
        "slicer_version": slicer_version,
        "slicer_settings_sha256": settings_sha256,
        "commit": commit,
        "result": result,
        "report": report_name,
        "bag": bag_dir,
    }
    if executed_path is not None:
        document["executed_path"] = executed_path
    if seam is not None:
        document["seam"] = seam
    if overhang is not None:
        document["overhang"] = overhang
    return document


def layer_box(points):
    """AABB of one layer. Height is the slicer layer, at least 1 mm.

    The nozzle link has no collision mesh. The box is the deposited
    stand-in in the planning scene. A sub-millimetre height is raised
    to 1 mm so the scene keeps a volume.
    """
    xs = [point[0] for point in points]
    ys = [point[1] for point in points]
    zs = [point[2] for point in points]
    pad = 0.001
    sx = max(max(xs) - min(xs) + 2.0 * pad, 0.001)
    sy = max(max(ys) - min(ys) + 2.0 * pad, 0.001)
    sz = max(LAYER_HEIGHT_MM * 0.001, 0.001)
    center = (
        0.5 * (min(xs) + max(xs)),
        0.5 * (min(ys) + max(ys)),
        0.5 * (min(zs) + max(zs)),
    )
    return (sx, sy, sz), center


def surface_box(layers):
    """Placeholder bed under the plate. Top face is ``SURFACE_TOP_Z_M``."""
    points = path_points(layers)
    xs = [point[0] for point in points]
    ys = [point[1] for point in points]
    pad = 0.002
    sx = max(xs) - min(xs) + 2.0 * pad
    sy = max(ys) - min(ys) + 2.0 * pad
    sz = 0.002
    center = (
        0.5 * (min(xs) + max(xs)),
        0.5 * (min(ys) + max(ys)),
        SURFACE_TOP_Z_M - 0.5 * sz,
    )
    return (sx, sy, sz), center
