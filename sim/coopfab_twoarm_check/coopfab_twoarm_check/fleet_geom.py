# SPDX-License-Identifier: Apache-2.0
"""Two-base fleet layout on the existing 5 m floor.

W's three stations stay on y = 0 and are not used here. Those stations
are 0.23 m apart, and the placeholder chassis is 0.32 x 0.26 m, so two
bases cannot print side by side on that path.

This job has two parallel nozzle paths 1.8 m apart. Each path has two
overlapping segments that use the same segment length and overlap as W.
The base print poses are centered on x = 0. The nozzle path is not:
the print seed sits about 0.20 m ahead of base_link, so centering the
nozzle would park both bases on the west side and the east robot would
lose both stations.

Graph waypoints are base poses in the map frame. There is no RMF
transform. Holds are outside the corridor mutex and outside each print
mutex. The bypass is the southern route. The aa2 waypoint connects only
to the corridor center, so a robot stopped there blocks the only route.
"""

import math

from coopfab_twoarm_check.floor_geom import (
    MOUNT_XYZ,
    PRINT_SEED,
    SPAWN_Z,
    arm_to_world,
    build_floor_job,
    dist3,
    fk_nozzle,
    world_to_arm,
    wrap_pi,
)

MAP_NAME = "L1"
FLEET_NAME = "coopfab"
PATH_NOZZLE_Y = (0.90, -0.90)
# Submitted in this order. The first pair is the station nearest each
# spawn, on different paths, so those two bids start at once and the
# prints can overlap. The other two wait in the queue. Each first task
# retreats to the other path, beside the station it did not print, and
# the executor picks the next task from that pose. Open-RMF still bids
# and still chooses the robot.
DISPATCH_STATION_IDS = ("a0", "b1", "b0", "a1")
HOLD_X = 1.60
CORRIDOR_Y = 0.0
CORRIDOR_X = 1.20
BYPASS_Y = -1.85
AA2_XY = (0.0, 1.55)
LANE_SPEED = 0.2
# Free half-width of a Nav2 lane tube. Path centers are 1.8 m apart and
# the corridor sits between them, so 0.40 m tubes do not merge.
LANE_HALF_WIDTH_M = 0.40
MAP_RESOLUTION_M = 0.05
MAP_ORIGIN = (-2.5, -2.5)
MAP_SIZE_M = 5.0

# Placeholder chassis box in base_link. Origin of the box is (-0.01, 0).
CHASSIS_CENTER_LOCAL = (-0.01, 0.0)
CHASSIS_HALF = (0.16, 0.13)


def arm_joint_names(prefix):
    """Prefixed arm joints in ARM_JOINTS order. FK uses the values, not the names."""
    from coopfab_twoarm_check.floor_geom import ARM_JOINTS

    return tuple(prefix + name.removeprefix("left_") for name in ARM_JOINTS)


def _tip_offset():
    seed = fk_nozzle(PRINT_SEED)
    return (MOUNT_XYZ[0] + seed[0], MOUNT_XYZ[1] + seed[1])


def _rect(points, pad_x, pad_y):
    xs = [point[0] for point in points]
    ys = [point[1] for point in points]
    return (min(xs) - pad_x, max(xs) + pad_x, min(ys) - pad_y, max(ys) + pad_y)


def point_in_rect(point, rect):
    return rect[0] <= point[0] <= rect[1] and rect[2] <= point[1] <= rect[3]


def chassis_center(pose):
    yaw = pose[2]
    c, s = math.cos(yaw), math.sin(yaw)
    lx, ly = CHASSIS_CENTER_LOCAL
    return (pose[0] + c * lx - s * ly, pose[1] + s * lx + c * ly)


def center_distance(pose_a, pose_b):
    a = chassis_center(pose_a)
    b = chassis_center(pose_b)
    return math.hypot(a[0] - b[0], a[1] - b[1])


def _corners(pose):
    yaw = pose[2]
    c, s = math.cos(yaw), math.sin(yaw)
    cx, cy = chassis_center(pose)
    hx, hy = CHASSIS_HALF
    out = []
    for sx in (-hx, hx):
        for sy in (-hy, hy):
            out.append((cx + c * sx - s * sy, cy + s * sx + c * sy))
    return out


def _axes(corners):
    axes = []
    for index in range(4):
        x0, y0 = corners[index]
        x1, y1 = corners[(index + 1) % 4]
        edge = (x1 - x0, y1 - y0)
        length = math.hypot(edge[0], edge[1])
        if length < 1e-9:
            continue
        axes.append((-edge[1] / length, edge[0] / length))
    return axes


def _project(corners, axis):
    dots = [point[0] * axis[0] + point[1] * axis[1] for point in corners]
    return min(dots), max(dots)


def chassis_overlap(pose_a, pose_b):
    """True when the oriented chassis boxes intersect. Geometric proxy."""
    corners_a = _corners(pose_a)
    corners_b = _corners(pose_b)
    for axis in _axes(corners_a) + _axes(corners_b):
        lo_a, hi_a = _project(corners_a, axis)
        lo_b, hi_b = _project(corners_b, axis)
        if hi_a < lo_b or hi_b < lo_a:
            return False
    return True


def _point_box_distance(point, pose):
    """Distance from a world point to the chassis rectangle. 0 when inside."""
    yaw = pose[2]
    c, s = math.cos(yaw), math.sin(yaw)
    cx, cy = chassis_center(pose)
    dx, dy = point[0] - cx, point[1] - cy
    local_x = c * dx + s * dy
    local_y = -s * dx + c * dy
    hx, hy = CHASSIS_HALF
    ox = max(abs(local_x) - hx, 0.0)
    oy = max(abs(local_y) - hy, 0.0)
    return math.hypot(ox, oy)


def build_fleet_layout():
    """Return stations, the nav graph, zones, and the fleet yaml text."""
    job = build_floor_job()
    seg = float(job["segment_m"])
    overlap = float(job["overlap_m"])
    pitch = seg - overlap
    tip_x, tip_y = _tip_offset()
    path_z = float(job["path_z_m"])
    base_x = (-pitch / 2.0, pitch / 2.0)
    nozzle_y = PATH_NOZZLE_Y
    base_y = tuple(nozzle_y[index] - tip_y for index in range(2))

    def pose_at(x, y, yaw=0.0):
        return (float(x), float(y), float(yaw))

    names = (
        ("a_west", -HOLD_X, base_y[0], {"holding": True, "charger": True, "parking": True}),
        ("a0", base_x[0], base_y[0], {"mutex": "print_a"}),
        ("a1", base_x[1], base_y[0], {"mutex": "print_a"}),
        ("a_east", HOLD_X, base_y[0], {"holding": True, "parking": True}),
        ("b_west", -HOLD_X, base_y[1], {"holding": True, "parking": True}),
        ("b0", base_x[0], base_y[1], {"mutex": "print_b"}),
        ("b1", base_x[1], base_y[1], {"mutex": "print_b"}),
        ("b_east", HOLD_X, base_y[1], {"holding": True, "charger": True, "parking": True}),
        ("corr_west", -CORRIDOR_X, CORRIDOR_Y, {"mutex": "corridor"}),
        ("corr_mid", 0.0, CORRIDOR_Y, {"mutex": "corridor"}),
        ("corr_east", CORRIDOR_X, CORRIDOR_Y, {"mutex": "corridor"}),
        ("by_west", -HOLD_X, BYPASS_Y, {}),
        ("by_east", HOLD_X, BYPASS_Y, {}),
        ("aa2", AA2_XY[0], AA2_XY[1], {"mutex": "corridor"}),
    )
    index_of = {item[0]: index for index, item in enumerate(names)}
    waypoints = []
    for name, x, y, options in names:
        waypoints.append(
            {
                "name": name,
                "x": float(x),
                "y": float(y),
                "mutex": options.get("mutex"),
                "holding": bool(options.get("holding")),
                "charger": bool(options.get("charger")),
                "parking": bool(options.get("parking")),
            }
        )

    undirected = [
        ("a_west", "a0", "print_a", False),
        ("a0", "a1", "print_a", False),
        ("a1", "a_east", "print_a", False),
        ("b_west", "b0", "print_b", False),
        ("b0", "b1", "print_b", False),
        ("b1", "b_east", "print_b", False),
        ("corr_west", "corr_mid", "corridor", False),
        ("corr_mid", "corr_east", "corridor", False),
        ("a_west", "corr_west", "corridor", False),
        ("b_west", "corr_west", "corridor", False),
        ("a_east", "corr_east", "corridor", False),
        ("b_east", "corr_east", "corridor", False),
        ("a_west", "by_west", None, True),
        ("b_west", "by_west", None, True),
        ("by_west", "by_east", None, True),
        ("by_east", "b_east", None, True),
        ("by_east", "a_east", None, True),
        ("corr_mid", "aa2", "corridor", False),
    ]
    lanes = []
    bypass_indices = []
    for begin, end, mutex, bypass in undirected:
        for src, dst in ((begin, end), (end, begin)):
            lane_index = len(lanes)
            lanes.append(
                {
                    "index": lane_index,
                    "begin": index_of[src],
                    "end": index_of[dst],
                    "begin_name": src,
                    "end_name": dst,
                    "mutex": mutex,
                    "bypass": bypass,
                    "speed_limit": LANE_SPEED,
                }
            )
            if bypass:
                bypass_indices.append(lane_index)

    stations = []
    specs = (
        # a0 and b1 retreat onto the other path. From there the next
        # queued station is the partner the other robot did not print.
        ("a0", 0, 0, "b_west"),
        ("a1", 0, 1, "a_east"),
        ("b0", 1, 0, "b_west"),
        ("b1", 1, 1, "a_east"),
    )
    for sid, path_index, along, retreat in specs:
        bx = base_x[along]
        by = base_y[path_index]
        nozzle_x = bx + tip_x
        world_start = (nozzle_x, nozzle_y[path_index], path_z)
        world_end = (nozzle_x + seg, nozzle_y[path_index], path_z)
        park = pose_at(bx, by, 0.0)
        stations.append(
            {
                "id": sid,
                "path": "A" if path_index == 0 else "B",
                "waypoint": sid,
                "retreat": retreat,
                "pose": park,
                "marker_pose": park,
                "world_start": world_start,
                "world_end": world_end,
                "length_m": seg,
            }
        )
    aa2_pose = pose_at(AA2_XY[0], AA2_XY[1], 0.0)
    aa2 = {
        "id": "aa2",
        "path": "blocked",
        "waypoint": "aa2",
        "retreat": "a_west",
        "pose": aa2_pose,
        "marker_pose": aa2_pose,
        "world_start": (AA2_XY[0] + tip_x, AA2_XY[1], path_z),
        "world_end": (AA2_XY[0] + tip_x + seg, AA2_XY[1], path_z),
        "length_m": seg,
        "unreachable_setup": True,
    }

    print_a = _rect([(base_x[0], base_y[0]), (base_x[1], base_y[0])], 0.35, 0.40)
    print_b = _rect([(base_x[0], base_y[1]), (base_x[1], base_y[1])], 0.35, 0.40)
    corridor = _rect(
        [(-CORRIDOR_X, CORRIDOR_Y), (CORRIDOR_X, CORRIDOR_Y)],
        0.25,
        0.45,
    )
    zones = {"print_a": print_a, "print_b": print_b, "corridor": corridor}

    graph_text = _graph_yaml(waypoints, lanes)
    fleet_text = _fleet_yaml()
    return {
        "map_name": MAP_NAME,
        "fleet_name": FLEET_NAME,
        "segment_m": seg,
        "overlap_m": overlap,
        "pitch_m": pitch,
        "static_reach_m": float(job["static_reach_m"]),
        "path_z_m": path_z,
        "tip_offset_m": (tip_x, tip_y),
        "base_y_m": base_y,
        "nozzle_y_m": nozzle_y,
        "waypoints": waypoints,
        "lanes": lanes,
        "bypass_lane_indices": bypass_indices,
        "stations": stations,
        "aa2": aa2,
        "zones": zones,
        # base_b faces west. The fleet is not reversible, and the first
        # leg from b_east to b1 heads west. Starting at yaw 0 spends the
        # opening of that task turning in place on the charger waypoint.
        # Station park headings stay at yaw 0.
        "spawns": {
            "base_a": pose_at(-HOLD_X, base_y[0], 0.0),
            "base_b": pose_at(HOLD_X, base_y[1], math.pi),
        },
        "chargers": {"base_a": "a_west", "base_b": "b_east"},
        "graph_yaml": graph_text,
        "fleet_yaml": fleet_text,
        "lane_half_width_m": LANE_HALF_WIDTH_M,
        "geometry_note": (
            "Placeholder chassis and mount. Two parallel paths at nozzle "
            f"y={nozzle_y[0]:.2f} and y={nozzle_y[1]:.2f}. Base print poses "
            "are centered at x = +/- pitch/2 so each end is closer to one "
            "robot. Holds at x = +/- "
            f"{HOLD_X:.2f} are outside the corridor and print mutexes. "
            f"Bypass at y={BYPASS_Y:.2f}. aa2 at {AA2_XY} connects only to "
            "corr_mid. Arm collision tags are stripped on spawn; clearance "
            "uses the nozzle and the arm mount against the other chassis."
        ),
    }


def _option_text(options):
    parts = []
    for key, value in options.items():
        if value is True:
            parts.append(f"{key}: true")
        elif value is False:
            parts.append(f"{key}: false")
        elif isinstance(value, str):
            parts.append(f"{key}: {value}")
        else:
            parts.append(f"{key}: {value}")
    return "{" + ", ".join(parts) + "}"


def _graph_yaml(waypoints, lanes):
    lines = ["building_name: coopfab", "levels:", "  L1:", "    vertices:"]
    for waypoint in waypoints:
        options = {"name": waypoint["name"]}
        if waypoint["holding"]:
            options["is_holding_point"] = True
        if waypoint["charger"]:
            options["is_charger"] = True
        if waypoint["parking"]:
            options["is_parking_spot"] = True
        if waypoint["mutex"]:
            options["mutex"] = waypoint["mutex"]
        lines.append(
            f"      - [{waypoint['x']:.6f}, {waypoint['y']:.6f}, {_option_text(options)}]"
        )
    lines.append("    lanes:")
    for lane in lanes:
        options = {"speed_limit": lane["speed_limit"]}
        if lane["mutex"]:
            options["mutex"] = lane["mutex"]
        lines.append(
            f"      - [{lane['begin']}, {lane['end']}, {_option_text(options)}]"
        )
    lines.append("lifts: {}")
    lines.append("doors: {}")
    lines.append("")
    return "\n".join(lines)


def _fleet_yaml():
    # reassign_task_interval is large so a long print is not stolen by the
    # adapter's periodic reassignment. Dropout reassignment is explicit.
    return """rmf_fleet:
  name: coopfab
  limits:
    linear: [0.22, 0.5]
    angular: [0.6, 1.0]
  profile:
    footprint: 0.30
    vicinity: 0.50
  reversible: false
  battery_system:
    voltage: 12.0
    capacity: 24.0
    charging_current: 5.0
  mechanical_system:
    mass: 12.0
    moment_of_inertia: 0.2
    friction_coefficient: 0.22
  ambient_system:
    power: 20.0
  tool_system:
    power: 0.0
  recharge_threshold: 0.01
  recharge_soc: 1.0
  publish_fleet_state: 2.0
  account_for_battery_drain: false
  task_capabilities:
    loop: false
    delivery: false
  actions: ["coopfab_print"]
  finishing_request: nothing
  responsive_wait: false
  reassign_task_interval: 86400
  robots:
    base_a:
      charger: a_west
    base_b:
      charger: b_east
"""


def aa1_closed_lane_indices(layout):
    """Print-path and bypass lanes closed so AA1 must use the corridor.

    The goals are the outside holds past the corridor. Leaving a robot
    parked on corr_east blocks the other robot's entry.
    """
    return [
        int(lane["index"])
        for lane in layout["lanes"]
        if lane["bypass"] or lane["mutex"] in ("print_a", "print_b")
    ]


def reachable(layout, start_name, closed=()):
    """Waypoint names reachable by directed lanes from start_name."""
    by_name = {item["name"]: index for index, item in enumerate(layout["waypoints"])}
    adjacent = {index: [] for index in range(len(layout["waypoints"]))}
    closed_indices = {int(index) for index in closed}
    for lane in layout["lanes"]:
        if int(lane["index"]) in closed_indices:
            continue
        adjacent[lane["begin"]].append(lane["end"])
    seen = set()
    stack = [by_name[start_name]]
    while stack:
        current = stack.pop()
        if current in seen:
            continue
        seen.add(current)
        stack.extend(adjacent[current])
    names = {layout["waypoints"][index]["name"] for index in seen}
    return names


def _file_row_y(row, height, origin_y, resolution):
    """World y of one PGM row. File row 0 is the highest y.

    nav2 map_server reads the image with row 0 at the top and places the
    yaml origin at the lower-left. Storing row 0 at origin_y mirrors the
    costmap through the map center.
    """
    return origin_y + (height - row - 0.5) * resolution


def write_lane_map(path_yaml, path_pgm, layout):
    """Occupancy image whose free space is a tube around each graph lane.

    Nav2 does not see the other base. The tube is what keeps a leg on the
    waypoint RMF granted. The existing floor_map.pgm is not modified.
    """
    resolution = MAP_RESOLUTION_M
    width = int(round(MAP_SIZE_M / resolution))
    height = width
    origin_x, origin_y = MAP_ORIGIN
    half = float(layout["lane_half_width_m"])
    segments = []
    by_index = layout["waypoints"]
    for lane in layout["lanes"]:
        if lane["begin"] > lane["end"]:
            continue
        a = by_index[lane["begin"]]
        b = by_index[lane["end"]]
        segments.append(((a["x"], a["y"]), (b["x"], b["y"])))
    pixels = bytearray([0] * (width * height))
    for row in range(height):
        y = _file_row_y(row, height, origin_y, resolution)
        for col in range(width):
            x = origin_x + (col + 0.5) * resolution
            free = False
            for (x0, y0), (x1, y1) in segments:
                if _segment_distance(x, y, x0, y0, x1, y1) <= half:
                    free = True
                    break
            if free:
                pixels[row * width + col] = 254
    with open(path_pgm, "wb") as handle:
        handle.write(f"P5\n{width} {height}\n255\n".encode("ascii"))
        handle.write(pixels)
    image_name = path_pgm.rsplit("/", 1)[-1]
    text = (
        f"image: {image_name}\n"
        "mode: trinary\n"
        f"resolution: {resolution:.2f}\n"
        f"origin: [{origin_x:.1f}, {origin_y:.1f}, 0.0]\n"
        "negate: 0\n"
        "occupied_thresh: 0.65\n"
        "free_thresh: 0.25\n"
    )
    with open(path_yaml, "w", encoding="utf-8") as handle:
        handle.write(text)
    return path_yaml


def _segment_distance(x, y, x0, y0, x1, y1):
    dx, dy = x1 - x0, y1 - y0
    length_sq = dx * dx + dy * dy
    if length_sq < 1e-12:
        return math.hypot(x - x0, y - y0)
    fraction = ((x - x0) * dx + (y - y0) * dy) / length_sq
    fraction = min(1.0, max(0.0, fraction))
    return math.hypot(x - (x0 + fraction * dx), y - (y0 + fraction * dy))


def write_leg_map(path_yaml, path_pgm, start_xy, end_xy, half_m=LANE_HALF_WIDTH_M):
    """Free only the tube from start_xy to end_xy.

    Nav2 is given the next granted waypoint, and this map is the only
    free space for that leg. The full-lane map is the bring-up default.
    floor_map.pgm is not modified.
    """
    resolution = MAP_RESOLUTION_M
    width = int(round(MAP_SIZE_M / resolution))
    height = width
    origin_x, origin_y = MAP_ORIGIN
    half = float(half_m)
    x0, y0 = float(start_xy[0]), float(start_xy[1])
    x1, y1 = float(end_xy[0]), float(end_xy[1])
    pixels = bytearray([0] * (width * height))
    for row in range(height):
        y = _file_row_y(row, height, origin_y, resolution)
        for col in range(width):
            x = origin_x + (col + 0.5) * resolution
            along = _segment_distance(x, y, x0, y0, x1, y1)
            near_end = min(math.hypot(x - x0, y - y0), math.hypot(x - x1, y - y1))
            if along <= half or near_end <= half:
                pixels[row * width + col] = 254
    with open(path_pgm, "wb") as handle:
        handle.write(f"P5\n{width} {height}\n255\n".encode("ascii"))
        handle.write(pixels)
    image_name = path_pgm.rsplit("/", 1)[-1]
    text = (
        f"image: {image_name}\n"
        "mode: trinary\n"
        f"resolution: {resolution:.2f}\n"
        f"origin: [{origin_x:.1f}, {origin_y:.1f}, 0.0]\n"
        "negate: 0\n"
        "occupied_thresh: 0.65\n"
        "free_thresh: 0.25\n"
    )
    with open(path_yaml, "w", encoding="utf-8") as handle:
        handle.write(text)
    return path_yaml


# Nav2 may stop up to its 0.02 m goal tolerance past the waypoint. The arm
# reaches this segment only from the west side of the park pose (about
# -0.022 m to 0 m at yaw 0). The gate creeps to 0.010 m west of the park
# pose before the arm moves. The window below is the kinematic region
# where peak stays under 2 mm and coverage stays at or above 0.99.
PRINT_ALIGN_BACK_M = 0.010
PRINT_ALIGN_X_M = 0.003
PRINT_ALIGN_Y_M = 0.002
PRINT_ALIGN_YAW_RAD = 0.01


def print_align_pose(station):
    """Pose the base holds while the arm prints. West of the RMF waypoint."""
    x, y, yaw = station["pose"]
    return (float(x) - PRINT_ALIGN_BACK_M, float(y), float(yaw))


def pose_in_print_window(pose, station):
    """True when a base pose is inside the kinematic print window."""
    target = print_align_pose(station)
    return pose_near_align(pose, target)


def pose_near_align(pose, target):
    dx = float(pose[0]) - float(target[0])
    dy = float(pose[1]) - float(target[1])
    dyaw = wrap_pi(float(pose[2]) - float(target[2]))
    return (
        abs(dx) <= PRINT_ALIGN_X_M
        and abs(dy) <= PRINT_ALIGN_Y_M
        and abs(dyaw) <= PRINT_ALIGN_YAW_RAD
    )


def align_twist(pose, target):
    """Body-frame (forward m/s, yaw rad/s) for a diff-drive creep.

    The base cannot strafe. Outside the print box it drives toward the
    target and reverses when that turn is the shorter one. Inside the box
    it only yaws onto the print heading. Demanding the print heading
    first leaves a lateral miss stuck, because fixing it requires a yaw
    the first rule immediately cancels.
    """
    x, y, yaw = float(pose[0]), float(pose[1]), float(pose[2])
    tx, ty, tyaw = float(target[0]), float(target[1]), float(target[2])
    dx = tx - x
    dy = ty - y
    # Stop translation inside the inner half of the box so the hold is
    # not balanced on the 2 mm edge.
    if abs(dx) <= 0.5 * PRINT_ALIGN_X_M and abs(dy) <= 0.5 * PRINT_ALIGN_Y_M:
        dyaw = wrap_pi(tyaw - yaw)
        if abs(dyaw) <= PRINT_ALIGN_YAW_RAD:
            return 0.0, 0.0
        return 0.0, max(-0.25, min(0.25, 1.5 * dyaw))
    heading = math.atan2(dy, dx)
    err = wrap_pi(heading - yaw)
    direction = 1.0
    if abs(err) > math.pi / 2.0:
        err = wrap_pi(err - math.copysign(math.pi, err))
        direction = -1.0
    if abs(err) > 0.35:
        return 0.0, max(-0.25, min(0.25, 1.2 * err))
    dist = math.hypot(dx, dy)
    speed = direction * min(0.03, max(0.008, 0.7 * dist))
    return speed, max(-0.20, min(0.20, 1.2 * err))


def seed_reaches_station(station):
    """True when the print seed on the park pose sits on the segment start."""
    tip = fk_nozzle(PRINT_SEED)
    world = arm_to_world(station["pose"], tip, base_z=SPAWN_Z)
    back = world_to_arm(station["pose"], station["world_start"], base_z=SPAWN_Z)
    return dist3(world, station["world_start"]) < 1e-6 and dist3(back, tip) < 1e-6
