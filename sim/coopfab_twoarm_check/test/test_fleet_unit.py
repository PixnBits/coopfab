# SPDX-License-Identifier: Apache-2.0
"""Check AC and the fleet layout. No rclpy and no Gazebo.

The clock is a pair of numbers. A missing RMF process or a missing
map->odom fails readiness inside the injected window and does not send
a goal. Mid-print dropout is unit-level only; the Gazebo fault is AB.
"""

import math
import tempfile
import unittest
from pathlib import Path

from coopfab_twoarm_check.fleet_budget import (
    AA2_FAIL_S,
    BASE_SEPARATION_M,
    HEARTBEAT_DETECT_S,
    HEARTBEAT_LOSS_S,
)
from coopfab_twoarm_check.fleet_geom import (
    HOLD_X,
    MAP_ORIGIN,
    MAP_RESOLUTION_M,
    MAP_SIZE_M,
    DISPATCH_STATION_IDS,
    aa1_closed_lane_indices,
    align_twist,
    build_fleet_layout,
    center_distance,
    chassis_overlap,
    point_in_rect,
    pose_in_print_window,
    pose_near_align,
    print_align_pose,
    reachable,
    seed_reaches_station,
    write_lane_map,
    write_leg_map,
)
from coopfab_twoarm_check.fleet_tasks import (
    cancel_task,
    direct_goto,
    dispatch_station,
    station_id_from_action,
)
from coopfab_twoarm_check.fleet_logic import (
    Ledger,
    aa2_deadline,
    accept_fleet_command,
    detection_within_bound,
    heartbeat_lost,
    STATE_ACTIVE,
    STATE_INACTIVE,
    STATE_UNCONFIGURED,
    TRANSITION_ACTIVATE,
    TRANSITION_CONFIGURE,
    bringup_order,
    lifecycle_poll_stale,
    lifecycle_transition_reason,
    transition_decision,
    localization_decision,
    mid_print_dropout,
    missing_fleet_readiness,
    navigation_failure_counts,
    nav_result_policy,
    dropout_task_ids,
    obstacle_closure,
    print_job_settled,
    printing_motion_decision,
    reassignment_received,
    retreat_for_block,
    task_ids_to_cancel,
    send_nav_if_ready,
)
from coopfab_twoarm_check.floor_geom import (
    PRINT_SEED,
    SPAWN_Z,
    X_BIAS_M,
    arm_to_world,
    build_floor_job,
    coverage_fraction,
    dist3,
    fk_nozzle,
    localization_ok,
    marker_reading,
    planar_error,
    sample_segment,
    tracking_error,
    walk_line,
    world_to_arm,
    wrap_pi,
)
from coopfab_twoarm_check.floor_ready import NAV_LIFECYCLE_NODES


def _base(name, **overrides):
    item = {
        "name": name,
        "map_odom": True,
        "odom_base": True,
        "active": set(NAV_LIFECYCLE_NODES),
        "localization": True,
        "heartbeat": True,
        "registered": True,
    }
    item.update(overrides)
    return item


def _rmf(**overrides):
    item = {
        "rmf_traffic_schedule": True,
        "rmf_task_dispatcher": True,
        "mutex_group_supervisor": True,
        "fleet_adapter": True,
    }
    item.update(overrides)
    return item


class TestFleetLayout(unittest.TestCase):
    def test_w_job_unchanged(self):
        before = build_floor_job()
        layout = build_fleet_layout()
        after = build_floor_job()
        self.assertEqual(len(before["stations"]), 3)
        self.assertEqual(len(after["stations"]), 3)
        for left, right in zip(before["stations"], after["stations"]):
            self.assertEqual(left["pose"], right["pose"])
            self.assertEqual(left["world_start"], right["world_start"])
        self.assertEqual(layout["segment_m"], before["segment_m"])
        self.assertEqual(layout["overlap_m"], before["overlap_m"])

    def test_four_stations_two_seams(self):
        layout = build_fleet_layout()
        stations = layout["stations"]
        self.assertEqual([item["id"] for item in stations], ["a0", "a1", "b0", "b1"])
        self.assertEqual({item["path"] for item in stations}, {"A", "B"})
        self.assertAlmostEqual(abs(layout["nozzle_y_m"][0] - layout["nozzle_y_m"][1]), 1.8)
        for station in stations:
            self.assertTrue(seed_reaches_station(station), station["id"])
        a0, a1 = stations[0], stations[1]
        overlap = min(a0["world_end"][0], a1["world_end"][0]) - max(
            a0["world_start"][0], a1["world_start"][0]
        )
        self.assertAlmostEqual(overlap, layout["overlap_m"], places=6)
        self.assertLess(stations[0]["pose"][0], 0.0)
        self.assertGreater(stations[1]["pose"][0], 0.0)

    def test_print_window_is_west_of_the_park_pose(self):
        layout = build_fleet_layout()
        for station in layout["stations"]:
            target = print_align_pose(station)
            self.assertAlmostEqual(station["pose"][0] - target[0], 0.010, places=6)
            self.assertTrue(pose_in_print_window(target, station))
            self.assertFalse(pose_in_print_window((station["pose"][0] + 0.018, station["pose"][1], 0.0), station))
            for dx in (-0.003, 0.0, 0.003):
                for dy in (-0.002, 0.002):
                    for dyaw in (-0.01, 0.01):
                        pose = (target[0] + dx, target[1] + dy, target[2] + dyaw)
                        self.assertTrue(self._arm_can_print(station, pose), (station["id"], pose))

    def _arm_can_print(self, station, pose):
        arm_start = world_to_arm(pose, station["world_start"], base_z=SPAWN_Z)
        arm_end = world_to_arm(pose, station["world_end"], base_z=SPAWN_Z)
        samples, achieved = walk_line(PRINT_SEED, arm_start, arm_end)
        if dist3(arm_start, achieved) < 0.9 * station["length_m"]:
            return False
        deposits = [arm_to_world(pose, fk_nozzle(joints), base_z=SPAWN_Z) for joints in samples]
        track = tracking_error(sample_segment(station["world_start"], station["world_end"]), deposits)
        coverage, _count = coverage_fraction([(station["world_start"], station["world_end"])], deposits)
        return bool(track["pass"]) and coverage >= 0.99

    def test_graph_mutex_and_bypass(self):
        layout = build_fleet_layout()
        by_name = {item["name"]: item for item in layout["waypoints"]}
        for name in ("a0", "a1"):
            self.assertEqual(by_name[name]["mutex"], "print_a")
        for name in ("b0", "b1"):
            self.assertEqual(by_name[name]["mutex"], "print_b")
        for name in ("corr_west", "corr_mid", "corr_east", "aa2"):
            self.assertEqual(by_name[name]["mutex"], "corridor")
        for name in ("a_west", "a_east", "b_west", "b_east"):
            self.assertIsNone(by_name[name]["mutex"])
            self.assertFalse(point_in_rect((by_name[name]["x"], by_name[name]["y"]), layout["zones"]["corridor"]))
        self.assertTrue(layout["bypass_lane_indices"])
        aa2_lanes = [
            lane
            for lane in layout["lanes"]
            if lane["begin_name"] == "aa2" or lane["end_name"] == "aa2"
        ]
        ends = {(lane["begin_name"], lane["end_name"]) for lane in aa2_lanes}
        self.assertEqual(ends, {("corr_mid", "aa2"), ("aa2", "corr_mid")})
        for start in ("a_west", "b_east"):
            reached = reachable(layout, start)
            for station in ("a0", "a1", "b0", "b1", "aa2"):
                self.assertIn(station, reached)
        self.assertGreater(by_name["a_west"]["x"], -2.2)
        self.assertLess(by_name["a_east"]["x"], 2.2)
        self.assertAlmostEqual(by_name["a_west"]["x"], -HOLD_X)
        self.assertNotIn("print_a", layout["graph_yaml"].split("a_west")[1][:80])

    def test_dispatch_order_splits_each_path(self):
        order = DISPATCH_STATION_IDS
        self.assertEqual(order, ("a0", "b1", "b0", "a1"))
        path = {"a0": "A", "a1": "A", "b0": "B", "b1": "B"}
        self.assertNotEqual(path[order[0]], path[order[1]])
        for left, right in (("a0", "a1"), ("b0", "b1")):
            self.assertNotEqual(order.index(left) % 2, order.index(right) % 2)
        layout = build_fleet_layout()
        by_id = {item["id"]: item for item in layout["stations"]}
        self.assertEqual(by_id["a0"]["retreat"], "b_west")
        self.assertEqual(by_id["b1"]["retreat"], "a_east")
        self.assertAlmostEqual(layout["spawns"]["base_a"][2], 0.0)
        self.assertAlmostEqual(abs(layout["spawns"]["base_b"][2]), math.pi)

    def test_aa1_goals_leave_the_corridor(self):
        layout = build_fleet_layout()
        closed = aa1_closed_lane_indices(layout)
        self.assertTrue(closed)
        corridor = {"corr_west", "corr_mid", "corr_east", "aa2"}
        for start, goal in (("a_west", "a_east"), ("b_east", "b_west")):
            self.assertNotIn(goal, corridor)
            self.assertIn(goal, reachable(layout, start, closed))
            also_closed = closed + [
                lane["index"] for lane in layout["lanes"] if lane["mutex"] == "corridor"
            ]
            self.assertNotIn(goal, reachable(layout, start, also_closed))

    def test_align_creep_reaches_the_window_from_a_sideways_stop(self):
        layout = build_fleet_layout()
        by_id = {item["id"]: item for item in layout["stations"]}
        # b1 in dev 10 stopped 16 mm east and 5 mm north of the align pose.
        starts = {
            "b1": (0.131, -0.8877, 0.0852),
            "a1": (0.1323, 0.9065, 0.0732),
            "a0": (-0.1348, 0.9061, 0.0382),
            "b0": (-0.1336, -0.894, 0.0423),
        }
        for station in layout["stations"]:
            target = print_align_pose(station)
            pose = starts[station["id"]]
            arrived = self._roll_align(pose, target)
            self.assertTrue(pose_near_align(arrived, target), (station["id"], arrived, target))
            spun = (target[0] + 0.018, target[1] + 0.006, math.pi)
            arrived = self._roll_align(spun, target)
            self.assertTrue(pose_near_align(arrived, target), (station["id"], "spun", arrived))
            self.assertEqual(align_twist(target, target), (0.0, 0.0))
            self.assertTrue(pose_in_print_window(target, by_id[station["id"]]))

    def _roll_align(self, pose, target, dt=0.05, limit=20.0):
        steps = int(limit / dt)
        for _ in range(steps):
            if pose_near_align(pose, target):
                return pose
            forward, yaw_rate = align_twist(pose, target)
            x, y, yaw = pose
            pose = (
                x + forward * math.cos(yaw) * dt,
                y + forward * math.sin(yaw) * dt,
                wrap_pi(yaw + yaw_rate * dt),
            )
        return pose

    def test_separation_geometry(self):
        near = center_distance((0.0, 0.0, 0.0), (0.50, 0.0, 0.0))
        far = center_distance((0.0, 0.0, 0.0), (0.70, 0.0, 0.0))
        self.assertLess(near, BASE_SEPARATION_M)
        self.assertGreater(far, BASE_SEPARATION_M)
        self.assertFalse(chassis_overlap((0.0, 0.0, 0.0), (0.70, 0.0, 0.0)))
        self.assertTrue(chassis_overlap((0.0, 0.0, 0.0), (0.20, 0.0, 0.0)))


class TestFleetReadiness(unittest.TestCase):
    def test_ready_sends_nothing_until_caller_allows(self):
        error, timed_out = missing_fleet_readiness(
            [_base("base_a"), _base("base_b")],
            _rmf(),
            now_s=10.0,
            started_s=0.0,
        )
        self.assertIsNone(error)
        self.assertFalse(timed_out)
        sends, sent = send_nav_if_ready(error, 0)
        self.assertEqual(sends, 1)
        self.assertTrue(sent)

    def test_missing_map_odom_names_the_base(self):
        error, timed_out = missing_fleet_readiness(
            [_base("base_a", map_odom=False), _base("base_b")],
            _rmf(),
            now_s=31.0,
            started_s=0.0,
            timeout_s=30.0,
        )
        self.assertIsNotNone(error)
        self.assertIn("base_a: map->odom", error)
        self.assertTrue(timed_out)
        sends, sent = send_nav_if_ready(error, 0)
        self.assertEqual(sends, 0)
        self.assertFalse(sent)

    def test_missing_rmf_process(self):
        error, timed_out = missing_fleet_readiness(
            [_base("base_a"), _base("base_b")],
            _rmf(rmf_task_dispatcher=False),
            now_s=5.0,
            started_s=0.0,
            timeout_s=30.0,
        )
        self.assertIn("rmf: rmf_task_dispatcher", error)
        self.assertFalse(timed_out)
        sends, sent = send_nav_if_ready(error, 0)
        self.assertEqual((sends, sent), (0, False))

    def test_dropped_lifecycle_reply_is_polled_again(self):
        self.assertFalse(lifecycle_poll_stale(None, 2.0))
        self.assertFalse(lifecycle_poll_stale(0.0, 1.9))
        self.assertTrue(lifecycle_poll_stale(0.0, 2.0))

    def test_discarded_change_state_uses_the_node_state(self):
        # accept-fix-1: planner_server finished configure and the RMW
        # discarded the change_state reply. The manager waited forever.
        # The state is the result. The transition is not sent again.
        self.assertEqual(
            transition_decision(STATE_INACTIVE, STATE_INACTIVE, None, False),
            "done",
        )
        self.assertEqual(
            transition_decision(STATE_UNCONFIGURED, STATE_INACTIVE, None, False),
            "wait",
        )
        self.assertEqual(
            transition_decision(STATE_UNCONFIGURED, STATE_INACTIVE, False, False),
            "lifecycle_transition",
        )
        self.assertEqual(
            transition_decision(STATE_UNCONFIGURED, STATE_INACTIVE, None, True),
            "lifecycle_transition",
        )
        self.assertEqual(
            transition_decision(STATE_ACTIVE, STATE_ACTIVE, None, True),
            "done",
        )
        steps = bringup_order(["map_server", "planner_server", "bt_navigator"])
        self.assertEqual(
            [step[1] for step in steps],
            [TRANSITION_CONFIGURE] * 3 + [TRANSITION_ACTIVATE] * 3,
        )
        self.assertIn(
            "lifecycle_transition: planner_server configure",
            lifecycle_transition_reason("planner_server", TRANSITION_CONFIGURE, STATE_UNCONFIGURED),
        )
        self.assertIn(
            "last unknown",
            lifecycle_transition_reason("bt_navigator", TRANSITION_ACTIVATE, None),
        )

    def test_repeated_command_does_not_start_twice(self):
        queued = []
        self.assertTrue(accept_fleet_command("idle", queued, "Z"))
        queued.append("Z")
        self.assertFalse(accept_fleet_command("idle", queued, "Z"))
        self.assertFalse(accept_fleet_command("z", [], "Z"))
        self.assertTrue(accept_fleet_command("z", [], "AA"))
        self.assertTrue(accept_fleet_command("idle", ["Z"], "AA"))


class TestFleetFaults(unittest.TestCase):
    def test_nav_reject_is_not_resent(self):
        sends, sent = send_nav_if_ready(None, 0)
        self.assertTrue(sent)
        for status in ("rejected", "aborted", "timeout"):
            policy = nav_result_policy(status, sends)
            self.assertFalse(policy["ok"])
            self.assertFalse(policy["resend"])
            self.assertEqual(policy["reason"], "navigation")
            self.assertEqual(policy["sends"], 1)
        again, sent_again = send_nav_if_ready("navigation", sends)
        self.assertEqual(again, sends)
        self.assertFalse(sent_again)

    def test_abort_does_not_fail_the_next_check(self):
        self.assertTrue(navigation_failure_counts("Z", "Z"))
        self.assertFalse(navigation_failure_counts("Z", "AA"))
        self.assertFalse(navigation_failure_counts("Z", None))
        self.assertFalse(print_job_settled([]))
        self.assertFalse(print_job_settled([("navigating", True, "", False)]))
        self.assertFalse(print_job_settled([("idle", True, "compose.dispatch-0", False)]))
        self.assertFalse(print_job_settled([("idle", False, "", False)]))
        self.assertTrue(
            print_job_settled(
                [("idle", True, "", False), ("idle", True, None, False)]
            )
        )
        pending = [
            {"mode": "z", "request_id": "old", "task_id": "compose.dispatch-0"},
            {"mode": "aa", "request_id": "coopfab-aa2_setup-1", "task_id": None},
            {"mode": "aa", "request_id": "coopfab-dispatch-2", "task_id": "compose.dispatch-6"},
        ]
        ids = task_ids_to_cancel(pending, ["compose.dispatch-6", ""], mode="aa")
        self.assertIn("coopfab-aa2_setup-1", ids)
        self.assertIn("compose.dispatch-6", ids)
        self.assertNotIn("compose.dispatch-0", ids)
        # The stored id is the last print. The live id holds the mutex.
        self.assertEqual(
            dropout_task_ids("compose.dispatch-7", "compose.dispatch-9"),
            ["compose.dispatch-9", "compose.dispatch-7"],
        )
        self.assertEqual(dropout_task_ids("", "compose.dispatch-9"), ["compose.dispatch-9"])
        self.assertEqual(dropout_task_ids("compose.dispatch-9", "compose.dispatch-9"), ["compose.dispatch-9"])
        self.assertFalse(reassignment_received("navigating", "a1", {"b0"}, None))
        self.assertFalse(reassignment_received("idle", "b0", {"b0"}, None))
        self.assertTrue(reassignment_received("navigating", "b0", {"b0"}, None))
        self.assertTrue(reassignment_received(None, None, (), "reassign"))

    def test_retreat_hold_is_blocked_when_the_dropped_base_sits_on_it(self):
        layout = build_fleet_layout()
        by_name = {item["name"]: item for item in layout["waypoints"]}
        by_id = {item["id"]: item for item in layout["stations"]}
        # Worst case: the chassis is on a1's retreat hold. The direct lane,
        # the corridor entry, and the bypass into that hold all overlap.
        pose = (by_name["a_east"]["x"], by_name["a_east"]["y"], 0.0)
        closure = obstacle_closure(layout, pose)
        self.assertIn("a_east", closure["waypoints"])
        self.assertIn("a1-a_east", closure["lane_names"])
        self.assertIn("a_east-by_east", closure["lane_names"])
        self.assertIn("a_east-corr_east", closure["lane_names"])
        chosen = retreat_for_block(layout, by_id["a1"], closure)
        self.assertNotEqual(chosen, "a_east")
        self.assertNotIn(chosen, closure["waypoints"])
        self.assertIn(chosen, reachable(layout, "a1", closure["lanes"]))
        self.assertNotIn("a_east", reachable(layout, "a1", closure["lanes"]))
        # The same hold is b1's retreat. It moves as well.
        self.assertNotEqual(retreat_for_block(layout, by_id["b1"], closure), "a_east")
        # A stop on the other path does not take a1's retreat away.
        other = (by_name["b_west"]["x"], by_name["b_west"]["y"], 0.0)
        other_closure = obstacle_closure(layout, other)
        self.assertIn("b_west", other_closure["waypoints"])
        self.assertNotIn("a_east", other_closure["waypoints"])
        self.assertEqual(retreat_for_block(layout, by_id["a1"], other_closure), "a_east")
        # Mid-lane on a1–a_east closes that lane and leaves the hold reachable
        # by the bypass. The retreat name stays a_east.
        midpoint = (
            (by_name["a1"]["x"] + by_name["a_east"]["x"]) / 2.0,
            by_name["a1"]["y"],
            0.0,
        )
        mid = obstacle_closure(layout, midpoint)
        self.assertIn("a1-a_east", mid["lane_names"])
        self.assertNotIn("a_east", mid["waypoints"])
        self.assertNotIn("a_east-by_east", mid["lane_names"])
        self.assertEqual(retreat_for_block(layout, by_id["a1"], mid), "a_east")
        self.assertIn("a_east", reachable(layout, "a1", mid["lanes"]))

    def test_mid_print_dropout_is_not_complete(self):
        result = mid_print_dropout("printing")
        self.assertFalse(result["extruding"])
        self.assertEqual(result["arm"], "cancel")
        self.assertFalse(result["completed"])
        self.assertEqual(result["status"], "printing")

    def test_both_bases_drop(self):
        ledger = Ledger(["a0", "a1", "b0", "b1"])
        self.assertTrue(ledger.assign("a0", "base_a", "task-a"))
        self.assertTrue(ledger.mark_printing("a0", "base_a", 1))
        self.assertTrue(ledger.assign("b1", "base_b", "task-b"))
        ledger.drop_owner("base_a")
        ledger.drop_owner("base_b")
        self.assertFalse(ledger.fail_job("no_healthy_base"))
        self.assertEqual(ledger.job_reason, "no_healthy_base")
        self.assertEqual(ledger.active_owner, {})
        self.assertNotEqual(ledger.stations["a0"]["status"], "completed")
        self.assertIsNone(ledger.stations["a0"]["owner"])

    def test_stale_and_duplicate_rejected(self):
        ledger = Ledger(["a0", "a1"])
        self.assertTrue(ledger.assign("a0", "base_a", "old-task"))
        generation = ledger.stations["a0"]["generation"]
        self.assertTrue(ledger.reassign("a0", "base_b", "new-task", "cancel_task_request+dispatch_task_request"))
        self.assertFalse(ledger.stale_command("a0", "base_a", generation))
        snapshot = dict(ledger.stations["a0"])
        self.assertFalse(ledger.stale_completion("a0", "base_a", generation))
        self.assertEqual(ledger.stations["a0"]["status"], snapshot["status"])
        self.assertEqual(ledger.stations["a0"]["owner"], "base_b")
        self.assertEqual(ledger.stations["a0"]["task_id"], "new-task")
        self.assertFalse(ledger.reassign("a0", "base_a", "third", "again"))
        self.assertEqual(ledger.stations["a0"]["reassignments"], 1)
        self.assertTrue(ledger.mark_completed("a0", "base_b", ledger.stations["a0"]["generation"]))
        self.assertFalse(ledger.assign("a0", "base_b", "reprint"))
        self.assertEqual(ledger.stations["a0"]["status"], "completed")

    def test_localization_bias_refuses_before_motion(self):
        true_pose = (0.0, 0.0, 0.0)
        reading = marker_reading(true_pose, true_pose, X_BIAS_M)
        xy, yaw = planar_error(reading, true_pose)
        self.assertFalse(localization_ok(xy, yaw))
        decision = localization_decision(xy, yaw)
        self.assertFalse(decision["print"])
        self.assertFalse(decision["arm_motion"])
        self.assertEqual(decision["arm_goals"], 0)
        self.assertEqual(decision["reason"], "localization")
        tip = fk_nozzle(PRINT_SEED)
        self.assertEqual(len(tip), 3)

    def test_base_motion_stops_the_arm(self):
        decision = printing_motion_decision("printing", "base_motion")
        self.assertEqual(decision["arm"], "stop")
        self.assertFalse(decision["extruding"])
        self.assertFalse(decision["station_complete"])
        self.assertTrue(decision["dropout"])
        self.assertEqual(decision["reason"], "base_motion_while_printing")

    def test_heartbeat_bound(self):
        self.assertFalse(heartbeat_lost(10.0, 10.0 + HEARTBEAT_LOSS_S - 0.01))
        self.assertTrue(heartbeat_lost(10.0, 10.0 + HEARTBEAT_LOSS_S))
        self.assertTrue(detection_within_bound(10.0, 10.0 + HEARTBEAT_DETECT_S))
        self.assertFalse(detection_within_bound(10.0, 10.0 + HEARTBEAT_DETECT_S + 0.1))
        self.assertFalse(aa2_deadline(0.0, AA2_FAIL_S))
        self.assertTrue(aa2_deadline(0.0, AA2_FAIL_S + 0.1))


class TestFleetTasks(unittest.TestCase):
    def test_dispatch_is_compose_and_direct_names_the_robot(self):
        layout = build_fleet_layout()
        station = layout["stations"][0]
        request = dispatch_station(station, layout["fleet_name"])
        self.assertEqual(request["type"], "dispatch_task_request")
        self.assertEqual(request["request"]["category"], "compose")
        phases = request["request"]["description"]["phases"]
        self.assertEqual(
            [phase["activity"]["category"] for phase in phases],
            ["go_to_place", "perform_action", "go_to_place"],
        )
        action = phases[1]["activity"]["description"]
        self.assertEqual(action["category"], "coopfab_print")
        self.assertEqual(action["description"]["station_id"], station["id"])
        self.assertGreater(action["unix_millis_action_duration_estimate"], 20000)
        direct = direct_goto("base_a", "coopfab", "corr_east", 0.0, "aa1_conflict")
        self.assertEqual(direct["type"], "robot_task_request")
        self.assertEqual(direct["robot"], "base_a")
        self.assertEqual(direct["request"]["description"]["category"], "aa1_conflict")
        self.assertEqual(cancel_task("task-1")["task_id"], "task-1")
        self.assertEqual(station_id_from_action(action), station["id"])
        self.assertEqual(station_id_from_action(action["description"]), station["id"])


def _read_pgm(path):
    data = Path(path).read_bytes()
    header, pixels = data.split(b"\n", 1)
    assert header == b"P5"
    size, pixels = pixels.split(b"\n", 1)
    width, height = (int(part) for part in size.split())
    depth, pixels = pixels.split(b"\n", 1)
    assert depth == b"255"
    assert len(pixels) == width * height
    return width, height, pixels


def _nav2_cell(pixels, x, y, width, height):
    """Index a PGM the way nav2 map_server does: row 0 is the highest y."""
    origin_x, origin_y = MAP_ORIGIN
    resolution = MAP_RESOLUTION_M
    col = int((x - origin_x) / resolution)
    row_from_bottom = int((y - origin_y) / resolution)
    row = height - 1 - row_from_bottom
    return pixels[row * width + col], row


class TestLaneMapOrientation(unittest.TestCase):
    def test_positive_y_tube_is_near_the_top_of_the_file(self):
        layout = build_fleet_layout()
        by_name = {item["name"]: item for item in layout["waypoints"]}
        start = (by_name["a_west"]["x"], by_name["a_west"]["y"])
        end = (by_name["a0"]["x"], by_name["a0"]["y"])
        self.assertGreater(start[1], 0.5)
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            write_leg_map(str(root / "leg.yaml"), str(root / "leg.pgm"), start, end)
            write_lane_map(str(root / "full.yaml"), str(root / "full.pgm"), layout)
            leg = _read_pgm(root / "leg.pgm")
            full = _read_pgm(root / "full.pgm")
        expected = int(round(MAP_SIZE_M / MAP_RESOLUTION_M))
        for width, height, pixels in (leg, full):
            self.assertEqual((width, height), (expected, expected))
            free, row = _nav2_cell(pixels, start[0], start[1], width, height)
            self.assertEqual(free, 254)
            self.assertLess(row, height // 2)
            corner, _ = _nav2_cell(pixels, 2.3, 2.3, width, height)
            self.assertEqual(corner, 0)
        leg_width, leg_height, leg_pixels = leg
        mirrored, _ = _nav2_cell(leg_pixels, start[0], -start[1], leg_width, leg_height)
        self.assertEqual(mirrored, 0)
