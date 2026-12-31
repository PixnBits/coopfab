# SPDX-License-Identifier: Apache-2.0
"""Nav readiness errors. No Gazebo and no rclpy."""

import unittest

from coopfab_twoarm_check.floor_ready import (
    NAV_LIFECYCLE_NODES,
    NAV_READY_TIMEOUT_S,
    NAV_TF_MAX_AGE_S,
    missing_nav_readiness,
    nav_readiness_error,
    tf_stamp_is_current,
)


class FloorReadyTests(unittest.TestCase):
    def test_missing_map_frame_fails_readiness(self):
        # A failed map->odom lookup, including "map" not in the TF tree,
        # is the map_odom gap. The error names that link and nothing else.
        missing = missing_nav_readiness(
            map_odom=False,
            odom_base=True,
            active=NAV_LIFECYCLE_NODES,
            localization_published=True,
        )
        error = nav_readiness_error(missing)
        self.assertEqual(error, "nav not ready: map->odom")
        self.assertIn("map", error)
        self.assertNotIn("bt_navigator", error)
        self.assertNotIn("localization", error)

    def test_ready_chain_has_no_error(self):
        missing = missing_nav_readiness(
            map_odom=True,
            odom_base=True,
            active=NAV_LIFECYCLE_NODES,
            localization_published=True,
        )
        self.assertEqual(missing, ())
        self.assertIsNone(nav_readiness_error(missing))

    def test_names_every_missing_piece(self):
        error = nav_readiness_error(
            missing_nav_readiness(
                map_odom=False,
                odom_base=False,
                active=(),
                localization_published=False,
            )
        )
        self.assertEqual(
            error,
            "nav not ready: map->odom, odom->base_link, "
            "bt_navigator, controller_server, planner_server, localization",
        )

    def test_inactive_node_is_named(self):
        active = [name for name in NAV_LIFECYCLE_NODES if name != "controller_server"]
        error = nav_readiness_error(
            missing_nav_readiness(
                map_odom=True,
                odom_base=True,
                active=active,
                localization_published=True,
            )
        )
        self.assertEqual(error, "nav not ready: controller_server")

    def test_stamp_must_be_inside_the_existing_tolerance(self):
        self.assertEqual(NAV_TF_MAX_AGE_S, 2.0)
        self.assertEqual(NAV_READY_TIMEOUT_S, 30.0)
        self.assertFalse(tf_stamp_is_current(None, 10.0))
        self.assertFalse(tf_stamp_is_current(10.0, 0.0))
        self.assertTrue(tf_stamp_is_current(10.0, 11.5))
        self.assertFalse(tf_stamp_is_current(10.0, 12.1))


if __name__ == "__main__":
    unittest.main()
