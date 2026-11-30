# SPDX-License-Identifier: Apache-2.0
"""Publish OK or STALE from the age of /joint_states."""

import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import String

STALE_NS = 500_000_000
JOINT_QOS = QoSProfile(
    reliability=ReliabilityPolicy.BEST_EFFORT,
    history=HistoryPolicy.KEEP_LAST,
    depth=10,
)


class Watchdog(Node):
    """10 Hz heartbeat. STALE until the first joint state and after 0.5 s of silence."""

    def __init__(self):
        super().__init__("coopfab_watchdog")
        self._last_rx = None
        self._pub = self.create_publisher(String, "/coopfab/watchdog", 10)
        self.create_subscription(JointState, "/joint_states", self._on_joint_states, JOINT_QOS)
        self.create_timer(0.1, self._tick)

    def _on_joint_states(self, _msg):
        self._last_rx = self.get_clock().now()

    def _tick(self):
        stale = self._last_rx is None
        if not stale:
            age = self.get_clock().now() - self._last_rx
            stale = age.nanoseconds > STALE_NS
        msg = String()
        msg.data = "STALE" if stale else "OK"
        self._pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = Watchdog()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
