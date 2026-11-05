"""Read Gazebo's clock (sim time) and wait on it."""

import time

from rclpy.time import Time
from rclpy.wait_for_message import wait_for_message
from rosgraph_msgs.msg import Clock


class SimClock:
    """Sim time, read straight from /clock."""

    def __init__(self, node):
        """Remember the node that reads the clock."""
        self.node = node

    def now(self):
        """
        Return the current sim time, read straight from Gazebo's clock (/clock).

        The node's own clock only updates while it spins, which this node mostly does not.
        """
        while True:
            ok, msg = wait_for_message(Clock, self.node, '/clock', time_to_wait=5.0)
            if ok:
                return Time.from_msg(msg.clock)
            self.node.get_logger().warning('No /clock for 5 s; trying again.')

    def seconds(self):
        """Return the current sim time in seconds."""
        return self.now().nanoseconds / 1e9

    def wait_until(self, t):
        """Wait until sim time t (s). Return False if it has already passed."""
        left = t - self.seconds()
        if left < 0:
            return False
        while left > 0:
            # Sleep half the time left: the sim is never faster than real time.
            # Near the end, check every 10 ms.
            time.sleep(max(left / 2, 0.01) if left > 0.05 else 0.01)
            left = t - self.seconds()
        return True
