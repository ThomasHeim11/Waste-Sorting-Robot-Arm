"""
Open and close the own two-finger parallel gripper, check the grip and work out its lag.

Each finger's joint position is its distance from the centre of the
gripper, so a gap of `width` metres means both fingers at width / 2.
Commands go straight to gripper_controller, not through MoveIt.

Run on its own to test, with the gap in metres:
    ros2 run sorter_control gripper 0.06
"""

import sys

from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.utilities import remove_ros_args
from rclpy.wait_for_message import wait_for_message
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint

FINGER_JOINTS = ['left_finger_joint', 'right_finger_joint']

# Largest gap between the fingers (m): each finger 0.05 m from the centre.
MAX_WIDTH = 0.10


class Gripper:
    """Send width commands to the gripper controller, and check what the fingers do."""

    def __init__(self, node, clock=None, close_time=1.0, squeeze=0.0, kp=None, update_rate=None):
        """Create the action client. The terminal tool (main) only needs the node."""
        self.node = node
        self.clock = clock
        self.close_time = close_time
        self.squeeze = squeeze
        self.kp = kp
        self.update_rate = update_rate
        self.client = ActionClient(
            node, FollowJointTrajectory,
            '/gripper_controller/follow_joint_trajectory')

    def set_gripper_width(self, width, duration=1.0, wait=True):
        """
        Move the fingers so the gap between them is `width` metres.

        Waits until the motion is finished. If an object is in the way,
        the fingers stop at the object and squeeze it. With wait False it
        returns once the goal is accepted, and the fingers keep moving.

        Parameters
        ----------
        width : float
            Gap between the fingers in metres, from 0 (closed) to 0.10.
        duration : float
            How long the motion takes, in seconds.
        wait : bool
            Wait until the motion is finished.

        Returns
        -------
        bool
            True if the controller accepted and finished the motion.

        """
        # Keep the command inside what the fingers can do.
        width = min(max(width, 0.0), MAX_WIDTH)

        # One trajectory point: both fingers at half the gap.
        point = JointTrajectoryPoint()
        point.positions = [width / 2, width / 2]
        point.time_from_start = Duration(
            sec=int(duration), nanosec=int((duration % 1) * 1e9))

        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = FINGER_JOINTS
        goal.trajectory.points = [point]

        # Send the goal, then wait for it to be accepted and finished.
        self.client.wait_for_server()
        send = self.client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self.node, send)
        handle = send.result()
        if not handle.accepted:
            self.node.get_logger().error('Gripper goal was rejected.')
            return False
        if not wait:
            return True
        result = handle.get_result_async()
        rclpy.spin_until_future_complete(self.node, result)
        return result.result().result.error_code == 0

    def grip(self, width):
        """Set the gripper's width (m) and wait until it is done."""
        return self.set_gripper_width(width, self.close_time)

    def release(self):
        """
        Open the gripper above the bin, but wait only until the object is free.

        The fingers finish opening while the arm moves on.
        """
        if not self.set_gripper_width(MAX_WIDTH, self.close_time, wait=False):
            return False
        # Half the opening time: the fingers are half open, the object is free.
        self.clock.wait_until(self.clock.seconds() + self.close_time / 2)
        return True

    def lag(self, width, close_width):
        """
        Return how far the real fingers trail the command at `width` (s): the grip lag.

        Follows Gazebo's rule step by step: each control step, the gap covers a share Kp
        of the error left. The command moves at a steady speed down to close_width.
        """
        step = 1 / self.update_rate
        speed = (MAX_WIDTH - close_width) / self.close_time
        gap, t = MAX_WIDTH, 0.0
        while gap > width:
            t += step
            before = gap
            gap += self.kp * (max(MAX_WIDTH - speed * t, close_width) - gap)
        # The lag: when the real gap passed width, minus when the command did.
        # The real gap's time is interpolated between the last two control steps.
        return t - step + step * (before - width) / (before - gap) - (MAX_WIDTH - width) / speed

    def held(self, close_width):
        """
        Return True if the fingers hold an object, read after closing.

        An object stops the fingers about `squeeze` short of the command; without one they
        stop only a few mm short (finger lag). Halfway between tells them apart.
        """
        ok, msg = wait_for_message(
            JointState, self.node, '/joint_states', time_to_wait=1.0)
        if not ok:
            return True  # no reading: carry on
        # The gap is the two fingers' distances from the centre added up.
        gap = sum(msg.position[msg.name.index(j)] for j in FINGER_JOINTS)
        self.node.get_logger().info(
            f'finger gap {gap * 1000:.1f} mm (command {close_width * 1000:.1f} mm)')
        return gap > close_width + self.squeeze / 2


def main():
    """Set the gripper to the width given on the command line."""
    rclpy.init()
    node = Node('gripper')
    args = remove_ros_args(sys.argv)
    width = float(args[1]) if len(args) > 1 else MAX_WIDTH
    ok = Gripper(node).set_gripper_width(width)
    node.get_logger().info(f'Width {width:.3f} m: {"done" if ok else "failed"}')
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
