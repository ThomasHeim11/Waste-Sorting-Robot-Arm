"""
Open and close the own two-finger parallel gripper.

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
from trajectory_msgs.msg import JointTrajectoryPoint

FINGER_JOINTS = ['left_finger_joint', 'right_finger_joint']

# Largest gap between the fingers (m): each finger 0.05 m from the centre.
MAX_WIDTH = 0.10


class Gripper:
    """Send width commands to the gripper controller."""

    def __init__(self, node):
        """Create the action client on the given node."""
        self.node = node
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
