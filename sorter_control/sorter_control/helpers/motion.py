"""
Move the arm with MoveIt, the motion planning library.

Starts MoveIt, reads the robot's measurements from its model, finds joint angles (IK),
and plans and runs the moves. Two planners: OMPL finds a free path around obstacles;
Pilz LIN moves the gripper in a straight line.
"""

import math
import time

from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import Pose
from moveit.core.robot_state import RobotState
from moveit.planning import MoveItPy, PlanRequestParameters
from moveit.utils import create_params_file_from_dict
from moveit_configs_utils import MoveItConfigsBuilder
import numpy as np
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.wait_for_message import wait_for_message
from sensor_msgs.msg import JointState
from sorter_control.helpers.gripper import FINGER_JOINTS


class Arm:
    """The UR5e arm: joint angles, planning and moves."""

    def __init__(self, node, clock, wait):
        """Start MoveIt. wait: where the grasp point waits between catches (x, y, z, m)."""
        self.node = node
        self.clock = clock
        self.wait = wait

        # Start MoveIt in this process, with the same config as move_group.
        config = (MoveItConfigsBuilder('sorter', package_name='sorter_moveit_config')
                  .moveit_cpp(file_path='config/moveit_py.yaml')
                  .to_moveit_configs()
                  .to_dict())
        config['use_sim_time'] = True

        # '/**': every node MoveIt starts gets the settings, so all use sim time.
        params_file = create_params_file_from_dict(config, '/**')
        self.moveit = MoveItPy(node_name='pick_place_moveit',
                               launch_params_filepaths=[params_file])
        # The 'arm' group: the six UR5e joints, ending at grasp_point between the fingertips.
        self.group = self.moveit.get_planning_component('arm')

        # The robot's own measurements, read from its model (URDF and SRDF), not typed in.
        ready = RobotState(self.moveit.get_robot_model())
        ready.set_to_default_values('arm', 'ready')  # the ready pose from the SRDF
        ready.update()
        # The ready pose's joint angles: the start guess for IK.
        self.ready = ready.get_joint_group_positions('arm')
        # The arm's base along the belt (the torso's place in torso.xacro).
        self.arm_y = ready.get_global_link_transform('base_link')[1, 3]
        # How far the grasp point is above the fingertips (gripper.xacro).
        grasp = ready.get_global_link_transform('grasp_point')[:3, 3]
        tips = ready.get_global_link_transform('fingertips')[:3, 3]
        self.tip_below_grasp = float(np.linalg.norm(grasp - tips))

        # No time limit on moves: the sim clock can start at 0 and stop the first move.
        execution = self.moveit.get_trajectory_execution_manager()
        execution.enable_execution_duration_monitoring(False)

        # Wait for the arm controller; catch_all() retries the first move.
        ActionClient(node, FollowJointTrajectory,
                     '/joint_trajectory_controller/follow_joint_trajectory'
                     ).wait_for_server()

        # The two planners, at full speed (moveit_py.yaml).
        self.free = PlanRequestParameters(self.moveit, 'ompl_rrtc')
        self.line = PlanRequestParameters(self.moveit, 'pilz_lin')

        # Where the gripper was last sent: its turn around z (yaw) and its place.
        self.gripper_yaw = 0.0
        self.gripper_xy = self.wait[:2]

    def wait_until_still(self, timeout=0.5):
        """
        Wait until the arm's joints stand still.

        Otherwise MoveIt plans from where the arm was, not where it is.
        """
        end = time.time() + timeout
        while time.time() < end:
            ok, msg = wait_for_message(
                JointState, self.node, '/joint_states', time_to_wait=1.0)
            # The arm's joint speeds only: the fingers may still be opening.
            arm = [abs(v) for n, v in zip(msg.name, msg.velocity)
                   if n not in FINGER_JOINTS] if ok else []
            # Still: every joint slower than 0.01 rad/s.
            if arm and max(arm) < 0.01:
                return

    def execute(self, params, finish_at=None, wait=True):
        """
        Plan to the set goal and run it. Return True on success.

        With finish_at (sim time, s), the move starts late enough to end then. With wait False,
        it returns once the move has started; wait_move() then waits for it to end.
        """
        self.wait_until_still()
        plan = self.plan(params)
        if plan is None:
            return False
        # Timed move: wait, then start so the move ends at finish_at.
        if finish_at is not None and not self.clock.wait_until(
                finish_at - plan.trajectory.duration):
            self.node.get_logger().error('Too late to meet the object.')
            return False
        # When this move starts and how long its plan is (sim time, s).
        self.last_start = self.clock.seconds()
        self.last_duration = plan.trajectory.duration
        if not wait:
            # Start the move and return at once, so the fingers can close by the clock
            # instead of waiting for MoveIt to report the move done.
            manager = self.moveit.get_trajectory_execution_manager()
            if not manager.push(plan.trajectory.get_robot_trajectory_msg()):
                self.node.get_logger().error('MoveIt did not accept the move.')
                return False
            manager.execute(lambda status: None)
            return True
        # Send the trajectory (the path with a time for each point) to the arm controller,
        # and wait until it is done.
        if not self.moveit.execute(plan.trajectory, controllers=[]):
            self.node.get_logger().error('The controller did not finish the move.')
            return False
        return True

    def wait_move(self):
        """Wait until a move started with wait False is done. Return True on success."""
        status = self.moveit.get_trajectory_execution_manager().wait_for_execution()
        if status.status != 'SUCCEEDED':
            self.node.get_logger().error(f'The move ended with {status.status}.')
            return False
        return True

    def plan(self, params):
        """
        Plan from the set start to the set goal. Return the plan, or None.

        planning_attempts in moveit_py.yaml sets how many tries MoveIt makes.
        """
        plan = self.group.plan(single_plan_parameters=params)
        if plan:
            return plan
        self.node.get_logger().error('Planning found no path.')
        return None

    def lift_to_bin(self, x, y, lift_z, yaw, bin_pose):
        """
        Lift straight up, then go to the bin, in one motion without a stop.

        bin_pose: (x, y, z, yaw) of the grasp point over the bin.
        """
        # The joint angles at the top of the lift and over the bin.
        lift = self.ik_state(x, y, lift_z, yaw)
        drop = self.ik_state(*bin_pose)
        if lift is None or drop is None:
            self.node.get_logger().error('No IK solution for the lift or over the bin.')
            return False

        # Plan both first: the lift in a straight line, then the free move to the bin from its end.
        self.wait_until_still()
        self.group.set_start_state_to_current_state()
        self.group.set_goal_state(robot_state=lift)
        up = self.plan(self.line)
        if up is None:
            return False
        self.group.set_start_state(robot_state=lift)
        self.group.set_goal_state(robot_state=drop)
        over = self.plan(self.free)
        if over is None:
            return False

        # Join them: the bin move's points after the lift's, with shifted times.
        joined = up.trajectory.get_robot_trajectory_msg()
        points = joined.joint_trajectory.points
        shift = Duration.from_msg(points[-1].time_from_start).nanoseconds
        # [1:]: the bin move's first point is the lift's last one.
        for point in over.trajectory.get_robot_trajectory_msg().joint_trajectory.points[1:]:
            t = Duration.from_msg(point.time_from_start).nanoseconds + shift
            point.time_from_start = Duration(nanoseconds=t).to_msg()
            points.append(point)

        # Each part keeps its own timing: retimed as one, the lift was too hard
        # and objects slipped.
        moves = up.trajectory
        moves.set_robot_trajectory_msg(lift, joined)
        if not self.moveit.execute(moves, controllers=[]):
            self.node.get_logger().error('The controller did not finish the move.')
            return False
        self.gripper_yaw = bin_pose[3]
        self.gripper_xy = bin_pose[:2]
        return True

    def move_wait(self):
        """Move to the waiting pose over the start of the pick zone, unless already there."""
        if self.gripper_xy == self.wait[:2] and self.gripper_yaw == 0.0:
            return
        if not self.move_to(*self.wait, 0.0, self.free):
            self.node.get_logger().warning('Could not reach the waiting pose; trying again.')

    def ik_state(self, x, y, z, yaw):
        """
        Return the joint angles that put the grasp point at (x, y, z), pointing down, or None.

        Finding joint angles for a gripper pose is inverse kinematics (IK).
        The wrist turns yaw (rad) around world z.
        """
        goal = Pose()
        goal.position.x = x
        goal.position.y = y
        goal.position.z = z

        # The orientation as a quaternion: half a turn around x (pointing down), then yaw around z.
        # w must be 0: a new Pose has w = 1.
        goal.orientation.x = math.cos(yaw / 2)
        goal.orientation.y = math.sin(yaw / 2)
        goal.orientation.w = 0.0

        # IK searches from a start guess: the ready pose, with the base turned to the target.
        # So the arm keeps the same shape (elbow up) for every pose.
        seed = list(self.ready)
        seed[0] = math.atan2(y - self.arm_y, x)
        # The last wrist joint starts where it is now, so it does not spin a full turn.
        with self.moveit.get_planning_scene_monitor().read_only() as scene:
            seed[5] = scene.current_state.get_joint_group_positions('arm')[5]
        state = RobotState(self.moveit.get_robot_model())
        state.set_joint_group_positions('arm', np.array(seed))
        # Solve IK for the grasp point, with up to 1 s to find a solution.
        start = time.monotonic()
        if not state.set_from_ik('arm', goal, 'grasp_point', 1.0):
            # For the log: the target, the wrist_3 start guess and how long IK searched.
            self.node.get_logger().warning(
                f'IK: no solution for ({x:.3f}, {y:.3f}, {z:.3f}, '
                f'yaw {math.degrees(yaw):.0f} deg), wrist_3 from {math.degrees(seed[5]):.0f} deg, '
                f'{time.monotonic() - start:.2f} s')
            return None
        state.update()
        return state

    def travel_time(self, x, y, z, down_z, yaw):
        """
        Return how long the move above (x, y, z) and the move down to down_z take (s), or None.

        Plans both without running them. OMPL searches at random, so the real move can differ.
        """
        above = self.ik_state(x, y, z, yaw)
        down = self.ik_state(x, y, down_z, yaw)
        if above is None or down is None:
            return None
        self.group.set_start_state_to_current_state()
        self.group.set_goal_state(robot_state=above)
        over = self.plan(self.free)
        if over is None:
            return None
        # The move down: a straight line from above the object.
        self.group.set_start_state(robot_state=above)
        self.group.set_goal_state(robot_state=down)
        lower = self.plan(self.line)
        if lower is None:
            return None
        return over.trajectory.duration, lower.trajectory.duration

    def move_to(self, x, y, z, yaw, params, finish_at=None, wait=True):
        """Move the grasp point to (x, y, z) pointing down; with finish_at, end then."""
        state = self.ik_state(x, y, z, yaw)
        if state is None:
            self.node.get_logger().error(
                f'No IK solution for ({x:.3f}, {y:.3f}, {z:.3f}).')
            return False

        # Plan from where the arm is to those joint angles, then run it.
        self.group.set_start_state_to_current_state()
        self.group.set_goal_state(robot_state=state)
        if not self.execute(params, finish_at, wait):
            return False
        self.gripper_yaw = yaw
        self.gripper_xy = (x, y)
        return True

    def grasp_yaw(self):
        """
        Return the wrist angle for a grasp with the fingers closing along x (across the belt).

        The grip repeats every half turn; the nearest one turns the wrist the least.
        """
        # pi / 2 puts the fingers across the belt; whole half turns get closest to the wrist now.
        return math.pi / 2 + math.pi * round((self.gripper_yaw - math.pi / 2) / math.pi)

    def grasp_point(self):
        """Return where the grasp point really is now, worked out from the joint angles."""
        with self.moveit.get_planning_scene_monitor().read_only() as scene:
            return scene.current_state.get_pose('grasp_point')
