"""
Sort the waste objects on the moving belt into their bins.

Reads the tracked objects, picks a catch point for each, catches it on time and drops it
in its bin. The catch point is where on the belt the gripper meets the object.

Subscribes:
    /tracks (vision_msgs/Detection3DArray): the tracked objects.
Publishes:
    /model/conveyor/link/base_link/track_cmd_vel (std_msgs/Float64): the belt's speed.
    /tracks/done (std_msgs/String): the id of an object caught or missed.
Parameters:
    belt_speed (float): belt speed (m/s).
    run (str): run label in the results file.
    results (str): results CSV, one row per object.
    record (str): the spawner's list of objects.
    belt_z, belt_end_y, bin_top, bin_half, bins.<class>: the cell's layout (config/cell.yaml).
    The tuning values, with defaults: see __init__.
"""

import math
import time

from control_msgs.action import FollowJointTrajectory
from control_msgs.msg import JointTrajectoryControllerState
from geometry_msgs.msg import Pose
from moveit.core.robot_state import RobotState
from moveit.planning import MoveItPy, PlanRequestParameters
from moveit.utils import create_params_file_from_dict
from moveit_configs_utils import MoveItConfigsBuilder
import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.time import Time
from rclpy.wait_for_message import wait_for_message
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState
from sorter_control.gripper import FINGER_JOINTS, Gripper, MAX_WIDTH
from sorter_control.metrics import Metrics
from sorter_control.perception import SIZES
from sorter_control.scene import Scene
from std_msgs.msg import Float64, String
from vision_msgs.msg import Detection3DArray

# The belt's speed topic (through ros_gz_bridge). Objects move towards -y.
BELT_TOPIC = '/model/conveyor/link/base_link/track_cmd_vel'
BELT_DIR = -1.0

# Half the gripper's size (m), across and along the belt (gripper.xacro: 0.14 x 0.05).
GRIPPER_HALF = (0.07, 0.025)

# Sides this close (m) count as square: the same width every 90 degrees.
SQUARE_TOLERANCE = 0.01

# Steps that fail before the object is held: the run goes on.
EARLY_STEPS = ('above the catch point', 'down on time', 'check the grip')


def passes(log, i, width):
    """Return the sim time column i of the finger log passes below width, between two readings."""
    # Find the two readings on each side of width, and interpolate between them.
    for p, q in zip(log, log[1:]):
        if q[i] <= width < p[i]:
            return p[0] + (q[0] - p[0]) * (p[i] - width) / (p[i] - q[i])


class PickPlace(Node):
    """Sort the objects on the belt into their bins."""

    def __init__(self):
        """Read the parameters, and start MoveIt, the gripper and the planning scene."""
        # use_sim_time: the node runs on Gazebo's clock, not the PC's clock.
        super().__init__('pick_place', parameter_overrides=[
            Parameter('use_sim_time', value=True)])

        # The run: belt speed (0.1 m/s is the baseline, a normal belt ~10 years ago),
        # its label and its files.
        self.belt_speed = self.declare_parameter('belt_speed', 0.1).value
        self.declare_parameter('run', '')
        self.declare_parameter('results', '~/.ros/sorter_results.csv')
        self.declare_parameter('record', '~/.ros/sorter_objects.json')

        # The cell's layout, from config/cell.yaml. No defaults: one place for all nodes.
        self.belt_z = self.declare_parameter('belt_z', Parameter.Type.DOUBLE).value
        self.belt_end_y = self.declare_parameter('belt_end_y', Parameter.Type.DOUBLE).value
        self.bin_top = self.declare_parameter('bin_top', Parameter.Type.DOUBLE).value
        self.bin_half = self.declare_parameter('bin_half', Parameter.Type.DOUBLE).value
        self.bins = {name: tuple(self.declare_parameter(
            f'bins.{name}', Parameter.Type.DOUBLE_ARRAY).value) for name in SIZES}

        # Tuning values: everything the sorting behaviour depends on.
        # Distances (m): heights over the bin, the object and the belt, the squeeze,
        # the waiting pose, and how far before the belt's end the pick zone stops.
        self.release_above = self.declare_parameter('release_above', 0.15).value
        self.catch_above = self.declare_parameter('catch_above', 0.05).value
        self.grip_depth = self.declare_parameter('grip_depth', 0.04).value
        self.belt_clearance = self.declare_parameter('belt_clearance', 0.01).value
        self.squeeze = self.declare_parameter('squeeze', 0.01).value
        self.wait = tuple(self.declare_parameter('wait', [0.40, -0.05, 0.65]).value)
        end_margin = self.declare_parameter('end_margin', 0.10).value
        # Times (s), measured plus a margin: the arm reports a move done 0.2-0.4 s late
        # (settle_margin), moves took 1.5-1.65 s per metre (lead_per_m), down ~0.7 s, lift ~1.6 s.
        self.close_time = self.declare_parameter('close_time', 0.3).value
        self.settle_margin = self.declare_parameter('settle_margin', 0.6).value
        self.min_lead = self.declare_parameter('min_lead', 3.5).value
        self.lead_per_m = self.declare_parameter('lead_per_m', 1.5).value
        self.down_time = self.declare_parameter('down_time', 1.0).value
        self.lift_time = self.declare_parameter('lift_time', 2.0).value
        self.idle_timeout = self.declare_parameter('idle_timeout', 60.0).value

        # Worked out from the values above.
        self.release_time = self.close_time / 2  # fingers half open: the object is free
        self.pick_start = self.wait[1]
        self.pick_end = self.belt_end_y + end_margin
        # An object is under the gripper this close to the catch point (across, along):
        # half the gripper plus half the largest object.
        largest = max(max(size[:2]) for size in SIZES.values()) / 2
        self.under = (GRIPPER_HALF[0] + largest, GRIPPER_HALF[1] + largest)

        self.gripper = Gripper(self)

        # The commanded and real finger gap while calibrate_grip() closes.
        self.finger_log = None
        self.create_subscription(JointTrajectoryControllerState,
                                 '/gripper_controller/controller_state', self.on_fingers, 100)

        # Objects let past (missed or too close): still on the belt, in the way.
        self.passing = []

        # Ids the arm could not grip without a collision.
        self.blocked = set()

        # The other objects during the current catch: obstacles for its moves.
        self.others = []

        # Start MoveIt (the motion planning library) in this process, with the same config
        # as move_group.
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
        self.arm = self.moveit.get_planning_component('arm')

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
        ActionClient(self, FollowJointTrajectory,
                     '/joint_trajectory_controller/follow_joint_trajectory'
                     ).wait_for_server()

        # Two planners, at full speed (moveit_py.yaml): OMPL finds a free path around
        # obstacles; Pilz LIN moves the gripper in a straight line.
        self.free = PlanRequestParameters(self.moveit, 'ompl_rrtc')
        self.line = PlanRequestParameters(self.moveit, 'pilz_lin')

        # The planning scene is MoveIt's model of the world that every move avoids.
        # The belt and bins go in now; the objects are added per catch.
        self.scene = Scene(self.moveit)
        self.scene.add_obstacles(self.bins, self.belt_z, self.bin_top)

        # Where the gripper was last sent: its turn around z (yaw) and its place.
        self.gripper_yaw = 0.0
        self.gripper_xy = self.wait[:2]

        # The topic that sets the belt's speed.
        self.belt = self.create_publisher(Float64, BELT_TOPIC, 10)

        # The tracked objects, and the ids already caught or missed.
        self.tracks = []
        self.done = set()
        self.done_pub = self.create_publisher(String, '/tracks/done', 10)

        # One CSV row per object.
        self.metrics = Metrics(
            self, self.get_parameter('results').value,
            self.get_parameter('record').value,
            self.get_parameter('run').value, self.bins, self.bin_half,
            self.belt_z, self.bin_top, belt_velocity=BELT_DIR * self.belt_speed)

    def avoid_tracks(self, tracks, t_from, t_to):
        """
        Make other objects obstacles for MoveIt, from t_from to t_to (sim time, s).

        Each box covers the strip the object sweeps along the belt in that time.
        """
        # How far the belt carries each object in that time.
        travel = self.belt_speed * (t_to - t_from)
        boxes = []
        for track in tracks:
            x, y = self.predict(track, t_from)
            # A square of the longest side, so the object's angle does not matter.
            side = max(track['length'], track['width'])
            height = track['top_z'] - self.belt_z
            # Box size (stretched along the belt by travel), centre and angle.
            boxes.append((
                (side, side + travel, height),
                (x, y + BELT_DIR * travel / 2, self.belt_z + height / 2),
                0.0))
        self.scene.set_obstacles(boxes)

    def obstacles_now(self):
        """Make the other objects obstacles where they are now, for the moves while holding."""
        now = self.sim_seconds()
        self.avoid_tracks(self.others, now, now)
        return True

    def wait_until_still(self, timeout=0.5):
        """
        Wait until the arm's joints stand still.

        Otherwise MoveIt plans from where the arm was, not where it is.
        """
        end = time.time() + timeout
        while time.time() < end:
            ok, msg = wait_for_message(
                JointState, self, '/joint_states', time_to_wait=1.0)
            # The arm's joint speeds only: the fingers may still be opening.
            arm = [abs(v) for n, v in zip(msg.name, msg.velocity)
                   if n not in FINGER_JOINTS] if ok else []
            # Still: every joint slower than 0.01 rad/s.
            if arm and max(arm) < 0.01:
                return

    def execute(self, params, finish_at=None, tries=3):
        """
        Plan to the set goal and run it. Return True on success.

        With finish_at (sim time, s), the move starts late enough to end then.
        """
        self.wait_until_still()
        plan = self.plan(params, tries)
        if plan is None:
            return False
        # Timed move: wait, then start so the move ends at finish_at.
        if finish_at is not None and not self.wait_until(
                finish_at - plan.trajectory.duration):
            self.get_logger().error('Too late to meet the object.')
            return False
        # Send the trajectory (the path with a time for each point) to the arm controller,
        # and wait until it is done.
        if not self.moveit.execute(plan.trajectory, controllers=[]):
            self.get_logger().error('The controller did not finish the move.')
            return False
        return True

    def plan(self, params, tries=3):
        """
        Plan from the set start to the set goal. Return the plan, or None.

        A failed plan is tried again: OMPL searches at random, so the next try can succeed.
        """
        for _ in range(tries):
            plan = self.arm.plan(single_plan_parameters=params)
            if plan:
                return plan
        self.get_logger().error('Planning found no path.')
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
            self.get_logger().error('No IK solution for the lift or over the bin.')
            return False

        # Plan both first: the lift in a straight line, then the free move to the bin from its end.
        self.wait_until_still()
        self.arm.set_start_state_to_current_state()
        self.arm.set_goal_state(robot_state=lift)
        up = self.plan(self.line)
        if up is None:
            return False
        self.arm.set_start_state(robot_state=lift)
        self.arm.set_goal_state(robot_state=drop)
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
            self.get_logger().error('The controller did not finish the move.')
            return False
        self.gripper_yaw = bin_pose[3]
        self.gripper_xy = bin_pose[:2]
        return True

    def move_wait(self):
        """Move to the waiting pose over the start of the pick zone, unless already there."""
        if self.gripper_xy == self.wait[:2] and self.gripper_yaw == 0.0:
            return True
        return self.move_to(*self.wait, 0.0, self.free)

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
        if not state.set_from_ik('arm', goal, 'grasp_point', 1.0):
            return None
        state.update()
        return state

    def move_to(self, x, y, z, yaw, params, finish_at=None):
        """Move the grasp point to (x, y, z) pointing down; with finish_at, end then."""
        state = self.ik_state(x, y, z, yaw)
        if state is None:
            self.get_logger().error(
                f'No IK solution for ({x:.3f}, {y:.3f}, {z:.3f}).')
            return False

        # Plan from where the arm is to those joint angles, then run it.
        self.arm.set_start_state_to_current_state()
        self.arm.set_goal_state(robot_state=state)
        if not self.execute(params, finish_at):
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

    def grip(self, width):
        """Set the gripper's width (m) and wait until it is done."""
        return self.gripper.set_gripper_width(width, self.close_time)

    def release(self):
        """
        Open the gripper above the bin, but wait only until the object is free.

        The fingers finish opening while the arm moves on.
        """
        if not self.gripper.set_gripper_width(MAX_WIDTH, self.close_time, wait=False):
            return False
        self.wait_until(self.sim_seconds() + self.release_time)
        return True

    def on_fingers(self, msg):
        """Log the commanded and real finger gap with their sim time, during calibrate_grip()."""
        if self.finger_log is not None:
            t = Time.from_msg(msg.header.stamp).nanoseconds / 1e9
            # The gap is the two fingers' distances from the centre added up.
            self.finger_log.append(
                (t, sum(msg.reference.positions), sum(msg.feedback.positions)))

    def calibrate_grip(self):
        """
        Measure how far the real fingers trail a close command (s): the grip lag.

        Closes in the air. The lag: from the command passing `width` to the real gap passing it.
        """
        # As if gripping a 60 mm object: close to 50 mm.
        width = MAX_WIDTH / 2 + self.squeeze
        self.finger_log = []
        self.grip(width - self.squeeze)
        # The real fingers pass width after the command ends: let them settle first.
        self.wait_until(self.sim_seconds() + self.close_time)
        self.grip(MAX_WIDTH)
        log, self.finger_log = self.finger_log, None
        # Column 1 is the command, column 2 the real fingers.
        command, real = (passes(log, i, width) for i in (1, 2))
        self.get_logger().info(f'grip lag {(real - command) * 1000:.0f} ms')
        return real - command

    def held(self, close_width):
        """
        Return True if the fingers hold an object, read after closing.

        An object stops the fingers about `squeeze` short of the command; without one they
        stop only a few mm short (finger lag). Halfway between tells them apart.
        """
        ok, msg = wait_for_message(
            JointState, self, '/joint_states', time_to_wait=1.0)
        if not ok:
            return True  # no reading: carry on
        # The gap is the two fingers' distances from the centre added up.
        gap = sum(msg.position[msg.name.index(j)] for j in FINGER_JOINTS)
        self.get_logger().info(
            f'finger gap {gap * 1000:.1f} mm (command {close_width * 1000:.1f} mm)')
        return gap > close_width + self.squeeze / 2

    def grasp_point(self):
        """Return where the grasp point really is now, worked out from the joint angles."""
        with self.moveit.get_planning_scene_monitor().read_only() as scene:
            return scene.current_state.get_pose('grasp_point')

    def sim_now(self):
        """
        Return the current sim time, read straight from Gazebo's clock (/clock).

        The node's own clock only updates while it spins, which this node mostly does not.
        """
        while True:
            ok, msg = wait_for_message(Clock, self, '/clock', time_to_wait=5.0)
            if ok:
                return Time.from_msg(msg.clock)
            self.get_logger().warning('No /clock for 5 s; trying again.')

    def sim_seconds(self):
        """Return the current sim time in seconds."""
        return self.sim_now().nanoseconds / 1e9

    def wait_until(self, t):
        """Wait until sim time t (s). Return False if it has already passed."""
        left = t - self.sim_seconds()
        if left < 0:
            return False
        while left > 0:
            # Sleep half the time left: the sim is never faster than real time.
            # Near the end, check every 10 ms.
            time.sleep(max(left / 2, 0.01) if left > 0.05 else 0.01)
            left = t - self.sim_seconds()
        return True

    def set_belt(self, speed):
        """Run the belt at speed (m/s); 0 stops it."""
        # A few times: the first message can come before the bridge connects.
        for _ in range(3):
            self.belt.publish(Float64(data=BELT_DIR * speed))
            time.sleep(0.2)

    def read_tracks(self):
        """
        Fill self.tracks from the tracker, leaving out objects already done.

        Waits for a message from after now. False if the tracker sends nothing in 10 s.
        """
        now = self.sim_now()
        # Skip messages from before now: they may miss the newest images.
        while rclpy.ok():
            ok, msg = wait_for_message(
                Detection3DArray, self, '/tracks', time_to_wait=10.0)
            if not ok:
                return False
            if Time.from_msg(msg.header.stamp) > now:
                break
        self.tracks = []
        for det in msg.detections:
            if det.id in self.done:
                continue
            centre, size = det.bbox.center, det.bbox.size
            # One dict per object: where and when it was last seen, its size and angle.
            self.tracks.append({
                'id': det.id, 'class': det.results[0].hypothesis.class_id,
                'x': centre.position.x, 'y': centre.position.y,
                't': Time.from_msg(det.header.stamp).nanoseconds / 1e9,
                'top_z': centre.position.z + size.z / 2,
                'length': size.x, 'width': size.y,
                # The angle around z, from the quaternion.
                'yaw': 2 * math.atan2(centre.orientation.z, centre.orientation.w)})
        return True

    def mark_done(self, track):
        """Mark an object caught or missed, here and in the tracker."""
        self.done.add(track['id'])
        self.done_pub.publish(String(data=track['id']))

    def let_pass(self, track, now, reason):
        """Let an object ride past: log it, and keep it as an obstacle on the belt."""
        self.mark_done(track)
        self.tracks.remove(track)
        self.passing.append(track)
        # Its CSV row, with the reason (missed or too close) as the failure.
        self.metrics.start(track['class'], *self.predict(track, now), now)
        self.metrics.finish(reason)
        self.get_logger().warning(f"{track['class']}: {reason}.")

    def can_grip(self, track, catch_y, catch_t, others):
        """
        Return True if the arm can grip the object without hitting another one.

        Checks the arm and open gripper at the catch point against the other objects,
        swept along the belt from going down until the lift.
        """
        # The joint angles the arm will have at the grip.
        yaw = self.grasp_yaw()
        state = self.ik_state(track['x'], catch_y, self.grasp_z(track), yaw)
        if state is None:
            return False
        # Fingers wide open, as they go down. A new state has them closed.
        state.set_to_default_values('gripper', 'open')
        state.update()
        # The others as boxes over the whole time near the belt.
        # The boxes stay in the scene, so the catch's moves avoid them too.
        self.avoid_tracks(
            others, catch_t - self.close_time - self.down_time - self.settle_margin,
            catch_t + self.close_time + self.lift_time)
        # Ask MoveIt if the robot in that state would touch anything in the scene.
        with self.moveit.get_planning_scene_monitor().read_only() as scene:
            # '' checks the whole robot, fingers too. 'arm' leaves them out.
            return not scene.is_state_colliding(state, '', False)

    def bin_steps(self, name, x, y, yaw, hang, lift_z):
        """Return the steps from the gripped object to its release above its bin."""
        # Release height: the object's bottom release_above over the bin walls.
        bin_x, bin_y = self.bins[name]
        release_z = self.bin_top + self.release_above + hang

        # Keep the wrist still: the gripper turns only as much as the base.
        bin_yaw = (yaw + math.atan2(bin_y - self.arm_y, bin_x)
                   - math.atan2(y - self.arm_y, x))
        bin_pose = (bin_x, bin_y, release_z, bin_yaw)
        # Each step: its name for the log, and the function that does it.
        return [
            ('lift and to the bin',
             lambda: self.lift_to_bin(x, y, lift_z, yaw, bin_pose)),
            ('open above the bin', self.release),
            ('detach', self.scene.detach),
        ]

    def run_steps(self, name, steps):
        """Run the steps in order. Return the first that failed, or None."""
        for step, move in steps:
            self.get_logger().info(f'{name}: {step}')
            if not move():
                return step
        return None

    def predict(self, track, t):
        """Return where a tracked object is at sim time t (s): (x, y)."""
        # The belt carries it along y: where it was last seen, plus speed x time since then.
        return (track['x'],
                track['y'] + BELT_DIR * self.belt_speed * (t - track['t']))

    def arrival(self, track, y):
        """Return the sim time (s) the object's centre reaches y along the belt."""
        return track['t'] + (y - track['y']) / (BELT_DIR * self.belt_speed)

    def across(self, track):
        """Return the object's width across the belt (along x), for the grip."""
        if abs(track['length'] - track['width']) < SQUARE_TOLERANCE:
            return max(track['length'], track['width'])  # square or round
        # A turned rectangle: both sides add to the width along x.
        return (abs(track['length'] * math.cos(track['yaw']))
                + abs(track['width'] * math.sin(track['yaw'])))

    def grasp_z(self, track):
        """Return the grasp point's height for an object: fingertips grip_depth below its top."""
        # Never lower than belt_clearance over the belt, for flat objects.
        tips_z = max(track['top_z'] - self.grip_depth, self.belt_z + self.belt_clearance)
        return tips_z + self.tip_below_grasp

    def catch_point(self, track, now):
        """
        Return where and when to catch an object, (y, t), or None if it is too late.

        The arm needs min_lead plus lead_per_m per metre it travels to get there.
        """
        # The catch point and the lead time depend on each other: a few rounds settle them.
        lead = self.min_lead
        for _ in range(3):
            # Where the object is when the arm can be there, but not before the pick zone.
            y = min(self.predict(track, now + lead)[1], self.pick_start)
            # A longer way for the arm needs more time.
            lead = self.min_lead + self.lead_per_m * math.dist(
                self.gripper_xy, (track['x'], y))
        y = self.predict(track, now + lead)[1]
        # Past the end of the pick zone by then: too late.
        if y < self.pick_end:
            return None
        # Not in the pick zone yet: wait for it at the start.
        y = min(y, self.pick_start)
        return y, self.arrival(track, y)

    def approach_z(self, track, catch_y, catch_t):
        """
        Return the grasp point's height above the catch point, where it waits and lifts to.

        catch_above over the tallest object under the gripper until the lift.
        """
        now = self.sim_seconds()
        lifted = catch_t + self.close_time + self.lift_time
        top = track['top_z']
        for other in self.others:
            x, y_now = self.predict(other, now)
            y_end = self.predict(other, lifted)[1]
            # Under the gripper if it is in line across the belt and crosses the catch point.
            near_x = abs(x - track['x']) < self.under[0]
            if near_x and y_end - self.under[1] <= catch_y <= y_now + self.under[1]:
                top = max(top, other['top_z'])
        return top + self.catch_above

    def catch_and_place(self, track, catch_y, catch_t):
        """
        Catch one object at (its x, catch_y) at sim time catch_t, and place it in its bin.

        Return the step that failed, or None if all worked.
        """
        name, x, y = track['class'], track['x'], catch_y
        # Close squeeze narrower than the object, so the fingers press on it.
        width = self.across(track)
        close_width = width - self.squeeze

        yaw = self.grasp_yaw()

        # Heights: down at the grip, and above the objects while waiting and lifting.
        grasp_z = self.grasp_z(track)
        above_z = self.approach_z(track, catch_y, catch_t)
        # The held object as a box for the planning scene while it is carried,
        # starting belt_clearance above the belt.
        held_size = (track['length'], track['width'],
                     track['top_z'] - self.belt_z - self.belt_clearance)
        held_centre = (x, y, (track['top_z'] + self.belt_z + self.belt_clearance) / 2)

        # Closing from fully open takes close_time; the fingers touch the object part of the way.
        # Be down that much before the object's centre arrives, and settle_margin earlier still.
        touch = (MAX_WIDTH - width) / (MAX_WIDTH - close_width) * self.close_time
        down_at = catch_t - touch - self.settle_margin

        # Each step: its name for the log, and the function that does it. They run in order.
        steps = [
            ('above the catch point',
             lambda: self.move_to(x, y, above_z, yaw, self.free)),
            # Read Gazebo now, so the read does not delay the grip.
            ('measure the object',
             lambda: self.metrics.expect(catch_t)),
            ('down on time',
             lambda: self.move_to(
                 x, y, grasp_z, yaw, self.line, finish_at=down_at)),
            # Close at the planned moment, earlier by the grip lag. Late: close at once.
            ('wait for the object',
             lambda: self.wait_until(catch_t - touch - self.grip_lag) or True),
            # The grip error: the gripper against the object's centre when the fingers touch it.
            ('measure',
             lambda: self.metrics.grasp(self.grasp_point(),
                                        self.sim_seconds() + touch + self.grip_lag)),
            ('close', lambda: self.grip(close_width)),
            ('check the grip', lambda: self.held(close_width)),
            # MoveIt now carries the object with the gripper, so moves keep it clear of things.
            ('attach',
             lambda: self.scene.attach(held_size, held_centre, track['yaw'])),
            # Held now: the others are obstacles where they are, not swept.
            ('obstacles now', self.obstacles_now),
        ] + self.bin_steps(name, x, y, yaw, grasp_z - self.belt_z, above_z)
        return self.run_steps(name, steps)

    def catch_one(self, track, catch_y, catch_t):
        """Catch one tracked object and place it, with its metrics. Return the failed step."""
        name = track['class']
        now = self.sim_seconds()
        x, y = self.predict(track, now)
        # Start its CSV row: where the tracker says it is, and the catch point.
        self.metrics.start(name, x, y, now)
        self.metrics.goal(track['x'], catch_y)
        failed = self.catch_and_place(track, catch_y, catch_t)
        self.metrics.finish(failed)
        if failed:
            self.get_logger().error(f'{name}: failed at "{failed}".')
            if failed == 'check the grip':
                self.grip(MAX_WIDTH)  # empty: open again for the next object
        else:
            self.get_logger().info(f'{name}: in its bin.')
        return failed

    def catch_all(self):
        """
        Sort the belt: catch the object furthest downstream, until all are done.

        One the arm cannot reach before the pick zone's end rides past as missed.
        """
        # A stopped run may have left the gripper closed.
        self.grip(MAX_WIDTH)
        self.grip_lag = self.calibrate_grip()

        # MoveIt may still be connecting: retry the first move for up to 10 s.
        for _ in range(10):
            if self.move_to(*self.wait, 0.0, self.free):
                break
            time.sleep(1.0)
        self.metrics.begin()
        self.set_belt(self.belt_speed)

        # For the idle timeout: when a new object was last seen.
        last_new = self.sim_seconds()
        seen = set()
        total = len(self.metrics.truth)
        while rclpy.ok() and len(self.done) < total:
            if not self.read_tracks():
                self.get_logger().error('No tracks. Is the tracker running?')
                break
            now = self.sim_seconds()
            ids = {t['id'] for t in self.tracks}
            if ids - seen:
                last_new = now
            seen |= ids

            # Objects let past are gone once they are off the belt.
            self.passing = [t for t in self.passing
                            if self.predict(t, now)[1] > self.belt_end_y]

            # Too late to reach anywhere in the pick zone: it rides past.
            # Blocked by a neighbour before: too close. Otherwise: missed.
            for track in list(self.tracks):
                if self.catch_point(track, now) is None:
                    blocked = track['id'] in self.blocked
                    self.let_pass(track, now, 'too close' if blocked else 'missed')

            if not self.tracks:
                # Nothing to catch now: wait over the start of the pick zone.
                if not self.move_wait():
                    self.get_logger().warning('Could not reach the waiting pose; trying again.')
                if now - last_new > self.idle_timeout:
                    self.get_logger().warning('Nothing new on the belt.')
                    break
                continue

            # From furthest downstream (lowest y), the first the arm can grip without a collision.
            chosen = None
            for track in sorted(self.tracks, key=lambda t: self.predict(t, now)[1]):
                catch_y, catch_t = self.catch_point(track, now)
                others = [t for t in self.tracks if t is not track] + self.passing
                if self.can_grip(track, catch_y, catch_t, others):
                    chosen = (track, catch_y, catch_t)
                    break
                self.blocked.add(track['id'])

            # All blocked now: wait, then look again.
            if chosen is None:
                if not self.move_wait():
                    self.get_logger().warning('Could not reach the waiting pose; trying again.')
                continue

            track, catch_y, catch_t = chosen
            self.others = [t for t in self.tracks if t is not track] + self.passing
            self.mark_done(track)
            failed = self.catch_one(track, catch_y, catch_t)
            if failed and failed not in EARLY_STEPS:
                break  # failed while holding it: stop the run
        self.set_belt(0.0)


def main():
    """Start the node, sort the belt, then measure the rest and stop."""
    rclpy.init()
    node = PickPlace()
    try:
        node.catch_all()
        # Rows for the objects never picked, and the last objects' final places.
        node.metrics.finish_rest()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    node.moveit.shutdown()
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
