"""
Catch each waste object off the moving belt and place it in its bin.

The camera sees each object at the start of the belt (the see zone).
The tracker node remembers where and when each was seen (/tracks).
From that, where it is now is predicted.
The arm waits over the start of the pick zone, out of the camera's view.
It catches each object where it can meet it in the pick zone (its catch point).
It goes down timed, so the open fingers are down just before the object arrives.
OMPL plans the big moves; Pilz LIN moves straight down and up.
MoveIt's planning scene (scene.py) holds what the arm must not hit.

Subscribes:
    /tracks (vision_msgs/Detection3DArray): the tracker's memory, one per object.

Publishes:
    /model/conveyor/link/base_link/track_cmd_vel (std_msgs/Float64):
        the belt's speed.
    /tracks/done (std_msgs/String): the id of an object caught or missed.

ROS parameters:
    speed (float): MoveIt velocity and acceleration scaling, 0-1.
    belt_speed (float): the belt's speed (m/s).
    run (str): label for this run in the results file.
    results (str): CSV file that metrics.py appends one row per object to.
    record (str): spawner.py's record file: which object is which class.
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
from sorter_control.scene import Scene
from std_msgs.msg import Float64, String
from vision_msgs.msg import Detection3DArray

# Bin centre (x, y) per class, world frame (sorting.world).
BINS = {
    'plastic': (0.7, -1.075),
    'cardboard': (0.7, -0.825),
    'metal': (0.7, -0.575),
    'glass': (0.7, -0.325),
}

# Ready pose (SRDF ready): shoulder_pan, shoulder_lift, elbow, wrist_1-3.
READY = [0.0, -2.1, 2.7, -2.1708, -1.5708, 0.0]

# The arm's base along the belt (m, world frame): the torso's place in torso.xacro.
ARM_Y = -0.7

# Heights, world frame (m).
BELT_Z = 0.4     # belt surface
BIN_TOP = 0.40   # top of the bin walls: level with the belt (sorting.world)

# Move distances (m).
ABOVE = 0.10              # release this far above the bin walls
CATCH_ABOVE = 0.05        # wait and lift this far above the tallest object under the gripper
GRIP_DEPTH = 0.04         # fingertips below the object's top
BELT_CLEARANCE = 0.01     # fingertips never closer to the belt
TIP_BELOW_GRASP = 0.02    # fingertips below grasp_point (gripper.xacro)
RELEASE_CLEARANCE = 0.05  # object bottom above the bin walls at release
SQUEEZE = 0.01            # close this much narrower than the object
HELD_CLEARANCE = 0.01     # held object's box starts this far above belt

# A top this close to square (m) has the same width every 90 degrees.
SQUARE_TOLERANCE = 0.01

# An object is under the gripper this close to the catch point (m): across, along the belt.
# Half the gripper (0.07 across, 0.025 along) plus half the longest object (0.05).
UNDER = (0.12, 0.08)

# Where the grasp point waits between catches (m, world frame): over pick_start.
# The arm stands 0.7 m downstream (torso.xacro), so it cannot reach the camera's view.
WAIT = (0.40, -0.05, 0.65)

# Moving belt. Objects move towards -y: through the see zone, then the pick zone.
# The arm catches each one at its catch point in the pick zone.
BELT_TOPIC = '/model/conveyor/link/base_link/track_cmd_vel'
BELT_DIR = -1.0      # the objects move this way along y
CLOSE_TIME = 0.3     # time the gripper takes to open or close (s); finger limit 0.1 m/s
RELEASE_TIME = 0.15  # wait this long at the bin: fingers about half open, object free (s)

# The arm reports a move done only once settled (in-position check, Kp 0.1): 0.2-0.4 s late.
# So it goes down this much early, and the close waits for the clock (s).
SETTLE_MARGIN = 0.6

IDLE_TIMEOUT = 60.0  # stop if nothing new has come for this long (s)

# Sim time the arm needs for a short move until the fingers touch, at arm speed 1.0:
# Gazebo read ~0.15 s, above the catch point ~1.6 s, down ~0.7 s, closing ~0.3 s.
# Plus ~0.7 s margin. It was 5.0 s, measured at arm speed 0.4.
MIN_LEAD = 3.5

# A longer move to the catch point takes longer (s per m the arm travels).
# At arm speed 1.0, moves of 0.3–0.8 m took 1.5–1.65 s; 1.5 s/m keeps a margin.
LEAD_PER_M = 1.5

# The pick zone along the belt (m), see notes.md, Belt zones.
# Start: 10 cm inside the arm's reach (IK: 0.75 m upstream of the arm, at +0.05).
# At 0.0 the lowest grip sometimes hit the belt with the upper arm.
# End: 10 cm before the belt's end (-1.25), so the object is still fully on the belt.
PICK_START = WAIT[1]
PICK_END = -1.15

# Catch steps that fail before the object is held: the run goes on.
EARLY_STEPS = ('above the catch point', 'down on time', 'check the grip')

# Sim time the lift takes after the grip (Pilz LIN ~1.6 s in the logs), plus margin.
# Other objects are obstacles until then.
LIFT_TIME = 2.0

# Sim time the move down takes before the fingers close (~1.0 s, see MIN_LEAD).
DOWN_TIME = 1.0

# Objects past the belt's downstream end are gone (m).
BELT_END_Y = -1.25

# Fingers within this of the closing command (m): nothing stopped them, an empty grip.
# Seen at 0.1 m/s: empty 2.6–3.7 mm short (lag), held ~10–12 mm (SQUEEZE).
EMPTY_GAP = 0.006


def passes(log, i, width):
    """Return the sim time column i of the finger log passes below width, between two readings."""
    for p, q in zip(log, log[1:]):
        if q[i] <= width < p[i]:
            return p[0] + (q[0] - p[0]) * (p[i] - width) / (p[i] - q[i])


class PickPlace(Node):
    """Sort the objects on the belt into their bins."""

    def __init__(self):
        """Start MoveIt, the gripper and the planning scene."""
        super().__init__('pick_place', parameter_overrides=[
            Parameter('use_sim_time', value=True)])
        # 1.0: no scaling, the arm's own joint limits (teacher, 3 Nov: the arm's default).
        self.declare_parameter('speed', 1.0)
        # 0.1 m/s: the baseline, a normal belt speed ~10 years ago (notes.md).
        self.declare_parameter('belt_speed', 0.1)
        self.declare_parameter('run', '')
        self.declare_parameter('results', '~/.ros/sorter_results.csv')
        self.declare_parameter('record', '~/.ros/sorter_objects.json')
        self.gripper = Gripper(self)

        # The commanded and real finger gap while calibrate_grip() closes.
        self.finger_log = None
        self.create_subscription(JointTrajectoryControllerState,
                                 '/gripper_controller/controller_state', self.on_fingers, 100)

        # Objects let past (missed or too close): still on the belt, in the way.
        self.passing = []

        # Ids passed over because the arm could not grip them without a collision.
        self.blocked = set()

        # The other objects during the current catch: obstacles for its moves.
        self.others = []

        # MoveIt in this process, same config as move_group + moveit_py.yaml.
        config = (MoveItConfigsBuilder('sorter', package_name='sorter_moveit_config')
                  .moveit_cpp(file_path='config/moveit_py.yaml')
                  .to_moveit_configs()
                  .to_dict())
        config['use_sim_time'] = True

        # '/**': the settings go to every node MoveIt starts, so all use sim
        # time from the start (config_dict crashes with sim time).
        params_file = create_params_file_from_dict(config, '/**')
        self.moveit = MoveItPy(node_name='pick_place_moveit',
                               launch_params_filepaths=[params_file])
        self.arm = self.moveit.get_planning_component('arm')

        # No time limit on moves: MoveIt's sim clock can start at 0, which
        # makes the first move look too slow and stops it.
        execution = self.moveit.get_trajectory_execution_manager()
        execution.enable_execution_duration_monitoring(False)

        # Wait for the arm controller. MoveIt's own connections may take
        # longer; catch_all() retries the first move for that.
        ActionClient(self, FollowJointTrajectory,
                     '/joint_trajectory_controller/follow_joint_trajectory'
                     ).wait_for_server()

        # Free moves (OMPL) and straight lines (Pilz LIN), same speed.
        speed = self.get_parameter('speed').value
        self.free = self.plan_params('ompl_rrtc', speed)
        self.line = self.plan_params('pilz_lin', speed)

        # The belt and bins as obstacles; the objects come with each look.
        self.scene = Scene(self.moveit)
        self.scene.add_obstacles(BINS, BELT_Z, BIN_TOP)

        # The wrist's last angle, for turning it as little as possible.
        self.gripper_yaw = 0.0

        # Where the grasp point was last sent: the lead time to the next catch.
        self.gripper_xy = WAIT[:2]

        # The belt and its speed.
        self.belt_speed = self.get_parameter('belt_speed').value
        self.belt = self.create_publisher(Float64, BELT_TOPIC, 10)

        # The tracker's memory, and the ids already caught or missed.
        self.tracks = []
        self.done = set()
        self.done_pub = self.create_publisher(String, '/tracks/done', 10)

        # One CSV row per object: what happened and how well.
        self.metrics = Metrics(
            self, self.get_parameter('results').value,
            self.get_parameter('record').value,
            self.get_parameter('run').value, speed, BINS, BELT_Z, BIN_TOP,
            belt_velocity=BELT_DIR * self.belt_speed)

    def plan_params(self, name, speed):
        """Return planner settings `name` (moveit_py.yaml) at a speed."""
        params = PlanRequestParameters(self.moveit, name)
        params.max_velocity_scaling_factor = speed
        params.max_acceleration_scaling_factor = speed
        return params

    def avoid_tracks(self, tracks, t_from, t_to):
        """
        Make other objects on the belt obstacles for MoveIt, from t_from to t_to (sim time, s).

        Each box covers the strip the object sweeps along the belt in that time.
        Each object counts as a square of its longest side, so its angle does not matter.
        """
        travel = self.belt_speed * (t_to - t_from)
        boxes = []
        for track in tracks:
            x, y = self.predict(track, t_from)
            side = max(track['length'], track['width'])
            height = track['top_z'] - BELT_Z
            boxes.append((
                (side, side + travel, height),
                (x, y + BELT_DIR * travel / 2, BELT_Z + height / 2),
                0.0))
        self.scene.set_obstacles(boxes)

    def obstacles_now(self):
        """Make the other objects obstacles where they are now, for the moves while holding."""
        now = self.sim_seconds()
        self.avoid_tracks(self.others, now, now)
        return True

    def wait_until_still(self, timeout=0.5):
        """
        Wait until the arm stands still: its joint speeds near zero.

        MoveIt plans from the latest joint states. If they still show the
        last move, the plan starts where the arm no longer is.
        Only the arm counts: the fingers may still be opening (release()).
        MoveIt's own wait_for_current_robot_state() cannot take sim time from Python.
        """
        end = time.time() + timeout
        while time.time() < end:
            ok, msg = wait_for_message(
                JointState, self, '/joint_states', time_to_wait=1.0)
            arm = [abs(v) for n, v in zip(msg.name, msg.velocity)
                   if n not in FINGER_JOINTS] if ok else []
            if arm and max(arm) < 0.01:
                return

    def execute(self, params, finish_at=None, tries=3):
        """
        Plan to the set goal and run it. Return True on success.

        OMPL is random and now and then returns a path that MoveIt's final
        check rejects (for example the held object grazing another object
        on the belt), so a failed plan is tried again, up to `tries` times.
        With finish_at (sim time, s), start late enough that the move ends
        then: to meet an object on the moving belt. The move is done when
        the arm controller says so (in_position, controllers).
        """
        self.wait_until_still()
        plan = self.plan(params, tries)
        if plan is None:
            return False
        if finish_at is not None and not self.wait_until(
                finish_at - plan.trajectory.duration):
            self.get_logger().error('Too late to meet the object.')
            return False
        if not self.moveit.execute(plan.trajectory, controllers=[]):
            self.get_logger().error('The controller did not finish the move.')
            return False
        return True

    def plan(self, params, tries=3):
        """Plan from the set start to the set goal. Return the plan, or None; see execute()."""
        for _ in range(tries):
            plan = self.arm.plan(single_plan_parameters=params)
            if plan:
                return plan
        self.get_logger().error('Planning found no path.')
        return None

    def lift_to_bin(self, x, y, lift_z, yaw, bin_pose):
        """
        Lift straight up from the grip, then go to the bin: one motion without a stop.

        Both moves are planned first: the lift (Pilz LIN), then the bin move (OMPL) from its end.
        Joined into one execution, the arm does not stop, settle and plan in between.
        bin_pose: (x, y, z, yaw) of the grasp point over the bin.
        """
        lift = self.ik_state(x, y, lift_z, yaw)
        drop = self.ik_state(*bin_pose)
        if lift is None or drop is None:
            self.get_logger().error('No IK solution for the lift or over the bin.')
            return False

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

        # The bin move's points after the lift's, its times shifted to follow on.
        joined = up.trajectory.get_robot_trajectory_msg()
        points = joined.joint_trajectory.points
        shift = Duration.from_msg(points[-1].time_from_start).nanoseconds
        for point in over.trajectory.get_robot_trajectory_msg().joint_trajectory.points[1:]:
            t = Duration.from_msg(point.time_from_start).nanoseconds + shift
            point.time_from_start = Duration(nanoseconds=t).to_msg()
            points.append(point)

        # Each part keeps its own timing: the lift stays as gentle as Pilz plans it.
        # Retimed as one path, the lift started 2-3x harder and objects slipped out.
        moves = up.trajectory
        moves.set_robot_trajectory_msg(lift, joined)
        if not self.moveit.execute(moves, controllers=[]):
            self.get_logger().error('The controller did not finish the move.')
            return False
        self.gripper_yaw = bin_pose[3]
        self.gripper_xy = bin_pose[:2]
        return True

    def move_wait(self):
        """Move to the waiting pose over the start of the pick zone."""
        return self.move_to(*WAIT, 0.0, self.free)

    def ik_state(self, x, y, z, yaw):
        """
        Return the arm's state with the grasp point at (x, y, z), pointing down; None if no IK.

        The wrist turns yaw (rad) around world z, so the fingers close across the object.
        IK starts from the ready pose turned towards the target, so the arm keeps one shape.
        The last wrist joint starts where it is now, so it does not spin a full turn.
        """
        goal = Pose()
        goal.position.x = x
        goal.position.y = y
        goal.position.z = z

        # Half a turn around x (pointing down), then yaw around z.
        # w must be 0: a new Pose has w = 1 by default.
        goal.orientation.x = math.cos(yaw / 2)
        goal.orientation.y = math.sin(yaw / 2)
        goal.orientation.w = 0.0

        seed = list(READY)
        seed[0] = math.atan2(y - ARM_Y, x)
        with self.moveit.get_planning_scene_monitor().read_only() as scene:
            seed[5] = scene.current_state.get_joint_group_positions('arm')[5]
        state = RobotState(self.moveit.get_robot_model())
        state.set_joint_group_positions('arm', np.array(seed))
        if not state.set_from_ik('arm', goal, 'grasp_point', 1.0):
            return None
        state.update()
        return state

    def move_to(self, x, y, z, yaw, params, finish_at=None):
        """
        Move the grasp point to (x, y, z), pointing down (see ik_state).

        With finish_at (sim time, s) the move ends then (see execute).
        """
        state = self.ik_state(x, y, z, yaw)
        if state is None:
            self.get_logger().error(
                f'No IK solution for ({x:.3f}, {y:.3f}, {z:.3f}).')
            return False

        self.arm.set_start_state_to_current_state()
        self.arm.set_goal_state(robot_state=state)
        if not self.execute(params, finish_at):
            return False
        self.gripper_yaw = yaw
        self.gripper_xy = (x, y)
        return True

    def best_yaw(self, yaw, length, width):
        """
        Return the grasp angle nearest the gripper's current angle.

        The gripper is symmetric, so a rectangle gives the same grip every
        180 degrees, and a square or round top every 90 degrees. Of those
        angles, the nearest one turns the wrist the least.
        """
        square = abs(length - width) < SQUARE_TOLERANCE
        period = math.pi / 2 if square else math.pi
        return yaw + period * round((self.gripper_yaw - yaw) / period)

    def grip(self, width):
        """
        Set the gripper's width.

        Called right after a move is done: the arm controller only reports
        done when the arm is still and at the goal (controllers.yaml).
        """
        return self.gripper.set_gripper_width(width, CLOSE_TIME)

    def release(self):
        """
        Open the gripper above the bin, but wait only until the object is free.

        The fingers finish opening while the arm moves on to the next object.
        That saves ~0.3 s per pick over waiting for the full open.
        """
        if not self.gripper.set_gripper_width(MAX_WIDTH, CLOSE_TIME, wait=False):
            return False
        self.wait_until(self.sim_seconds() + RELEASE_TIME)
        return True

    def on_fingers(self, msg):
        """Log the commanded and real finger gap with their sim time, while calibrate_grip() closes."""
        if self.finger_log is not None:
            t = Time.from_msg(msg.header.stamp).nanoseconds / 1e9
            self.finger_log.append(
                (t, sum(msg.reference.positions), sum(msg.feedback.positions)))

    def calibrate_grip(self):
        """
        Measure how far the real fingers trail a close command (s).

        Closes in the air and logs the commanded and real gap from the gripper controller.
        The lag is the time between the two passing `width`, both on the controller's clock.
        """
        width = MAX_WIDTH / 2 + SQUEEZE
        self.finger_log = []
        self.grip(width - SQUEEZE)
        # The real fingers pass width after the command ends: let them settle first.
        self.wait_until(self.sim_seconds() + CLOSE_TIME)
        self.grip(MAX_WIDTH)
        log, self.finger_log = self.finger_log, None
        command, real = (passes(log, i, width) for i in (1, 2))
        self.get_logger().info(f'grip lag {(real - command) * 1000:.0f} ms')
        return real - command

    def held(self, close_width):
        """
        Return True if the fingers hold an object, read after closing.

        Held, the object stops the fingers at about its width.
        Empty, they reach the closing command: it slipped through.
        """
        ok, msg = wait_for_message(
            JointState, self, '/joint_states', time_to_wait=1.0)
        if not ok:
            return True  # no reading: carry on as before
        gap = sum(msg.position[msg.name.index(j)] for j in FINGER_JOINTS)
        self.get_logger().info(
            f'finger gap {gap * 1000:.1f} mm (command {close_width * 1000:.1f} mm)')
        return gap > close_width + EMPTY_GAP

    def grasp_point(self):
        """
        Return where the grasp point really is now, from the joints.

        Read right after a move is done, so it is the pose the arm really
        reached when the controller reported it had arrived.
        """
        with self.moveit.get_planning_scene_monitor().read_only() as scene:
            return scene.current_state.get_pose('grasp_point')

    def sim_now(self):
        """
        Return the current sim time, read straight from /clock.

        The node's own clock only updates while the node spins, which this
        node mostly does not, so it can be far behind. Tries again if no
        clock message comes (for example when Gazebo stutters).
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
        """
        Wait until sim time t (s). Return False if it has already passed.

        The sim runs at most as fast as real time, so sleeping half the
        time left (wall time) never overshoots; near the end it checks
        every 10 ms. Few checks, since each one reads /clock anew.
        """
        left = t - self.sim_seconds()
        if left < 0:
            return False
        while left > 0:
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
        Fill self.tracks from the tracker's memory (/tracks).

        Takes a message from after now, so it holds the latest images.
        Objects already caught or missed are left out.
        False if the tracker sends nothing in 10 s.
        """
        now = self.sim_now()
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
            self.tracks.append({
                'id': det.id, 'class': det.results[0].hypothesis.class_id,
                'x': centre.position.x, 'y': centre.position.y,
                't': Time.from_msg(det.header.stamp).nanoseconds / 1e9,
                'top_z': centre.position.z + size.z / 2,
                'length': size.x, 'width': size.y,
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
        self.metrics.start(track['class'], *self.predict(track, now), now)
        self.metrics.finish(reason)
        self.get_logger().warning(f"{track['class']}: {reason}.")

    def can_grip(self, track, catch_y, catch_t, others):
        """
        Return True if the arm can grip the object without hitting another one.

        The others become boxes while the gripper is near the belt: going down to lift done.
        MoveIt then checks the arm and open gripper at the catch point, down at grip height.
        It uses the real arm and gripper from the URDF, as the planner does.
        The boxes stay in the scene, so the catch's moves are planned around the same ones.
        """
        yaw = self.best_yaw(math.pi / 2, 1.0, 0.0)  # fingers close along x
        state = self.ik_state(track['x'], catch_y, self.grasp_z(track), yaw)
        if state is None:
            return False
        # Fingers wide open, as they go down. A new state has them closed.
        state.set_to_default_values('gripper', 'open')
        state.update()
        self.avoid_tracks(others, catch_t - CLOSE_TIME - DOWN_TIME - SETTLE_MARGIN,
                          catch_t + CLOSE_TIME + LIFT_TIME)
        with self.moveit.get_planning_scene_monitor().read_only() as scene:
            # '' checks the whole robot, fingers too. 'arm' leaves them out.
            return not scene.is_state_colliding(state, '', False)

    def bin_steps(self, name, x, y, yaw, hang, lift_z):
        """
        Return the steps from the gripped object to its release over its bin.

        One motion lifts it to lift_z and goes above the bin, and the gripper opens there.
        No moves down and up: the next move takes the arm away from the bin.
        The object falls ABOVE further; the metrics show if it bounces out.
        """
        # Release height: object bottom RELEASE_CLEARANCE + ABOVE over the bin walls.
        bin_x, bin_y = BINS[name]
        release_z = BIN_TOP + RELEASE_CLEARANCE + hang + ABOVE

        # At the bin the angle does not matter, so keep the wrist still:
        # the gripper turns with the base, as much as the base turns.
        bin_yaw = yaw + math.atan2(bin_y - ARM_Y, bin_x) - math.atan2(y - ARM_Y, x)
        bin_pose = (bin_x, bin_y, release_z, bin_yaw)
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
        return (track['x'],
                track['y'] + BELT_DIR * self.belt_speed * (t - track['t']))

    def arrival(self, track, y):
        """Return the sim time (s) the object's centre reaches y along the belt."""
        return track['t'] + (y - track['y']) / (BELT_DIR * self.belt_speed)

    def across(self, track):
        """Return the object's width across the belt (along x), for the grip."""
        if abs(track['length'] - track['width']) < SQUARE_TOLERANCE:
            return max(track['length'], track['width'])  # square or round
        return (abs(track['length'] * math.cos(track['yaw']))
                + abs(track['width'] * math.sin(track['yaw'])))

    def grasp_z(self, track):
        """Return the grasp point's height for an object: fingertips GRIP_DEPTH below its top."""
        tips_z = max(track['top_z'] - GRIP_DEPTH, BELT_Z + BELT_CLEARANCE)
        return tips_z + TIP_BELOW_GRASP

    def catch_point(self, track, now):
        """
        Return where and when to catch an object: (y, t), or None if too late.

        The arm needs MIN_LEAD for a short move, plus LEAD_PER_M per metre it travels.
        The travel is from where the arm is now to the catch point.
        Where the object is by then is the intercept point.
        Not in the pick zone yet: wait for it at PICK_START.
        Past PICK_END by then: too late, it is missed.
        """
        # The catch point and the lead time depend on each other: a few rounds settle them.
        lead = MIN_LEAD
        for _ in range(3):
            y = min(self.predict(track, now + lead)[1], PICK_START)
            lead = MIN_LEAD + LEAD_PER_M * math.dist(self.gripper_xy, (track['x'], y))
        y = self.predict(track, now + lead)[1]
        if y < PICK_END:
            return None
        y = min(y, PICK_START)
        return y, self.arrival(track, y)

    def approach_z(self, track, catch_y, catch_t):
        """
        Return the grasp point's height above the catch point: where it waits and lifts to.

        CATCH_ABOVE over the tallest object under the gripper, from now until the lift.
        Usually that is the object itself. A taller one let past may slide under first.
        """
        now = self.sim_seconds()
        lifted = catch_t + CLOSE_TIME + LIFT_TIME
        top = track['top_z']
        for other in self.others:
            x, y_now = self.predict(other, now)
            y_end = self.predict(other, lifted)[1]
            # It moves towards -y: under the gripper if it crosses the catch point by then.
            near_x = abs(x - track['x']) < UNDER[0]
            if near_x and y_end - UNDER[1] <= catch_y <= y_now + UNDER[1]:
                top = max(top, other['top_z'])
        return top + CATCH_ABOVE

    def catch_and_place(self, track, catch_y, catch_t):
        """
        Catch one object at its catch point and place it in its bin.

        The catch point is (its x, catch_y); it gets there at sim time catch_t.
        The fingers open across the belt; the arm goes straight down, timed.
        They are down just before the object arrives, and close as it slides in.
        Return the step that failed, or None if all worked.
        """
        name, x, y = track['class'], track['x'], catch_y
        width = self.across(track)
        close_width = width - SQUEEZE

        # The gripper is already fully open: it opened on the way from the bin
        # (or at the start), and every object needs it wide open to slide in.
        open_width = MAX_WIDTH
        yaw = self.best_yaw(math.pi / 2, 1.0, 0.0)  # fingers close along x

        grasp_z = self.grasp_z(track)
        above_z = self.approach_z(track, catch_y, catch_t)
        held_size = (track['length'], track['width'],
                     track['top_z'] - BELT_Z - HELD_CLEARANCE)
        held_centre = (x, y, (track['top_z'] + BELT_Z + HELD_CLEARANCE) / 2)

        # Closing takes CLOSE_TIME and touches the object part of the way,
        # so be down that much before its centre reaches the catch point.
        # SETTLE_MARGIN earlier still: the arm settles, then the close waits for the clock.
        touch = (open_width - width) / (open_width - close_width) * CLOSE_TIME
        down_at = catch_t - touch - SETTLE_MARGIN

        steps = [
            ('above the catch point',
             lambda: self.move_to(x, y, above_z, yaw, self.free)),
            # Where the object will really be when the fingers meet it, read
            # now while there is time, so it does not delay the grip.
            ('measure the object',
             lambda: self.metrics.expect(catch_t)),
            ('down on time',
             lambda: self.move_to(
                 x, y, grasp_z, yaw, self.line, finish_at=down_at)),
            # Close at the planned moment, whenever the arm finished settling.
            # If it settled late, close at once rather than fail.
            ('wait for the object',
             lambda: self.wait_until(catch_t - touch - self.grip_lag) or True),
            ('measure',
             lambda: self.metrics.grasp(self.grasp_point(),
                                        self.sim_seconds() + touch + self.grip_lag)),
            ('close', lambda: self.grip(close_width)),
            ('check the grip', lambda: self.held(close_width)),
            ('attach',
             lambda: self.scene.attach(held_size, held_centre, track['yaw'])),
            # Held now: the others are obstacles where they are now, not swept.
            # The lift goes up and away from them quickly.
            ('obstacles now', self.obstacles_now),
        ] + self.bin_steps(name, x, y, yaw, grasp_z - BELT_Z, above_z)
        return self.run_steps(name, steps)

    def catch_one(self, track, catch_y, catch_t):
        """Catch one tracked object at its catch point and place it. Return the failure."""
        name = track['class']
        now = self.sim_seconds()
        x, y = self.predict(track, now)
        self.metrics.start(name, x, y, now)
        self.metrics.goal(track['x'], catch_y)  # the gripper goes to the catch point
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
        Sort a moving belt: catch each object at its catch point.

        The belt runs all the time.
        After each catch the arm goes straight to the next object.
        It waits over the start of the pick zone only when there is nothing to catch.
        It catches the object furthest downstream, where it can meet it.
        One it cannot reach before the pick zone's end is missed and rides past.
        Stops when every spawned object is caught or missed.
        Also stops when nothing new has come for IDLE_TIMEOUT.
        """
        # A stopped run may have left the gripper closed: every catch needs it open.
        self.grip(MAX_WIDTH)
        self.grip_lag = self.calibrate_grip()

        # MoveIt may still be connecting to the joint states and the
        # controller, so the first move can fail. Retry it for up to 10 s,
        # then start the belt.
        for _ in range(10):
            if self.move_wait():
                break
            time.sleep(1.0)
        self.metrics.begin()
        self.set_belt(self.belt_speed)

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
                            if self.predict(t, now)[1] > BELT_END_Y]

            # Too late to reach anywhere in the pick zone: it rides past.
            # Blocked by a neighbour before: too close. Otherwise: missed.
            for track in list(self.tracks):
                if self.catch_point(track, now) is None:
                    blocked = track['id'] in self.blocked
                    self.let_pass(track, now, 'too close' if blocked else 'missed')

            if not self.tracks:
                # Nothing to catch now: wait over the start of the pick zone.
                if not self.move_wait():
                    self.get_logger().error('Could not reach the waiting pose.')
                    break
                if now - last_new > IDLE_TIMEOUT:
                    self.get_logger().warning('Nothing new on the belt.')
                    break
                continue

            # Pick selection: from furthest downstream, the first the arm can grip freely.
            chosen = None
            for track in sorted(self.tracks, key=lambda t: self.predict(t, now)[1]):
                catch_y, catch_t = self.catch_point(track, now)
                others = [t for t in self.tracks if t is not track] + self.passing
                if self.can_grip(track, catch_y, catch_t, others):
                    chosen = (track, catch_y, catch_t)
                    break
                self.blocked.add(track['id'])

            # All blocked now: wait over the start of the pick zone, then look again.
            if chosen is None:
                if not self.move_wait():
                    self.get_logger().error('Could not reach the waiting pose.')
                    break
                continue

            # Catch it; can_grip() left the others in the scene as obstacles.
            track, catch_y, catch_t = chosen
            self.others = [t for t in self.tracks if t is not track] + self.passing
            self.mark_done(track)
            failed = self.catch_one(track, catch_y, catch_t)
            if failed and failed not in EARLY_STEPS:
                break  # failed while holding it: stop the run
        self.set_belt(0.0)


def main():
    """Start the node, sort the moving belt, and stop."""
    rclpy.init()
    node = PickPlace()
    try:
        node.catch_all()
        node.metrics.finish_rest()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    node.moveit.shutdown()
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
