"""
Pick each waste object off the belt and place it in its bin.

Look once from a waiting pose over the belt, out of the camera's view,
then pick every object in turn, straight from one bin to the next object.
Look again to catch missed ones, until the belt is clear. OMPL plans the
big moves around the belt and bins; Pilz LIN moves straight down and up.

With belt moving, the belt runs all the time instead. The camera sees each
object as it passes (the see area) and the arm catches it at the catch
line under the waiting pose (the pick area): it goes down timed so the
fingers, open across the belt, are down just before the object arrives.

Subscribes:
    /perception/detections (vision_msgs/Detection3DArray): the objects.

Publishes:
    /model/conveyor/link/base_link/track_cmd_vel (std_msgs/Float64):
        the belt's speed, when moving.

ROS parameters:
    speed (float): MoveIt velocity and acceleration scaling, 0-1.
    belt (str): still (pick from a still belt) or moving (catch each
        object while the belt runs).
    belt_speed (float): the belt's speed when moving (m/s).
    run (str): label for this run in the results file.
    results (str): CSV file that metrics.py appends one row per object to.
    record (str): spawner.py's record file: which object is which class.
"""

import math
import time

from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import Pose
from moveit.core.robot_state import RobotState
from moveit.planning import MoveItPy, PlanRequestParameters
from moveit.utils import create_params_file_from_dict
from moveit_configs_utils import MoveItConfigsBuilder
from moveit_msgs.msg import AttachedCollisionObject, CollisionObject
import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.time import Time
from rclpy.wait_for_message import wait_for_message
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive
from sorter_control.gripper import Gripper, MAX_WIDTH
from sorter_control.metrics import Metrics
from std_msgs.msg import Float64
from vision_msgs.msg import Detection3DArray

# Bin centre (x, y) per class, world frame (sorting.world).
BINS = {
    'plastic': (0.7, -0.375),
    'paper': (0.7, -0.125),
    'metal': (0.7, 0.125),
    'glass': (0.7, 0.375),
}

# Ready pose (SRDF ready): shoulder_pan, shoulder_lift, elbow, wrist_1-3.
READY = [0.0, -2.1, 2.7, -2.1708, -1.5708, 0.0]

# Heights, world frame (m).
BELT_Z = 0.4     # belt surface
BIN_TOP = 0.35   # top of the bin walls

# Move distances (m).
ABOVE = 0.10              # stop this far above object or bin
GRIP_DEPTH = 0.04         # fingertips below the object's top
BELT_CLEARANCE = 0.01     # fingertips never closer to the belt
TIP_BELOW_GRASP = 0.02    # fingertips below grasp_point (gripper.xacro)
RELEASE_CLEARANCE = 0.05  # object bottom above the bin walls at release
OPEN_MARGIN = 0.04        # open this much wider than the object
SQUEEZE = 0.01            # close this much narrower than the object
HELD_CLEARANCE = 0.01     # held object's box starts this far above belt

# A top this close to square (m) has the same width every 90 degrees.
SQUARE_TOLERANCE = 0.01

# Looks per run: one per batch, plus re-looks for missed or nudged objects.
MAX_ROUNDS = 3

# Where the grasp point waits between batches (m, world frame): over the
# belt, beyond the objects and out of the camera's view. Checked: no part
# of the arm shows in the camera's belt band, and the pose is collision-free.
WAIT = (0.40, -0.55, 0.65)

# Moving belt. The belt carries the objects towards -y: past the camera
# (the see area), then to the catch line under the waiting pose (the pick
# area), just outside the camera's view.
BELT_TOPIC = '/model/conveyor/link/base_link/track_cmd_vel'
BELT_DIR = -1.0      # the objects move this way along y
CATCH_Y = WAIT[1]    # the catch line (m)
CLOSE_TIME = 1.0     # gripper.py's time to open or close (s)
TRACK_GATE = 0.04    # a detection this close to a prediction is that object (m)
SWEEP = 10.0         # other objects are obstacles where they go in this time (s)
IDLE_TIMEOUT = 60.0  # stop if nothing new has come for this long (s)

# Sim time the arm needs from the waiting pose until the fingers touch:
# above the catch line ~1.6 s, down ~1.0 s, closing ~0.8 s, plus margin.
# 4 s was too short: the first test was too late for one object.
MIN_LEAD = 5.0

# Catch steps that fail before the object is held: the run goes on.
EARLY_STEPS = ('above the catch line', 'down on time')


class PickPlace(Node):
    """Sort the objects on the belt into their bins."""

    def __init__(self):
        """Start MoveIt, the gripper and the planning scene."""
        super().__init__('pick_place', parameter_overrides=[
            Parameter('use_sim_time', value=True)])
        self.declare_parameter('speed', 0.4)
        self.declare_parameter('belt', 'still')
        self.declare_parameter('belt_speed', 0.02)
        self.declare_parameter('run', '')
        self.declare_parameter('results', '~/.ros/sorter_results.csv')
        self.declare_parameter('record', '~/.ros/sorter_objects.json')
        self.gripper = Gripper(self)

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
        # longer; sort_all() retries the first move for that.
        ActionClient(self, FollowJointTrajectory,
                     '/joint_trajectory_controller/follow_joint_trajectory'
                     ).wait_for_server()

        # Free moves (OMPL) and straight lines (Pilz LIN), same speed.
        speed = self.get_parameter('speed').value
        self.free = self.plan_params('ompl_rrtc', speed)
        self.line = self.plan_params('pilz_lin', speed)

        self.add_obstacles()
        self.belt_obstacles = []

        # Where the grasp point was last sent: for picking the nearest
        # object next and for turning the wrist as little as possible.
        self.gripper_xy = WAIT[:2]
        self.gripper_yaw = 0.0

        # Moving belt: its speed, and the objects seen on it so far.
        self.moving = self.get_parameter('belt').value == 'moving'
        self.belt_speed = self.get_parameter('belt_speed').value
        self.belt = self.create_publisher(Float64, BELT_TOPIC, 10)
        self.tracks = []

        # One CSV row per object: what happened and how well.
        self.metrics = Metrics(
            self, self.get_parameter('results').value,
            self.get_parameter('record').value,
            self.get_parameter('run').value, speed, BINS, BELT_Z, BIN_TOP,
            moving=self.moving)

    def plan_params(self, name, speed):
        """Return planner settings `name` (moveit_py.yaml) at a speed."""
        params = PlanRequestParameters(self.moveit, name)
        params.max_velocity_scaling_factor = speed
        params.max_acceleration_scaling_factor = speed
        return params

    def box(self, name, size, centre, yaw=0.0):
        """Return a box CollisionObject in the world frame, turned yaw (rad)."""
        pose = Pose()
        pose.position.x, pose.position.y, pose.position.z = centre
        pose.orientation.z = math.sin(yaw / 2)
        pose.orientation.w = math.cos(yaw / 2)

        box = CollisionObject()
        box.header.frame_id = 'world'
        box.id = name
        box.operation = CollisionObject.ADD
        box.primitives.append(
            SolidPrimitive(type=SolidPrimitive.BOX, dimensions=list(size)))
        box.primitive_poses.append(pose)
        return box

    def add_obstacles(self):
        """
        Add the belt and bins to MoveIt's planning scene as boxes.

        The objects are left out, since the gripper must reach them.
        """
        # Name: (size x, y, z), (centre x, y, z). Belt box: floor to surface.
        boxes = {'belt': ((0.3, 2.5, BELT_Z), (0.4, 0.0, BELT_Z / 2))}
        for name, (x, y) in BINS.items():
            boxes[f'bin_{name}'] = ((0.24, 0.24, BIN_TOP), (x, y, BIN_TOP / 2))

        with self.moveit.get_planning_scene_monitor().read_write() as scene:
            for name, (size, centre) in boxes.items():
                scene.apply_collision_object(self.box(name, size, centre))
            scene.current_state.update()

    def avoid(self, objects):
        """
        Make objects on the belt obstacles in MoveIt's planning scene.

        Replaces the last round's. Each is a box with its measured size,
        place and angle, so MoveIt plans the arm and the held object
        around them.
        """
        boxes = []
        for obj in objects:
            centre, size = obj.bbox.center, obj.bbox.size
            yaw = 2 * math.atan2(centre.orientation.z, centre.orientation.w)
            boxes.append((
                (size.x, size.y, size.z),
                (centre.position.x, centre.position.y, centre.position.z),
                yaw))
        self.set_obstacles(boxes)

    def avoid_tracks(self, tracks):
        """
        Make the other objects on the moving belt obstacles for MoveIt.

        Each box covers where the object is now and where the belt takes
        it in the next SWEEP seconds, so the path stays clear of it for
        the whole pick.
        """
        now, travel = self.sim_seconds(), self.belt_speed * SWEEP
        boxes = []
        for track in tracks:
            x, y = self.predict(track, now)
            side = max(track['length'], track['width'])
            height = track['top_z'] - BELT_Z
            boxes.append((
                (side, side + travel, height),
                (x, y + BELT_DIR * travel / 2, BELT_Z + height / 2),
                0.0))
        self.set_obstacles(boxes)

    def set_obstacles(self, boxes):
        """Replace the belt objects in MoveIt's planning scene with boxes."""
        old, self.belt_obstacles = self.belt_obstacles, []
        with self.moveit.get_planning_scene_monitor().read_write() as scene:
            for name in old:
                scene.apply_collision_object(
                    CollisionObject(id=name, operation=CollisionObject.REMOVE))
            for i, (size, centre, yaw) in enumerate(boxes):
                name = f'belt_object_{i}'
                scene.apply_collision_object(self.box(name, size, centre, yaw))
                self.belt_obstacles.append(name)
            scene.current_state.update()

    def attach(self, size, centre, yaw):
        """
        Attach the grasped object to the gripper in MoveIt's planning scene.

        MoveIt then plans with the object hanging under the gripper and
        keeps it clear of the belt and the bins. The gripper may touch it.
        """
        held = AttachedCollisionObject()
        held.link_name = 'grasp_point'
        held.object = self.box('held_object', size, centre, yaw)
        held.touch_links = ['gripper_base', 'left_finger', 'right_finger']
        with self.moveit.get_planning_scene_monitor().read_write() as scene:
            scene.process_attached_collision_object(held)
            scene.current_state.update()
        return True

    def detach(self):
        """Detach the released object and remove it from the planning scene."""
        # Detaching puts the object back in the world; then remove it there.
        held = AttachedCollisionObject()
        held.link_name = 'grasp_point'
        held.object.id = 'held_object'
        held.object.operation = CollisionObject.REMOVE
        gone = CollisionObject()
        gone.id = 'held_object'
        gone.operation = CollisionObject.REMOVE
        with self.moveit.get_planning_scene_monitor().read_write() as scene:
            scene.process_attached_collision_object(held)
            scene.apply_collision_object(gone)
            scene.current_state.update()
        return True

    def wait_until_still(self, timeout=2.0):
        """
        Wait until the arm stands still: all joint speeds near zero.

        MoveIt plans from the latest joint states. If they still show the
        last move, the plan starts where the arm no longer is.
        """
        end = time.time() + timeout
        while time.time() < end:
            ok, msg = wait_for_message(
                JointState, self, '/joint_states', time_to_wait=1.0)
            if ok and msg.velocity and max(map(abs, msg.velocity)) < 0.01:
                return

    def execute(self, params, finish_at=None):
        """
        Plan to the set goal and run it. Return True on success.

        With finish_at (sim time, s), start late enough that the move ends
        then: to meet an object on the moving belt.
        """
        self.wait_until_still()
        plan = self.arm.plan(single_plan_parameters=params)
        if not plan:
            self.get_logger().error('Planning found no path.')
            return False
        if finish_at is not None and not self.wait_until(
                finish_at - plan.trajectory.duration):
            self.get_logger().error('Too late to meet the object.')
            return False
        if not self.moveit.execute(plan.trajectory, controllers=[]):
            self.get_logger().error('The controller did not finish the move.')
            return False
        return True

    def move_wait(self):
        """Move to the waiting pose over the belt, out of the camera's view."""
        return self.move_to(*WAIT, 0.0, self.free)

    def move_to(self, x, y, z, yaw, params, finish_at=None):
        """
        Move the grasp point to (x, y, z), pointing down.

        The wrist turns yaw (rad) around world z, so the fingers close
        across the object. IK starts from the ready pose turned towards
        the target, so the arm always takes the same shape (elbow up), and
        from the wrist's current angle, so it does not spin a full turn.
        With finish_at (sim time, s) the move ends then (see execute).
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

        # IK from the ready pose, with the base turned towards (x, y) and
        # the last wrist joint where it is now.
        seed = list(READY)
        seed[0] = math.atan2(y, x)
        with self.moveit.get_planning_scene_monitor().read_only() as scene:
            seed[5] = scene.current_state.get_joint_group_positions('arm')[5]
        state = RobotState(self.moveit.get_robot_model())
        state.set_joint_group_positions('arm', np.array(seed))
        if not state.set_from_ik('arm', goal, 'grasp_point', 1.0):
            self.get_logger().error(
                f'No IK solution for ({x:.3f}, {y:.3f}, {z:.3f}).')
            return False
        state.update()

        self.arm.set_start_state_to_current_state()
        self.arm.set_goal_state(robot_state=state)
        if not self.execute(params, finish_at):
            return False
        self.gripper_xy, self.gripper_yaw = (x, y), yaw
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
        """Wait until the arm is still, then set the gripper's width."""
        self.wait_until_still()
        return self.gripper.set_gripper_width(width)

    def grasp_point(self):
        """Return where the grasp point really is now, from the joints."""
        self.wait_until_still()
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

    def look(self):
        """
        Return the objects, from an image taken after now.

        Older images may show the arm. None if nothing comes in 10 s.
        """
        now = self.sim_now()
        while rclpy.ok():
            ok, msg = wait_for_message(
                Detection3DArray, self, '/perception/detections', time_to_wait=10.0)
            if not ok:
                return None
            if Time.from_msg(msg.header.stamp) > now:
                return msg.detections
        return None

    def pick_and_place(self, name, x, y, top_z, length, width, yaw):
        """
        Pick one object and place it in its bin.

        Return the step that failed, or None if all worked.
        """
        # Grip height, and how far the object hangs below the grasp point.
        tips_z = max(top_z - GRIP_DEPTH, BELT_Z + BELT_CLEARANCE)
        grasp_z = tips_z + TIP_BELOW_GRASP
        hang = grasp_z - BELT_Z

        # The held object as a box for MoveIt, from just above the belt to
        # its top, so it does not touch the belt when the lift starts.
        held_size = (length, width, top_z - BELT_Z - HELD_CLEARANCE)
        held_centre = (x, y, (top_z + BELT_Z + HELD_CLEARANCE) / 2)

        steps = [
            ('above the object',
             lambda: self.move_to(x, y, top_z + ABOVE, yaw, self.free)),
            ('open', lambda: self.grip(min(width + OPEN_MARGIN, MAX_WIDTH))),
            ('down', lambda: self.move_to(x, y, grasp_z, yaw, self.line)),
            ('measure', lambda: self.metrics.grasp(self.grasp_point())),
            ('close', lambda: self.grip(width - SQUEEZE)),
            ('attach', lambda: self.attach(held_size, held_centre, yaw)),
            ('lift', lambda: self.move_to(x, y, top_z + ABOVE, yaw, self.line)),
        ] + self.bin_steps(name, x, y, yaw, hang)
        return self.run_steps(name, steps)

    def bin_steps(self, name, x, y, yaw, hang):
        """Return the steps from the lifted object to back up from its bin."""
        # Release height: object bottom just above the bin walls.
        bin_x, bin_y = BINS[name]
        release_z = BIN_TOP + RELEASE_CLEARANCE + hang

        # At the bin the angle does not matter, so keep the wrist still:
        # the gripper turns with the base, as much as the base turns.
        bin_yaw = yaw + math.atan2(bin_y, bin_x) - math.atan2(y, x)
        return [
            ('above the bin',
             lambda: self.move_to(
                 bin_x, bin_y, release_z + ABOVE, bin_yaw, self.free)),
            ('lower',
             lambda: self.move_to(bin_x, bin_y, release_z, bin_yaw, self.line)),
            ('open in the bin', lambda: self.grip(MAX_WIDTH)),
            ('detach', self.detach),
            ('up from the bin',
             lambda: self.move_to(
                 bin_x, bin_y, release_z + ABOVE, bin_yaw, self.line)),
        ]

    def run_steps(self, name, steps):
        """Run the steps in order. Return the first that failed, or None."""
        for step, move in steps:
            self.get_logger().info(f'{name}: {step}')
            if not move():
                return step
        return None

    def where_now(self, obj):
        """
        Return where a seen object is now: (x, y) in the world frame.

        On a still belt that is where the camera saw it. On a moving belt,
        add the belt's speed times the time since the image was taken.
        """
        centre = obj.bbox.center.position
        return centre.x, centre.y

    def predict(self, track, t):
        """Return where a tracked object is at sim time t (s): (x, y)."""
        return (track['x'],
                track['y'] + BELT_DIR * self.belt_speed * (t - track['t']))

    def arrival(self, track):
        """Return the sim time (s) the object's centre reaches the catch line."""
        return track['t'] + (CATCH_Y - track['y']) / (BELT_DIR * self.belt_speed)

    def update_tracks(self, detections):
        """
        Match new detections to the objects already being tracked.

        A detection close to where a tracked object of the same class
        should be by now is that object: its seen place and time are
        updated. Any other known detection is a new object. Unknown ones
        (the arm, or objects in the bins) are left out.
        """
        for det in detections:
            name = det.results[0].hypothesis.class_id
            if name not in BINS:
                continue
            centre, size = det.bbox.center, det.bbox.size
            seen = Time.from_msg(det.header.stamp).nanoseconds / 1e9
            new = {
                'class': name, 'x': centre.position.x,
                'y': centre.position.y, 't': seen,
                'top_z': centre.position.z + size.z / 2,
                'length': size.x, 'width': size.y,
                'yaw': 2 * math.atan2(centre.orientation.z, centre.orientation.w),
                'done': False}
            same = [track for track in self.tracks
                    if not track['done'] and track['class'] == name
                    and math.dist(self.predict(track, seen),
                                  (new['x'], new['y'])) < TRACK_GATE]
            if same:
                same[0].update(new)
            else:
                self.tracks.append(new)

    def across(self, track):
        """Return the object's width across the belt (along x), for the grip."""
        if abs(track['length'] - track['width']) < SQUARE_TOLERANCE:
            return max(track['length'], track['width'])  # square or round
        return (abs(track['length'] * math.cos(track['yaw']))
                + abs(track['width'] * math.sin(track['yaw'])))

    def sort_one(self, obj):
        """Pick one seen object and place it in its bin. Return the failure."""
        name = obj.results[0].hypothesis.class_id
        x, y = self.where_now(obj)
        centre = obj.bbox.center
        top_z = centre.position.z + obj.bbox.size.z / 2
        yaw = self.best_yaw(
            2 * math.atan2(centre.orientation.z, centre.orientation.w),
            obj.bbox.size.x, obj.bbox.size.y)

        self.metrics.start(name, x, y)
        failed = self.pick_and_place(
            name, x, y, top_z, obj.bbox.size.x, obj.bbox.size.y, yaw)
        self.metrics.finish(failed)
        if failed:
            self.get_logger().error(f'{name}: failed at "{failed}".')
        else:
            self.get_logger().info(f'{name}: in its bin.')
        return failed

    def sort_all(self):
        """
        Sort the belt: look once, then pick every object in turn.

        The arm goes straight from one bin to the next object. It waits over
        the belt, out of the camera's view, only to look: at the start and
        when a batch is done, to catch objects that were missed or nudged.
        At most MAX_ROUNDS looks.
        """
        # MoveIt may still be connecting to the joint states and the
        # controller, so the first move can fail. Retry it for up to 10 s.
        for _ in range(10):
            if self.move_wait():
                break
            time.sleep(1.0)
        self.metrics.begin()

        for _ in range(MAX_ROUNDS):
            # Look from the waiting pose, out of the camera's view.
            if not self.move_wait():
                self.get_logger().error('Could not reach the waiting pose.')
                return
            objects = self.look()
            if objects is None:
                self.get_logger().error('No detections. Is perception running?')
                return

            # Unknown objects (colour and size do not fit one class) are not
            # picked. When only they are left, log them and stop.
            known = [o for o in objects
                     if o.results[0].hypothesis.class_id in BINS]
            if not known:
                for obj in objects:
                    x, y = self.where_now(obj)
                    self.metrics.start('unknown', x, y)
                    self.metrics.finish('unknown class')
                self.get_logger().info(
                    f'The belt is clear. Left as unknown: {len(objects)}.')
                return

            # Pick them all from this one look, the nearest one next. The
            # objects still on the belt are obstacles for each pick.
            left = list(objects)
            while known:
                obj = min(known, key=lambda o: math.dist(
                    self.where_now(o), self.gripper_xy))
                known.remove(obj)
                left.remove(obj)
                self.avoid(left)
                if self.sort_one(obj):
                    return
        self.get_logger().warning(f'Stopped after {MAX_ROUNDS} looks.')

    def catch_and_place(self, track):
        """
        Catch one object at the catch line and place it in its bin.

        The fingers open across the belt, and the arm goes straight down
        timed so they are down just before the object arrives; they close
        on it as it slides in between them. Return the step that failed,
        or None if all worked.
        """
        name, x, y = track['class'], track['x'], CATCH_Y
        width = self.across(track)
        close_width = width - SQUEEZE

        # The gripper is already fully open: it opened in the bin (or at
        # the start), and every object needs it wide open to slide in.
        open_width = MAX_WIDTH
        yaw = self.best_yaw(math.pi / 2, 1.0, 0.0)  # fingers close along x

        tips_z = max(track['top_z'] - GRIP_DEPTH, BELT_Z + BELT_CLEARANCE)
        grasp_z = tips_z + TIP_BELOW_GRASP
        held_size = (track['length'], track['width'],
                     track['top_z'] - BELT_Z - HELD_CLEARANCE)
        held_centre = (x, y, (track['top_z'] + BELT_Z + HELD_CLEARANCE) / 2)

        # Closing takes CLOSE_TIME and touches the object part of the way,
        # so be down that much before its centre reaches the line.
        touch = (open_width - width) / (open_width - close_width) * CLOSE_TIME
        down_at = self.arrival(track) - touch

        steps = [
            ('above the catch line',
             lambda: self.move_to(x, y, track['top_z'] + ABOVE, yaw, self.free)),
            ('down on time',
             lambda: self.move_to(
                 x, y, grasp_z, yaw, self.line, finish_at=down_at)),
            ('close', lambda: self.grip(close_width)),
            ('measure', lambda: self.metrics.grasp(self.grasp_point())),
            ('attach',
             lambda: self.attach(held_size, held_centre, track['yaw'])),
            ('lift',
             lambda: self.move_to(x, y, track['top_z'] + ABOVE, yaw, self.line)),
        ] + self.bin_steps(name, x, y, yaw, grasp_z - BELT_Z)
        return self.run_steps(name, steps)

    def catch_one(self, track):
        """Catch one tracked object and place it. Return the failure."""
        name = track['class']
        x, y = self.predict(track, self.sim_seconds())
        self.metrics.start(name, x, y)
        self.metrics.goal(track['x'], CATCH_Y)  # the gripper goes to the line
        failed = self.catch_and_place(track)
        self.metrics.finish(failed)
        if failed:
            self.get_logger().error(f'{name}: failed at "{failed}".')
        else:
            self.get_logger().info(f'{name}: in its bin.')
        return failed

    def catch_all(self):
        """
        Sort a moving belt: catch each object at the catch line.

        The belt runs all the time. From the waiting pose the arm looks,
        updates the tracks, and catches the object that reaches the line
        first. One that comes too soon to reach in time is missed and rides
        past. Stops when every spawned object is caught or missed, or when
        nothing new has come for IDLE_TIMEOUT.
        """
        # MoveIt may still be connecting, so retry the first move (as
        # sort_all), then start the belt.
        for _ in range(10):
            if self.move_wait():
                break
            time.sleep(1.0)
        self.metrics.begin()
        self.set_belt(self.belt_speed)

        last_new = self.sim_seconds()
        total = len(self.metrics.truth)
        while rclpy.ok() and sum(t['done'] for t in self.tracks) < total:
            if not self.move_wait():
                self.get_logger().error('Could not reach the waiting pose.')
                break
            objects = self.look()
            if objects is None:
                self.get_logger().error('No detections. Is perception running?')
                break
            count = len(self.tracks)
            self.update_tracks(objects)
            now = self.sim_seconds()
            if len(self.tracks) > count:
                last_new = now

            # Too close to reach in time: missed, it rides past.
            for track in self.tracks:
                if not track['done'] and self.arrival(track) < now + MIN_LEAD:
                    track['done'] = True
                    self.metrics.start(track['class'], *self.predict(track, now))
                    self.metrics.finish('missed')
                    self.get_logger().warning(f"{track['class']}: missed.")

            coming = [t for t in self.tracks if not t['done']]
            if not coming:
                if now - last_new > IDLE_TIMEOUT:
                    self.get_logger().warning('Nothing new on the belt.')
                    break
                continue

            # The first to reach the line; the others are obstacles.
            track = min(coming, key=self.arrival)
            track['done'] = True
            coming.remove(track)
            self.avoid_tracks(coming)
            failed = self.catch_one(track)
            if failed and failed not in EARLY_STEPS:
                break  # failed while holding it: stop, as on a still belt
        self.set_belt(0.0)


def main():
    """Start the node, sort the belt (still or moving), and stop."""
    rclpy.init()
    node = PickPlace()
    try:
        if node.moving:
            node.catch_all()
        else:
            node.sort_all()
        node.metrics.finish_rest()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    node.moveit.shutdown()
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
