"""
Sort the waste objects on the moving belt into their bins.

Reads the tracked objects, picks a catch point for each, catches it on time and drops it
in its bin. The catch point is where on the belt the gripper meets the object.
The helpers do the details: catch_planner (where and when), motion (the arm),
gripper (the fingers), scene (what to avoid), metrics (measuring), sim_clock (sim time).

Subscribes:
    /tracks (vision_msgs/Detection3DArray): the tracked objects.
Publishes:
    /model/conveyor/link/base_link/track_cmd_vel (std_msgs/Float64): the belt's speed.
    /tracks/done (std_msgs/String): the id of an object caught or missed.
"""

import math
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.time import Time
from rclpy.wait_for_message import wait_for_message
from sorter_control.helpers.catch_planner import BELT_DIR, CatchPlanner, TOO_LATE
from sorter_control.helpers.gripper import Gripper, MAX_WIDTH
from sorter_control.helpers.metrics import Metrics, gazebo_positions
from sorter_control.helpers.motion import Arm
from sorter_control.helpers.scene import Scene
from sorter_control.helpers.sim_clock import SimClock
from sorter_control.perception import SIZES
from std_msgs.msg import Float64, String
from vision_msgs.msg import Detection3DArray

# Steps that fail before the object is held: there is nothing to let go.
EARLY_STEPS = ('above the catch point', 'down on time', 'check the grip')


class PickPlace(Node):
    """Sort the objects on the belt into their bins."""

    def __init__(self):
        """Read the parameters and start the helpers."""
        # use_sim_time: the node runs on Gazebo's clock, not the PC's clock.
        super().__init__('pick_place', parameter_overrides=[
            Parameter('use_sim_time', value=True)])

        # The run: belt speed (0.1 m/s is the baseline, a normal belt ~10 years ago),
        # its label and its files.
        self.belt_speed = self.declare_parameter('belt_speed', 0.1).value
        self.declare_parameter('run', '')
        self.declare_parameter('results', '~/.ros/sorter_results.csv')
        self.declare_parameter('record', '~/.ros/sorter_objects.json')
        # How Gazebo moves the fingers (sim.launch.xml and controllers.yaml), for the metric.
        kp = self.declare_parameter('kp', 0.1).value
        update_rate = self.declare_parameter('update_rate', 100).value

        # The cell's layout, from config/cell.yaml. No defaults: one place for all nodes.
        self.belt_z = self.declare_parameter('belt_z', Parameter.Type.DOUBLE).value
        self.belt_end_y = self.declare_parameter('belt_end_y', Parameter.Type.DOUBLE).value
        belt_x = self.declare_parameter('belt_x', Parameter.Type.DOUBLE).value
        belt_width = self.declare_parameter('belt_width', Parameter.Type.DOUBLE).value
        belt_topic = self.declare_parameter('belt_topic', Parameter.Type.STRING).value
        self.bin_top = self.declare_parameter('bin_top', Parameter.Type.DOUBLE).value
        bin_half = self.declare_parameter('bin_half', Parameter.Type.DOUBLE).value
        self.bins = {name: tuple(self.declare_parameter(
            f'bins.{name}', Parameter.Type.DOUBLE_ARRAY).value) for name in SIZES}

        # Tuning values: everything the sorting behaviour depends on.
        # Distances (m): heights over the bin, the object and the belt, the squeeze,
        # the waiting pose, and how far before the belt's end the pick zone stops.
        self.release_above = self.declare_parameter('release_above', 0.15).value
        catch_above = self.declare_parameter('catch_above', 0.05).value
        grip_depth = self.declare_parameter('grip_depth', 0.04).value
        self.belt_clearance = self.declare_parameter('belt_clearance', 0.01).value
        self.squeeze = self.declare_parameter('squeeze', 0.01).value
        wait_y = self.declare_parameter('wait_y', -0.30).value
        wait_z = self.declare_parameter('wait_z', 0.65).value
        wait = (belt_x, wait_y, wait_z)
        end_margin = self.declare_parameter('end_margin', 0.10).value
        # Times (s). The gripper closes in close_time; the lift takes about lift_time.
        self.close_time = self.declare_parameter('close_time', 0.3).value
        lift_time = self.declare_parameter('lift_time', 2.0).value
        self.idle_timeout = self.declare_parameter('idle_timeout', 60.0).value

        # The helpers.
        self.sim_clock = SimClock(self)
        self.gripper = Gripper(self, self.sim_clock, self.close_time, self.squeeze,
                               kp, update_rate)
        self.arm = Arm(self, self.sim_clock, wait)
        # The planning scene is MoveIt's model of the world that every move avoids.
        # The belt and bins go in now; the objects are added per catch.
        self.scene = Scene(self.arm.moveit)
        self.scene.add_obstacles(self.bins, bin_half, self.bin_top, belt_x, self.belt_z,
                                 belt_width, self.belt_end_y)
        self.planner = CatchPlanner(
            self.arm, self.scene, self.sim_clock,
            belt_speed=self.belt_speed, belt_z=self.belt_z,
            belt_clearance=self.belt_clearance, grip_depth=grip_depth,
            catch_above=catch_above, close_time=self.close_time,
            lift_time=lift_time,
            pick_start=wait[1], pick_end=self.belt_end_y + end_margin,
            largest_half=max(max(size[:2]) for size in SIZES.values()) / 2)
        # One CSV row per object.
        self.metrics = Metrics(
            self.sim_clock, self.get_parameter('results').value,
            self.get_parameter('record').value,
            self.get_parameter('run').value, self.bins, bin_half,
            self.belt_z, self.bin_top, belt_velocity=BELT_DIR * self.belt_speed)

        # Objects let past (missed or too close): still on the belt, in the way.
        self.passing = []

        # Ids the arm could not grip without a collision.
        self.blocked = set()

        # The topic that sets the belt's speed.
        self.belt = self.create_publisher(Float64, belt_topic, 10)

        # The tracked objects, and the ids already caught or missed.
        self.tracks = []
        self.done = set()
        self.done_pub = self.create_publisher(String, '/tracks/done', 10)

    def set_belt(self, speed):
        """Run the belt at speed (m/s); 0 stops it."""
        # A message sent before the bridge connects is lost: wait for it first.
        while self.belt.get_subscription_count() == 0:
            time.sleep(0.1)
        self.belt.publish(Float64(data=BELT_DIR * speed))

    def read_tracks(self):
        """
        Fill self.tracks from the tracker, leaving out objects already done.

        Waits for a message from after now. False if the tracker sends nothing in 10 s.
        """
        now = self.sim_clock.now()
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
        self.metrics.start(track['class'], *self.planner.predict(track, now), now)
        self.metrics.finish(reason)
        self.get_logger().warning(f"{track['class']}: {reason}.")

    def bin_steps(self, name, x, y, yaw, hang, lift_z):
        """Return the steps from the gripped object to its release above its bin."""
        # Release height: the object's bottom release_above over the bin walls.
        bin_x, bin_y = self.bins[name]
        release_z = self.bin_top + self.release_above + hang

        # Keep the wrist still: the gripper turns only as much as the base.
        arm_y = self.arm.arm_y
        bin_yaw = yaw + math.atan2(bin_y - arm_y, bin_x) - math.atan2(y - arm_y, x)
        bin_pose = (bin_x, bin_y, release_z, bin_yaw)
        # Each step: its name for the log, and the function that does it.
        return [
            ('lift and to the bin',
             lambda: self.arm.lift_to_bin(x, y, lift_z, yaw, bin_pose)),
            ('open above the bin', self.gripper.release),
            ('detach', self.scene.detach),
        ]

    def run_steps(self, name, steps):
        """Run the steps in order. Return the first that failed, or None."""
        for step, move in steps:
            self.get_logger().info(f'{name}: {step}')
            # Only False is a failure: a step that returns nothing just ran.
            if move() is False:
                return step
        return None

    def catch_and_place(self, track, catch_y, catch_t):
        """
        Catch one object at (its x, catch_y) at sim time catch_t, and place it in its bin.

        Return the step that failed, or None if all worked.
        """
        name, x, y = track['class'], track['x'], catch_y
        # Close squeeze narrower than the object, so the fingers press on it.
        width = self.planner.across(track)
        close_width = width - self.squeeze

        yaw = self.arm.grasp_yaw()

        # Heights: down at the grip, and above the objects while waiting and lifting.
        grasp_z = self.planner.grasp_z(track)
        above_z = self.planner.approach_z(track, catch_y, catch_t)
        # The held object as a box for the planning scene while it is carried,
        # starting belt_clearance above the belt.
        held_size = (track['length'], track['width'],
                     track['top_z'] - self.belt_z - self.belt_clearance)
        held_centre = (x, y, (track['top_z'] + self.belt_z + self.belt_clearance) / 2)

        # Closing from fully open takes close_time; the fingers touch the object part of the way.
        # So the move down ends, and the fingers start to close, touch seconds before catch_t.
        touch = (MAX_WIDTH - width) / (MAX_WIDTH - close_width) * self.close_time
        moving = bool(self.planner.belt_speed)
        # The real fingers touch this much later than the command. Only the metric uses it.
        grip_lag = self.gripper.lag(width, close_width)

        # Each step: its name for the log, and the function that does it. They run in order.
        steps = [
            ('above the catch point',
             lambda: self.arm.move_to(x, y, above_z, yaw, self.arm.free)),
            # Read Gazebo now, so the read does not delay the grip.
            ('measure the object',
             lambda: self.metrics.expect(catch_t)),
            # Moving belt: start the move down so it ends as the fingers start to close, and
            # return at once, without waiting for MoveIt to report it done.
            # Stopped belt: the object waits, so the arm goes down and waits for the move.
            ('down on time',
             lambda: self.arm.move_to(x, y, grasp_z, yaw, self.arm.line,
                                      finish_at=catch_t - touch, wait=False)
             if moving else self.arm.move_to(x, y, grasp_z, yaw, self.arm.line)),
            # Close at the planned moment by the clock. Late: close at once.
            ('wait for the object',
             lambda: self.sim_clock.wait_until(catch_t - touch) or True),
            # The grip error: the gripper against the object's centre when the fingers touch it.
            ('measure',
             lambda: self.metrics.grasp(self.arm.grasp_point(),
                                        self.sim_clock.seconds() + touch + grip_lag)),
            ('close', lambda: self.gripper.grip(close_width)),
            # The fingers have closed: now wait for MoveIt to report the move down done.
            ('down done', lambda: self.arm.wait_move() if moving else True),
            ('check the grip', lambda: self.gripper.held(close_width)),
            # MoveIt now carries the object with the gripper, so moves keep it clear of things.
            ('attach',
             lambda: self.scene.attach(held_size, held_centre, track['yaw'])),
            # Held now: the others are obstacles where they are, not swept.
            ('obstacles now', self.planner.obstacles_now),
        ] + self.bin_steps(name, x, y, yaw, grasp_z - self.belt_z, above_z)
        return self.run_steps(name, steps)

    def catch_one(self, track, catch_y, catch_t):
        """Catch one tracked object and place it, with its metrics. Return the failed step."""
        name = track['class']
        now = self.sim_clock.seconds()
        x, y = self.planner.predict(track, now)
        # Start its CSV row: where the tracker says it is, and the catch point.
        self.metrics.start(name, x, y, now)
        self.metrics.goal(track['x'], catch_y)
        failed = self.catch_and_place(track, catch_y, catch_t)
        self.metrics.finish(failed)
        if failed:
            self.get_logger().error(f'{name}: failed at "{failed}".')
            if failed == 'check the grip':
                self.gripper.grip(MAX_WIDTH)  # empty: open again for the next object
        else:
            self.get_logger().info(f'{name}: in its bin.')
        return failed

    def calibrate(self):
        """
        Return t_cal (s) from one practice catch, or None if it failed.

        t_cal is what a catch takes beyond its planned moves, up to the closed fingers: the
        wait until still, planning, the Gazebo read and closing the fingers. Done in the air
        before the belt starts: from a bin to an imaginary glass, the tallest object, standing
        at the start of the pick zone.
        """
        # Start over a bin, as a real catch does.
        bin_x, bin_y = self.bins['plastic']
        self.arm.move_to(bin_x, bin_y, self.bin_top + self.release_above, 0.0, self.arm.free)
        length, width, height = SIZES['glass']
        x, y = self.arm.wait[0], self.planner.pick_start
        start = self.sim_clock.seconds()
        track = {'id': '', 'class': 'glass', 'x': x, 'y': y, 't': start,
                 'top_z': self.belt_z + height, 'length': length, 'width': width, 'yaw': 0.0}
        # The same steps as a real catch, up to the closed fingers.
        # catch_point() plans the lead three rounds; the glass stands still, so y stays.
        for _ in range(3):
            if self.planner.lead(track, y) is None:
                return None
        self.planner.others = []
        self.planner.can_grip(track, y, start)
        above_z = self.planner.approach_z(track, y, start)
        yaw = self.arm.grasp_yaw()
        self.arm.move_to(x, y, above_z, yaw, self.arm.free)
        gazebo_positions()
        # The move down, started at once without waiting: its wait until still and its
        # planning count in t_cal, as in a real catch.
        if not self.arm.move_to(x, y, self.planner.grasp_z(track), yaw, self.arm.line,
                                wait=False):
            return None
        # Close by the clock when the planned move down ends, as a real catch does.
        self.sim_clock.wait_until(self.arm.last_start + self.arm.last_duration)
        self.gripper.grip(self.planner.across(track) - self.squeeze)
        # t_cal = (t_closed - t_start) - t_move
        cal = self.sim_clock.seconds() - start - self.planner.move
        if not self.arm.wait_move():
            return None
        self.gripper.grip(MAX_WIDTH)
        return cal

    def catch_all(self):
        """
        Sort the belt: catch the object furthest downstream, until all are done.

        One the arm cannot reach before the pick zone's end rides past as missed.
        """
        # A stopped run may have left the gripper closed.
        self.gripper.grip(MAX_WIDTH)

        # MoveIt may still be connecting: retry the first move for up to 10 s.
        for _ in range(10):
            if self.arm.move_to(*self.arm.wait, 0.0, self.arm.free):
                break
            time.sleep(1.0)
        # How long a catch takes beyond its plans: catch points get that much time to spare.
        cal = self.calibrate()
        if cal is None:
            self.get_logger().error('The practice catch failed: the catches cannot be timed.')
            return
        self.planner.cal = cal
        self.get_logger().info(f'calibration: t_cal {cal:.3f} s')
        self.metrics.begin()
        self.set_belt(self.belt_speed)

        # For the idle timeout: when there was last something to catch.
        last_seen = self.sim_clock.seconds()
        total = len(self.metrics.truth)
        while rclpy.ok() and len(self.done) < total:
            if not self.read_tracks():
                self.get_logger().error('No tracks. Is the tracker running?')
                break
            now = self.sim_clock.seconds()
            if self.tracks:
                last_seen = now

            # Objects let past are gone once they are off the belt.
            self.passing = [t for t in self.passing
                            if self.planner.predict(t, now)[1] > self.belt_end_y]

            # Clear the boxes from the last catch, which can stand where this object is now.
            self.scene.set_obstacles([])
            # Too late to reach anywhere in the pick zone: it rides past.
            # An earlier check found a neighbour in the way: too close. Otherwise: missed.
            # No plan found now: leave it out of this round, and try again in the next.
            points = {}
            for track in list(self.tracks):
                point = self.planner.catch_point(track, now)
                if point == TOO_LATE:
                    blocked = track['id'] in self.blocked
                    self.let_pass(track, now, 'too close' if blocked else 'missed')
                elif point is not None:
                    points[track['id']] = point

            if not self.tracks:
                # Nothing to catch yet: stay where the arm is (often over a bin, close to the
                # downstream catch points), so it can go straight to the next object.
                if now - last_seen > self.idle_timeout:
                    self.get_logger().warning('Nothing new on the belt.')
                    break
                continue

            # From furthest downstream (lowest y), the first the arm can grip without a collision.
            chosen = None
            ready = [t for t in self.tracks if t['id'] in points]
            for track in sorted(ready, key=lambda t: self.planner.predict(t, now)[1]):
                catch_y, catch_t = points[track['id']]
                self.planner.others = [t for t in self.tracks if t is not track] + self.passing
                if self.planner.can_grip(track, catch_y, catch_t):
                    chosen = (track, catch_y, catch_t)
                    break
                self.blocked.add(track['id'])

            # All blocked now: wait, then look again.
            if chosen is None:
                self.arm.move_wait()
                continue

            track, catch_y, catch_t = chosen
            self.mark_done(track)
            failed = self.catch_one(track, catch_y, catch_t)
            # Failed while holding it (e.g. no lift found): let it go and go on with the
            # next object, so one failure does not end the run. It counts as dropped.
            if failed and failed not in EARLY_STEPS:
                self.gripper.grip(MAX_WIDTH)
                self.scene.detach()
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
    node.arm.moveit.shutdown()
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
