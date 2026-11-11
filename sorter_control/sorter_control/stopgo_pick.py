"""
Sort the waste objects from a belt that stops and starts.

The belt runs until BATCH objects are in the pick zone, or the first nears its end.
It ramps down to a stop, the arm sorts every object in the zone, and it ramps up again.
Needs stopgo_tracker, whose tracks stay right while the belt stands still.

Subscribes:
    /tracks (vision_msgs/Detection3DArray): the tracked objects.
Publishes:
    /model/conveyor/link/base_link/track_cmd_vel (std_msgs/Float64): the belt's speed.
    /tracks/done (std_msgs/String): the id of an object caught or missed.
"""

import math
import statistics
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from sorter_control.helpers.catch_planner import BELT_DIR
from sorter_control.helpers.gripper import MAX_WIDTH
from sorter_control.helpers.metrics import gazebo_positions
from sorter_control.pick_place import EARLY_STEPS, PickPlace

# 5 items per batch: five fit in the pick zone (0.85 m) at 0.18 m apart.
BATCH = 5
# Keep the first object at least this far inside the pick zone when the belt stops (m).
STOP_MARGIN = 0.05
# Up to this long passes before the loop sees that the belt should stop (sim s):
# it waits for the next camera image, which comes every 0.1 s at 10 Hz.
LOOP_TIME = 0.1
# Give up if no batch has arrived in this long time (sim s).
IDLE_LIMIT = 120.0
# The belt's speed changes at this rate (m/s^2), as a soft start and stop.
# Friction can carry objects at up to about 5.6 m/s^2, so they ride along without sliding.
BELT_ACCEL = 2.0
# One step of the ramp (sim s): the belt gets a new speed command this often.
RAMP_STEP = 0.05


class StopGoPickPlace(PickPlace):
    """Sort the belt in batches: belt on, belt off, sort the batch, repeat."""

    def set_speed(self, speed):
        """Ramp the belt to speed (m/s), then tell the planner and the metrics."""
        now_speed = self.planner.belt_speed
        # Small steps, each BELT_ACCEL * RAMP_STEP faster or slower than the last.
        step = BELT_ACCEL * RAMP_STEP * (1 if speed > now_speed else -1)
        while abs(speed - now_speed) > abs(step):
            now_speed += step
            self.set_belt(now_speed)
            self.sim_clock.wait_until(self.sim_clock.seconds() + RAMP_STEP)
        self.set_belt(speed)
        # Both predict where objects are from the belt's speed: 0 means they stand still.
        self.planner.belt_speed = speed
        self.metrics.belt_velocity = BELT_DIR * speed

    def in_zone(self, now):
        """Return the tracks in the pick zone at sim time now (s), furthest downstream first."""
        zone = [t for t in self.tracks
                if self.planner.predict(t, now)[1] <= self.planner.pick_start]
        return sorted(zone, key=lambda t: self.planner.predict(t, now)[1])

    def log_offset(self):
        """
        Log how far the stopped objects are from their tracks along the belt (mm).

        A check that the ramp keeps objects from sliding: reading Gazebo takes about 0.2 s.
        """
        # The tracks after the stop: those from before it miss the ramp's travel.
        if not self.read_tracks():
            return
        now = self.sim_clock.seconds()
        positions, _ = gazebo_positions()
        offsets = []
        for track in self.in_zone(now):
            x, y = self.planner.predict(track, now)
            # The nearest real object, within 5 cm: the one this track is.
            near = [(abs(p[0] - x) + abs(p[1] - y), p[1] - y)
                    for name, p in positions.items() if name.startswith('obj_')]
            if near and min(near)[0] < 0.05:
                offsets.append(1000 * min(near)[1])
        if offsets:
            self.get_logger().info(
                f'stopped objects vs tracks: median {statistics.median(offsets):+.1f} mm '
                f'({len(offsets)} objects)')

    def sort_batch(self):
        """
        Sort every object in the pick zone while the belt stands still.

        Picks the object nearest to the gripper first: the objects stand still, so the
        order is free, and the distance needs no plan.
        """
        while rclpy.ok() and self.read_tracks():
            now = self.sim_clock.seconds()
            # The gripper is over the last object's bin.
            here = self.arm.gripper_xy
            nearest_first = sorted(
                self.in_zone(now), key=lambda t: math.dist(here, self.planner.predict(t, now)))
            chosen = None
            for track in nearest_first:
                y = self.planner.predict(track, now)[1]
                # MoveIt's time to reach the object, then go down and close.
                lead = self.planner.lead(track, y)
                if lead is None:
                    continue
                self.planner.others = [t for t in self.tracks if t is not track]
                if self.planner.can_grip(track, y, now + lead):
                    chosen = (track, y, now + lead)
                    break
            # Zone empty or nothing grippable: the belt starts again.
            if chosen is None:
                return
            track, y, catch_t = chosen
            self.mark_done(track)
            failed = self.catch_one(track, y, catch_t)
            # Failed while holding the object: let it go, and go on.
            if failed and failed not in EARLY_STEPS:
                self.gripper.grip(MAX_WIDTH)
                self.scene.detach()

    def catch_all(self):
        """Sort the belt in batches until every object is done or none arrives."""
        self.gripper.grip(MAX_WIDTH)
        # MoveIt may still be connecting: retry the first move for up to 10 s.
        for _ in range(10):
            if self.arm.move_to(*self.arm.wait, 0.0, self.arm.free):
                break
            time.sleep(1.0)
        self.metrics.begin()
        run_speed, total = self.belt_speed, len(self.metrics.truth)
        # The belt stands still at the start, so the first ramp starts from 0.
        self.planner.belt_speed = 0.0
        # How far the belt still moves once it should stop (m): up to LOOP_TIME at full
        # speed, then the ramp down, v^2 / (2a).
        stop_travel = run_speed * LOOP_TIME + run_speed ** 2 / (2 * BELT_ACCEL)
        while rclpy.ok() and len(self.done) < total:
            # Belt on until a batch will stand in the pick zone, or the first would leave it.
            self.set_speed(run_speed)
            start = self.sim_clock.seconds()
            while rclpy.ok() and self.read_tracks():
                now = self.sim_clock.seconds()
                # Past the end of the pick zone is missed.
                for track in list(self.tracks):
                    if self.planner.predict(track, now)[1] < self.planner.pick_end:
                        self.let_pass(track, now, 'missed')
                # Where each object will stand if the belt stops now, furthest downstream first.
                stops = sorted(self.planner.predict(t, now)[1] + BELT_DIR * stop_travel
                               for t in self.tracks)
                in_zone = [y for y in stops if y <= self.planner.pick_start]
                wanted = min(BATCH, total - len(self.done))
                if len(in_zone) >= wanted or (
                        in_zone and in_zone[0] < self.planner.pick_end + STOP_MARGIN):
                    break
                if now - start > IDLE_LIMIT:
                    self.get_logger().warning('No batch arrived.')
                    return
            # Ramp down to a stop, then sort the batch.
            self.set_speed(0.0)
            self.log_offset()
            self.sort_batch()
        self.set_speed(0.0)


def main():
    """Start the node, sort the belt in batches, then measure the rest and stop."""
    rclpy.init()
    node = StopGoPickPlace()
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
