"""
Sort the waste objects from a belt that stops and starts.

The belt moves just far enough to bring BATCH objects into the pick zone, and stops.
The arm sorts every object in the zone, then the belt moves again.
Needs stopgo_tracker, whose tracks stay right while the belt stands still.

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
from sorter_control.helpers.gripper import MAX_WIDTH
from sorter_control.pick_place import EARLY_STEPS, PickPlace

# 5 items per batch: five fit in the pick zone (0.85 m) at 0.18 m apart.
BATCH = 5
# Keep the first object at least this far inside the pick zone when the belt stops (m).
STOP_MARGIN = 0.05
# The move when no object is tracked yet (m): brings the next object into the camera's view.
LOOK = 0.3
# Give up if no batch has arrived in this long time (sim s).
IDLE_LIMIT = 120.0
# The belt's speed changes at this rate (m/s^2), as a soft start and stop.
# Friction can carry objects at up to about 5.6 m/s^2, so they ride along without sliding.
BELT_ACCEL = 2.0
# One step of the ramp (sim s): the belt gets a new speed command this often.
RAMP_STEP = 0.05


class StopGoPickPlace(PickPlace):
    """Sort the belt in batches: belt on, belt off, sort the batch, repeat."""

    def move_belt(self, distance, top_speed):
        """
        Move the belt this far (m), at up to top_speed (m/s), and stop there.

        Each step takes the fastest speed from which the belt can still stop in the
        distance left, so it slows down just in time. A short move never reaches top_speed.
        """
        moved, speed = 0.0, 0.0
        last = self.sim_clock.seconds()
        # Stop within 2 mm: smaller steps would not change where the objects stand.
        while rclpy.ok() and distance - moved > 0.002:
            left = distance - moved
            # One step at v, then braking at BELT_ACCEL: v * RAMP_STEP + v^2 / (2a) = left.
            brake = BELT_ACCEL * (math.sqrt(RAMP_STEP ** 2 + 2 * left / BELT_ACCEL) - RAMP_STEP)
            speed = max(0.0, min(top_speed, speed + BELT_ACCEL * RAMP_STEP, brake))
            self.set_belt(speed)
            self.sim_clock.wait_until(last + RAMP_STEP)
            # The real time the step took, as the tracker counts it.
            now = self.sim_clock.seconds()
            moved += speed * (now - last)
            last = now
        self.set_belt(0.0)

    def index_distance(self, now, wanted):
        """
        Return how far the belt must move (m) to bring the next batch into the pick zone.

        Until the wanted-th object reaches the zone, but the first must stop STOP_MARGIN
        before the zone's end. Objects not seen yet are further upstream, so they cannot
        need a shorter move.
        """
        # Where each object is along the belt, furthest downstream first.
        ys = sorted(self.planner.predict(t, now)[1] for t in self.tracks)
        if not ys:
            return LOOK
        to_end = ys[0] - (self.planner.pick_end + STOP_MARGIN)
        if len(ys) < wanted:
            return to_end
        # The wanted-th object stops STOP_MARGIN inside the zone's start, as the first does at
        # its end: the belt may stop 2 mm short, and the track can be a centimetre off.
        return min(to_end, ys[wanted - 1] - (self.planner.pick_start - STOP_MARGIN))

    def in_zone(self, now):
        """Return the tracks in the pick zone at sim time now (s), furthest downstream first."""
        zone = [t for t in self.tracks
                if self.planner.predict(t, now)[1] <= self.planner.pick_start]
        return sorted(zone, key=lambda t: self.planner.predict(t, now)[1])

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
            track, y, _ = chosen
            self.mark_done(track)
            # The object stands still: close as soon as the gripper is down, with no wait.
            failed = self.catch_one(track, y, self.sim_clock.seconds())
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
        # Objects are only predicted and measured while the belt stands still.
        self.planner.belt_speed = 0.0
        self.metrics.belt_velocity = 0.0
        last_seen = self.sim_clock.seconds()
        while rclpy.ok() and len(self.done) < total and self.read_tracks():
            now = self.sim_clock.seconds()
            # Left in the pick zone, not grippable: the next move carries it off the belt.
            for track in self.in_zone(now):
                self.let_pass(track, now, 'missed')
            if self.tracks:
                last_seen = now
            elif now - last_seen > IDLE_LIMIT:
                self.get_logger().warning('No batch arrived.')
                return
            wanted = min(BATCH, total - len(self.done))
            self.move_belt(self.index_distance(now, wanted), run_speed)
            self.sort_batch()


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
