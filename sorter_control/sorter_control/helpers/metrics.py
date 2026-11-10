"""
Measure each pick and append one row per object to a CSV file.

Used by pick_place.py. Spawner.py's record file says which object is which class.
Gazebo's pose topic says where each object really is. It is read at the moment it is
needed, since the objects move with the belt. The gripper's actual position comes from
MoveIt's robot state.

Columns:
    run: the run's label.
    belt_speed: the belt's speed (m/s).
    object, true_class, predicted_class: the object and its two classes.
    start_x, start_y: where the object really was at the Gazebo read in its pick (m).
    detect_error_mm: the prediction error: the predicted position (from the track) vs
        the true position, at the read's time stamp. Not only the camera's error.
    goal_x, goal_y: where the gripper was sent to grasp: the catch point (m).
    actual_x, actual_y: where the gripper really was at the grasp (m).
    tracking_error_mm: the gripper's actual vs goal position.
    grip_error_mm: the gripper's actual position vs where the object's
        centre really is when the fingers meet it, right before the grip.
    final_x, final_y, final_z: where the object ended up (m).
    final_place: the bin it landed in, or belt / floor.
    correct_bin: 1 if it is its own class's bin.
    release_error_mm: distance from its own bin's centre.
    cycle_time_s: sim time from the first move to the last (s).
    time_per_object_s: sim time since the last object was done (or since
        the run started), including looking and waiting: the throughput.
    failure: the step that failed. Empty if every step worked.
        not picked: the robot never picked the object.
        missed: it came too soon to catch.
        too close: it rode past, because the arm could not grip it without a collision.
    reason: why it was not sorted, in two reasons. Empty if it is in its own bin.
        dropped: the gripper reached it, then lost it.
        too late: it left the pick zone before the arm gripped it.
"""

import csv
import json
import math
import os
import re
import subprocess
import time

# Gazebo's pose of every model, read with the gz tool (see gazebo_positions).
POSE_TOPIC = '/world/sorting/pose/info'

COLUMNS = [
    'run', 'belt_speed', 'object', 'true_class', 'predicted_class',
    'start_x', 'start_y', 'detect_error_mm',
    'goal_x', 'goal_y', 'actual_x', 'actual_y',
    'tracking_error_mm', 'grip_error_mm',
    'final_x', 'final_y', 'final_z', 'final_place', 'correct_bin',
    'release_error_mm', 'cycle_time_s', 'time_per_object_s',
    'failure', 'reason',
]


def gazebo_positions():
    """
    Return every model's true position in Gazebo and the sim time of it.

    ({name: (x, y, z)}, seconds). One read of Gazebo's pose topic with the
    gz tool takes about 0.2 s, fast enough while the belt moves.
    Asking for one model with gz model takes about 1 s. The ROS bridge
    of this topic drops the model names, so it cannot be used instead.
    """
    out = subprocess.run(['gz', 'topic', '-e', '-t', POSE_TOPIC, '-n', '1'],
                         capture_output=True, text=True, timeout=10).stdout
    # The message's stamp: when Gazebo had the objects there.
    stamp = re.search(r'stamp \{([^}]*)\}', out)
    parts = dict(re.findall(r'(sec|nsec): (\d+)', stamp.group(1))) if stamp else {}
    seconds = int(parts.get('sec', 0)) + int(parts.get('nsec', 0)) / 1e9
    positions = {}
    for block in out.split('pose {')[1:]:
        name = re.search(r'name: "([^"]+)"', block)
        place = re.search(r'position \{([^}]*)\}', block)
        if name and place:
            # A coordinate that is exactly 0 is left out of the message.
            xyz = dict(re.findall(r'([xyz]): ([-0-9.e]+)', place.group(1)))
            positions[name.group(1)] = tuple(
                float(xyz.get(k, 0.0)) for k in 'xyz')
    return positions, seconds


def mm(a, b):
    """Return the distance between two (x, y) points in millimetres."""
    return round(math.dist(a, b) * 1000, 1)


class Metrics:
    """Collect one CSV row per pick and append it to the results file."""

    def __init__(self, clock, results, record, run, bins, bin_half, belt_z,
                 bin_top, belt_velocity):
        """
        Load the spawned objects and remember the run's settings.

        belt_velocity is the belt's speed along y with its sign (m/s): how
        the objects on it move.
        """
        self.clock = clock
        self.belt_velocity = belt_velocity
        self.contact_xy = None
        self.contact_time = None
        self.results = os.path.expanduser(results)
        self.run = run
        self.bins = bins
        self.bin_half = bin_half
        self.belt_z = belt_z
        self.bin_top = bin_top
        with open(os.path.expanduser(record)) as f:
            self.truth = json.load(f)
        self.row = None
        self.start_time = None
        self.last_end = None
        self.done = set()
        self.pending = []  # finished rows whose final place is not measured yet

    def begin(self):
        """Mark the start of the run, for the first object's time."""
        self.last_end = self.clock.now()

    def expect(self, contact_time):
        """
        Note where the object really is when the fingers will meet it.

        Called before the gripper goes down, while the object still rides
        the belt: its true position from Gazebo, moved on by the belt to
        contact_time (sim time, s). Reading Gazebo here, not at the grip,
        keeps the read (about 0.2 s) from delaying the grip itself.
        It is the pick's only read: it also matches the object and measures earlier ones.
        """
        before = self.clock.seconds()
        positions, stamp = gazebo_positions()
        after = self.clock.seconds()
        # Debug (temporary): Gazebo's own time should lie between the two ROS clock readings.
        self.clock.node.get_logger().info(
            f'Gazebo read: Gazebo time {stamp:.3f}, ROS time {before:.3f} to {after:.3f}')
        self.identify(self.row, positions, stamp)
        self.settle(positions, stamp)
        here = positions.get(self.row['object'])
        self.contact_xy = None
        self.contact_time = contact_time
        if here:
            travel = self.belt_velocity * (contact_time - stamp)
            self.contact_xy = (here[0], here[1] + travel)

    def goal(self, x, y):
        """Set where the gripper is sent to grasp: the catch point."""
        self.row.update(goal_x=round(x, 4), goal_y=round(y, 4))

    def start(self, predicted, x, y, t):
        """
        Start a row for the tracked object predicted to be at (x, y) at sim time t (s).

        No Gazebo read here: the arm would stand still for it.
        Which object it is gets matched at the next read (identify()).
        """
        self.row = dict.fromkeys(COLUMNS, '')
        self.row.update(
            run=self.run,
            belt_speed=abs(self.belt_velocity), predicted_class=predicted,
            goal_x=round(x, 4), goal_y=round(y, 4))
        # The track's prediction, for the match: not a column, removed by identify().
        self.row['_predicted'] = (x, y, t)
        self.start_time = self.clock.now()

    def identify(self, row, positions, stamp):
        """
        Match a row to its spawned object, from one Gazebo read at sim time stamp (s).

        The prediction is moved on by the belt to stamp, so both are compared at the same moment.
        The closest object not done yet is the one. Without Gazebo: the closest spawn place.
        """
        x, y, t = row.pop('_predicted')
        here = (x, y + self.belt_velocity * (stamp - t))
        left = [o for o in self.truth
                if o['name'] in positions and o['name'] not in self.done]
        if left:
            obj = min(left, key=lambda o: math.dist(here, positions[o['name']][:2]))
            start = positions[obj['name']][:2]
        else:
            obj = min(self.truth,
                      key=lambda o: math.dist((x, y), (o['x'], o['y'])))
            start = here = (obj['x'], obj['y'])
        self.done.add(obj['name'])
        row.update(
            object=obj['name'], true_class=obj['class'],
            start_x=round(start[0], 4), start_y=round(start[1], 4),
            detect_error_mm=mm(here, start))
        # Debug (temporary): the predicted and the true position along the belt, at Gazebo's time.
        self.clock.node.get_logger().info(
            f"metric {obj['name']}: predicted y {here[1]:.3f}, Gazebo y {start[1]:.3f}")

    def grasp(self, actual, contact_time):
        """
        Record where the gripper really is when it grasps, from its Pose.

        Called right before the fingers close; they touch the object at contact_time (sim time, s).
        The object is moved on by the belt from expect()'s planned time to then.
        So a late close shows as grip error.
        """
        goal = (self.row['goal_x'], self.row['goal_y'])
        start = (self.row['start_x'], self.row['start_y'])
        if self.contact_xy:
            late = contact_time - self.contact_time
            start = (self.contact_xy[0], self.contact_xy[1] + self.belt_velocity * late)
        here = (actual.position.x, actual.position.y)
        self.row.update(
            actual_x=round(here[0], 4), actual_y=round(here[1], 4),
            tracking_error_mm=mm(here, goal),
            grip_error_mm=mm(here, start))

    def finish(self, failure):
        """
        End the row; where the object ended up is measured later (settle()).

        The arm goes on at once.
        """
        end = self.clock.now()
        if self.start_time is not None:
            elapsed = end - self.start_time
            self.row['cycle_time_s'] = round(elapsed.nanoseconds / 1e9, 2)
            if self.last_end is not None:
                since = end - self.last_end
                self.row['time_per_object_s'] = round(since.nanoseconds / 1e9, 2)
            # The next object's time starts now.
            self.last_end = end
        self.row['failure'] = failure or ''
        self.pending.append(self.row)

    def settle(self, positions, stamp):
        """
        Fill in where the finished objects ended up, then append their rows.

        positions holds every object's place from one Gazebo read at sim time stamp (s).
        Rows not matched yet (missed objects, early failures) are matched first.
        """
        for row in self.pending:
            if '_predicted' in row:
                self.identify(row, positions, stamp)
            pose = positions.get(row['object'])
            if pose:
                x, y, z = pose[:3]
                place = self.place(x, y, z)
                own = self.bins[row['true_class']]
                row.update(
                    final_x=round(x, 4), final_y=round(y, 4), final_z=round(z, 4),
                    final_place=place,
                    correct_bin=int(place == row['true_class']),
                    release_error_mm=mm((x, y), own))
            # Why it was not sorted: gripped, then lost (dropped), or never gripped (too late).
            if row['correct_bin'] != 1:
                row['reason'] = 'dropped' if row['grip_error_mm'] != '' else 'too late'
            self.write(row)
        self.pending = []

    def write(self, row):
        """Append one row to the results file, with the header if the file is new."""
        new = not os.path.exists(self.results)
        os.makedirs(os.path.dirname(self.results), exist_ok=True)
        with open(self.results, 'a', newline='') as f:
            writer = csv.DictWriter(f, fieldnames=COLUMNS)
            if new:
                writer.writeheader()
            writer.writerow(row)

    def finish_rest(self):
        """
        Add a row for each spawned object that was never picked.

        For example one the arm knocked off the belt: it counts as not
        sorted, with the place where it really ended up.
        Also measures the last picked objects, after they settle.
        """
        # The last object needs a moment to settle in its bin; one read for all.
        time.sleep(1.0)
        positions, stamp = gazebo_positions()
        # The rows still waiting first: they mark their objects as done.
        self.settle(positions, stamp)
        for obj in self.truth:
            if obj['name'] in self.done:
                continue
            self.row = dict.fromkeys(COLUMNS, '')
            self.row.update(
                run=self.run,
                belt_speed=abs(self.belt_velocity), object=obj['name'],
                true_class=obj['class'],
                start_x=round(obj['x'], 4), start_y=round(obj['y'], 4))
            self.start_time = None
            self.finish('not picked')
        self.settle(positions, stamp)

    def place(self, x, y, z):
        """Return the bin a point is in, or belt or floor."""
        for name, (bx, by) in self.bins.items():
            if (abs(x - bx) < self.bin_half and abs(y - by) < self.bin_half
                    and z < self.bin_top):
                return name
        return 'belt' if z > self.belt_z - 0.01 else 'floor'
