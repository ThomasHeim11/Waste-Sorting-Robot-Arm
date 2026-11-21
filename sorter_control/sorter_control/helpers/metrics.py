"""
Measure each pick and append one row per object to a CSV file.

The spawner's record file gives each object's true class, Gazebo where it really is and
MoveIt where the gripper is. Gazebo is read when needed, since the objects move with the belt.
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

# One row per object. Positions are in m; the _mm and _s columns are in mm and sim s.
# detect_error_mm: the track's predicted position against the true one.
# grip_error_mm: the gripper against the object's true centre when the fingers touch it.
# cycle_time_s: the time per pick. time_per_object_s: the time since the last object was done.
# failure: the step that failed, 'missed' (out of reach in time), 'too close' (blocked)
#     or 'not picked'. reason: 'dropped' (gripped, then lost) or 'too late' (never gripped).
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
    Return every model's true position in Gazebo, {name: (x, y, z)}, and its sim time (s).

    One read of the pose topic with the gz tool takes about 0.2 s. The ROS bridge of this
    topic drops the model names, so it cannot be used.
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
        Note where the object really is when the fingers will meet it, at contact_time (sim s).

        Gazebo is read before the gripper goes down, so the 0.2 s read does not delay the grip.
        The same read also matches the object and measures earlier ones.
        """
        positions, stamp = gazebo_positions()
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

    def grasp(self, actual, contact_time):
        """
        Record where the gripper really is just before the fingers close.

        The object is moved on by the belt to contact_time (sim s),
        so a late close shows as grip error.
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
        Add a row for each object that was never picked, then measure the last picked objects.

        An unpicked object counts as not sorted, with the place where it really ended up.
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
