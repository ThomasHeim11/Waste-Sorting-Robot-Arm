"""
Measure each pick and append one row per object to a CSV file.

Used by pick_place.py. The truth comes from spawner.py's record file
(which object is which class) and from Gazebo (where each object really
is, before and after the pick). The gripper's actual position comes from
MoveIt's robot state, read when the arm stands still.

Columns:
    run, speed: the run's label and MoveIt speed scaling.
    object, class: the object and its true class.
    correct_bin: 1 if it landed in its own class's bin, else 0.
    grip_error_mm: the gripper vs the object's centre at the grasp (x, y).
    pick_error_mm: the gripper's actual vs goal position at the grasp (3D).
    drop_error_mm: the same over the bin, just before release (3D).
    time_per_object_s: sim time since the last object was done (or since
        the run started), including looking and waiting: the throughput.
    failure: the step that failed, empty if every step worked, or
        not picked for an object the robot never picked (knocked off).
"""

import csv
import json
import math
import os
import re
import subprocess
import time

# Half the width of a bin (m).
BIN_HALF = 0.12

COLUMNS = [
    'run', 'speed', 'object', 'class',
    'correct_bin', 'grip_error_mm', 'pick_error_mm', 'drop_error_mm',
    'time_per_object_s', 'failure',
]


def gazebo_pose(name, tries=5):
    """
    Return a model's true pose in Gazebo: (x, y, z, roll, pitch, yaw).

    Asks Gazebo with the gz command line tool. That takes almost a
    second, so it is only called outside the timed part of a pick.
    Gazebo sometimes answers that the model does not exist when it is
    busy, so it asks again, up to `tries` times. Returns None if there
    is still no model with that name.
    """
    for _ in range(tries):
        out = subprocess.run(['gz', 'model', '-m', name, '-p'],
                             capture_output=True, text=True, timeout=10).stdout
        triples = re.findall(r'\[([-0-9.e]+) ([-0-9.e]+) ([-0-9.e]+)\]', out)
        if len(triples) >= 2:
            return tuple(float(v) for v in triples[0] + triples[1])
    return None


def mm(a, b):
    """Return the distance between two points (x, y or x, y, z) in mm."""
    return round(math.dist(a, b) * 1000, 1)


def position(pose):
    """Return a Pose's position as (x, y, z)."""
    return (pose.position.x, pose.position.y, pose.position.z)


class Metrics:
    """Collect one CSV row per pick and append it to the results file."""

    def __init__(self, node, results, record, run, speed, bins, belt_z,
                 bin_top):
        """Load the spawned objects and remember the run's settings."""
        self.node = node
        self.results = os.path.expanduser(results)
        self.run = run
        self.speed = speed
        self.bins = bins
        self.belt_z = belt_z
        self.bin_top = bin_top
        with open(os.path.expanduser(record)) as f:
            self.truth = json.load(f)
        self.row = None
        self.start_xy = None
        self.last_end = None
        self.done = set()

    def begin(self):
        """Mark the start of the run, for the first object's time."""
        self.last_end = self.node.sim_now()

    def start_row(self, name, start):
        """Start a row for object `name`, which really lies at start (x, y)."""
        obj = next(o for o in self.truth if o['name'] == name)
        self.done.add(name)
        self.start_xy = start
        self.row = dict.fromkeys(COLUMNS, '')
        self.row.update(run=self.run, speed=self.speed, object=name,
                        **{'class': obj['class']})

    def start(self, x, y):
        """Start a row for the object perception found at (x, y)."""
        # The spawned object closest to the detection, and where it is.
        obj = min(self.truth,
                  key=lambda o: math.dist((x, y), (o['x'], o['y'])))
        asked = self.node.sim_now()
        pose = gazebo_pose(obj['name'])
        if self.last_end is not None:
            # Asking Gazebo is measuring, not work: leave it out.
            self.last_end += self.node.sim_now() - asked
        self.start_row(obj['name'], pose[:2] if pose else (obj['x'], obj['y']))

    def grasp(self, actual, goal):
        """
        Record the grasp: goal vs actual position, and gripper vs object.

        actual is the grasp point's Pose from MoveIt, goal the commanded
        (x, y, z).
        """
        self.row['pick_error_mm'] = mm(position(actual), goal)
        self.row['grip_error_mm'] = mm(position(actual)[:2], self.start_xy)
        return True

    def drop(self, actual, goal):
        """Record the goal vs actual position over the bin, before release."""
        self.row['drop_error_mm'] = mm(position(actual), goal)
        return True

    def finish(self, failure):
        """Check which bin the object landed in and append the row."""
        # Sim time first, so the measuring below is not counted.
        end = self.node.sim_now()
        if self.last_end is not None and failure != 'not picked':
            since = end - self.last_end
            self.row['time_per_object_s'] = round(since.nanoseconds / 1e9, 2)
        self.row['failure'] = failure or ''

        # Let the object settle in the bin, then ask Gazebo where it is.
        time.sleep(1.0)
        pose = gazebo_pose(self.row['object'])
        landed = self.place(*pose[:3]) if pose else None
        self.row['correct_bin'] = int(landed == self.row['class'])

        # Append, with the header if the file is new.
        new = not os.path.exists(self.results)
        os.makedirs(os.path.dirname(self.results), exist_ok=True)
        with open(self.results, 'a', newline='') as f:
            writer = csv.DictWriter(f, fieldnames=COLUMNS)
            if new:
                writer.writeheader()
            writer.writerow(self.row)

        # The next object's time starts now, after the measuring above.
        if failure != 'not picked':
            self.last_end = self.node.sim_now()

    def finish_rest(self):
        """
        Add a row for each spawned object that was never picked.

        For example one the arm knocked off the belt: it counts as not
        sorted.
        """
        for obj in self.truth:
            if obj['name'] not in self.done:
                self.start_row(obj['name'], (obj['x'], obj['y']))
                self.finish('not picked')

    def place(self, x, y, z):
        """Return the bin a point is in, or belt or floor."""
        for name, (bx, by) in self.bins.items():
            if (abs(x - bx) < BIN_HALF and abs(y - by) < BIN_HALF
                    and z < self.bin_top):
                return name
        return 'belt' if z > self.belt_z - 0.01 else 'floor'
