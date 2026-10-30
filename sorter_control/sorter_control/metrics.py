"""
Measure each pick and append one row per object to a CSV file.

Used by pick_place.py. The truth comes from spawner.py's record file
(which object is which class) and from Gazebo (where each object really
is, before and after the pick). The gripper's actual position comes from
MoveIt's robot state.

On a moving belt the objects move during a pick, so the truth is read
from Gazebo's pose topic instead (fast), at the moment it is needed:
detect_error_mm is then the predicted vs the true position, goal_x/y the
catch point, and grip_error_mm how far off centre the object sits in the
closed gripper.

Columns:
    run, speed: the run's label and MoveIt speed scaling.
    object, true_class, predicted_class: the object and its two classes.
    start_x, start_y: where the object really was before the pick (m).
    detect_error_mm: perception's position vs the true position.
    goal_x, goal_y: where the gripper was sent to grasp (m).
    actual_x, actual_y: where the gripper really was at the grasp (m).
    tracking_error_mm: the gripper's actual vs goal position.
    grip_error_mm: the gripper's actual position vs the object's centre.
    final_x, final_y, final_z: where the object ended up (m).
    final_place: the bin it landed in, or belt / floor.
    correct_bin: 1 if it is its own class's bin.
    release_error_mm: distance from its own bin's centre.
    cycle_time_s: sim time from the first move to the last (s).
    time_per_object_s: sim time since the last object was done (or since
        the run started), including looking and waiting: the throughput.
    failure: the step that failed, empty if every step worked, or
        not picked for an object the robot never picked (knocked off),
        or missed for one that came too soon on a moving belt.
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

# Gazebo's pose of every model, read with the gz tool (see gazebo_positions).
POSE_TOPIC = '/world/sorting/pose/info'

COLUMNS = [
    'run', 'speed', 'object', 'true_class', 'predicted_class',
    'start_x', 'start_y', 'detect_error_mm',
    'goal_x', 'goal_y', 'actual_x', 'actual_y',
    'tracking_error_mm', 'grip_error_mm',
    'final_x', 'final_y', 'final_z', 'final_place', 'correct_bin',
    'release_error_mm', 'cycle_time_s', 'time_per_object_s',
    'failure',
]


def gazebo_pose(name):
    """
    Return a model's true pose in Gazebo: (x, y, z, roll, pitch, yaw).

    Asks Gazebo with the gz command line tool. That takes almost a
    second, so it is only called outside the timed part of a pick.
    Returns None if there is no model with that name.
    """
    out = subprocess.run(['gz', 'model', '-m', name, '-p'],
                         capture_output=True, text=True, timeout=10).stdout
    triples = re.findall(r'\[([-0-9.e]+) ([-0-9.e]+) ([-0-9.e]+)\]', out)
    if len(triples) < 2:
        return None
    return tuple(float(v) for v in triples[0] + triples[1])


def gazebo_positions():
    """
    Return every model's true position in Gazebo: {name: (x, y, z)}.

    One read of Gazebo's pose topic with the gz tool (about 0.2 s), fast
    enough while the belt moves. The ROS bridge of this topic drops the
    model names, so it cannot be used instead.
    """
    out = subprocess.run(['gz', 'topic', '-e', '-t', POSE_TOPIC, '-n', '1'],
                         capture_output=True, text=True, timeout=10).stdout
    positions = {}
    for block in out.split('pose {')[1:]:
        name = re.search(r'name: "([^"]+)"', block)
        place = re.search(r'position \{([^}]*)\}', block)
        if name and place:
            # A coordinate that is exactly 0 is left out of the message.
            xyz = dict(re.findall(r'([xyz]): ([-0-9.e]+)', place.group(1)))
            positions[name.group(1)] = tuple(
                float(xyz.get(k, 0.0)) for k in 'xyz')
    return positions


def mm(a, b):
    """Return the distance between two (x, y) points in millimetres."""
    return round(math.dist(a, b) * 1000, 1)


class Metrics:
    """Collect one CSV row per pick and append it to the results file."""

    def __init__(self, node, results, record, run, speed, bins, belt_z,
                 bin_top, moving=False):
        """Load the spawned objects and remember the run's settings."""
        self.node = node
        self.moving = moving
        self.results = os.path.expanduser(results)
        self.run = run
        self.speed = speed
        self.bins = bins
        self.belt_z = belt_z
        self.bin_top = bin_top
        with open(os.path.expanduser(record)) as f:
            self.truth = json.load(f)
        self.row = None
        self.start_time = None
        self.last_end = None
        self.done = set()

    def begin(self):
        """Mark the start of the run, for the first object's time."""
        self.last_end = self.node.sim_now()

    def true_positions(self):
        """
        Return where each spawned object really is now: {name: (x, y, z)}.

        Read from Gazebo's pose topic, which is fast enough to use while
        the belt moves. Empty if Gazebo does not answer.
        """
        names = {o['name'] for o in self.truth}
        return {n: p for n, p in gazebo_positions().items() if n in names}

    def goal(self, x, y):
        """Set where the gripper is sent to grasp, if not where it was seen."""
        self.row.update(goal_x=round(x, 4), goal_y=round(y, 4))

    def start(self, predicted, x, y):
        """
        Start a row for the object perception found at (x, y).

        On a still belt (x, y) is where the camera saw it. On a moving
        belt it is where the object should be now, so it is compared with
        where the objects really are now.
        """
        asked = self.node.sim_now()
        here = self.true_positions() if self.moving else {}
        left = [o for o in self.truth
                if o['name'] in here and o['name'] not in self.done]
        if left:
            obj = min(left, key=lambda o: math.dist((x, y), here[o['name']][:2]))
            start = here[obj['name']][:2]
        else:
            # The spawned object closest to the detection, and where it is.
            obj = min(self.truth,
                      key=lambda o: math.dist((x, y), (o['x'], o['y'])))
            pose = gazebo_pose(obj['name'])
            start = pose[:2] if pose else (obj['x'], obj['y'])
        self.done.add(obj['name'])
        if self.last_end is not None:
            # Asking Gazebo is measuring, not work: leave it out.
            self.last_end += self.node.sim_now() - asked

        self.row = dict.fromkeys(COLUMNS, '')
        self.row.update(
            run=self.run, speed=self.speed, object=obj['name'],
            true_class=obj['class'], predicted_class=predicted,
            start_x=round(start[0], 4), start_y=round(start[1], 4),
            detect_error_mm=mm((x, y), start),
            goal_x=round(x, 4), goal_y=round(y, 4))
        self.start_time = self.node.sim_now()

    def grasp(self, actual):
        """Record where the gripper really is when it grasps, from its Pose."""
        goal = (self.row['goal_x'], self.row['goal_y'])
        start = (self.row['start_x'], self.row['start_y'])
        if self.moving:
            # The object has moved since the start: compare with where it is.
            now = self.true_positions().get(self.row['object'])
            if now:
                start = now[:2]
        here = (actual.position.x, actual.position.y)
        self.row.update(
            actual_x=round(here[0], 4), actual_y=round(here[1], 4),
            tracking_error_mm=mm(here, goal),
            grip_error_mm=mm(here, start))
        return True

    def finish(self, failure):
        """Measure where the object ended up and append the row."""
        # Sim time first, so the measuring below is not counted.
        end = self.node.sim_now()
        if self.start_time is not None:
            elapsed = end - self.start_time
            self.row['cycle_time_s'] = round(elapsed.nanoseconds / 1e9, 2)
            if self.last_end is not None:
                since = end - self.last_end
                self.row['time_per_object_s'] = round(since.nanoseconds / 1e9, 2)
        self.row['failure'] = failure or ''

        # Let the object settle in the bin, then ask Gazebo where it is.
        time.sleep(1.0)
        pose = (self.true_positions().get(self.row['object']) if self.moving
                else gazebo_pose(self.row['object']))
        if pose:
            x, y, z = pose[:3]
            place = self.place(x, y, z)
            own = self.bins[self.row['true_class']]
            self.row.update(
                final_x=round(x, 4), final_y=round(y, 4), final_z=round(z, 4),
                final_place=place,
                correct_bin=int(place == self.row['true_class']),
                release_error_mm=mm((x, y), own))

        # Append, with the header if the file is new.
        new = not os.path.exists(self.results)
        os.makedirs(os.path.dirname(self.results), exist_ok=True)
        with open(self.results, 'a', newline='') as f:
            writer = csv.DictWriter(f, fieldnames=COLUMNS)
            if new:
                writer.writeheader()
            writer.writerow(self.row)

        # The next object's time starts now, after the measuring above.
        if self.start_time is not None:
            self.last_end = self.node.sim_now()

    def finish_rest(self):
        """
        Add a row for each spawned object that was never picked.

        For example one the arm knocked off the belt: it counts as not
        sorted, with the place where it really ended up.
        """
        for obj in self.truth:
            if obj['name'] in self.done:
                continue
            self.row = dict.fromkeys(COLUMNS, '')
            self.row.update(
                run=self.run, speed=self.speed, object=obj['name'],
                true_class=obj['class'],
                start_x=round(obj['x'], 4), start_y=round(obj['y'], 4))
            self.start_time = None
            self.finish('not picked')

    def place(self, x, y, z):
        """Return the bin a point is in, or belt or floor."""
        for name, (bx, by) in self.bins.items():
            if (abs(x - bx) < BIN_HALF and abs(y - by) < BIN_HALF
                    and z < self.bin_top):
                return name
        return 'belt' if z > self.belt_z - 0.01 else 'floor'
