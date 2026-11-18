"""
Put a stream of waste objects on the moving belt, replacing the last one.

Plans `count` objects in a row, `gap` apart along the belt. Each has a
random class and a random place across it, from `seed`: the same seed
always gives the same stream. The whole row is written to a record file
first (name, class and pose of each object), so pick_place knows how many
are coming; that file is the ground truth for metrics.py. Then it removes
the objects from the last run.

The belt is too short for the whole row, so the spawner keeps running:
the objects that fit are spawned at once, the rest at the belt's upstream
end, each when the belt has made room for it. For long runs, it removes each object
some time after it lands in a bin or on the floor, as a real line empties its bins, so
the bins do not overflow. It then stops when the last object is spawned, or with removal
on, when the run ends.

The belt is stopped first, in case the last run was stopped while it ran.

Services (through ros_gz_bridge):
    /world/sorting/create (ros_gz_interfaces/SpawnEntity)
    /world/sorting/remove (ros_gz_interfaces/DeleteEntity)

Publishes:
    /model/conveyor/link/base_link/track_cmd_vel (std_msgs/Float64): 0.

Subscribes:
    /model/conveyor/link/base_link/track_cmd_vel (std_msgs/Float64): the
        belt's speed, as pick_place sets it.
"""

import json
import math
import os
import random
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from ros_gz_interfaces.msg import Entity
from ros_gz_interfaces.srv import DeleteEntity, SpawnEntity
from sorter_control.helpers.metrics import gazebo_positions
from sorter_control.perception import SIZES
from std_msgs.msg import Float64

# Per class: shape, mass (kg), inertia (ixx, iyy, izz) and colour (RGBA).
# The sizes are in perception's SIZES. The same objects as the bins' colours.
OBJECTS = {
    'plastic': ('box', 0.05, (3.0e-5, 3.0e-5, 3.0e-5), '0.1 0.3 0.9 1'),
    'cardboard': ('box', 0.03, (1.6e-5, 2.9e-5, 3.7e-5), '0.6 0.4 0.2 1'),
    'metal': ('cylinder', 0.05, (7.4e-5, 7.4e-5, 2.7e-5), '0.6 0.6 0.6 1'),
    'glass': ('cylinder', 0.2, (4.4e-4, 4.4e-4, 1.2e-4), '0.2 0.7 0.3 1'),
}

# Where the objects may go across the belt (x, m): inside the belt and
# the camera's view.
AREA_X = (0.33, 0.47)

# New objects are spawned out of the camera's view (it sees the belt up to y = 1.52),
# so they speed up to belt speed before the first image. Spawned at rest in view, an
# object lagged 2-3 cm behind the tracker's prediction at 0.6 m/s.
START_Y = 1.65
SPAWN_Y = 1.65

# An object that waited for a slow belt (land_speed) lands no further down than this (m),
# so the camera sees it whole: its view ends at y = 0.57. The rest of the row moves back.
LAND_MIN_Y = 0.8

# Default gap along the belt (m): at the baseline 0.1 m/s, an object every 7 s.
# One pick takes 6.0-6.8 s, so the arm keeps up. Other speeds: speed x 7 s.
GAP = 0.7

# Cardboard lies along the belt, so its short side (7 cm) is across it, where
# the gripper closes. The rest are square or round.
ALONG_BELT_YAW = {'cardboard': math.pi / 2}

# One model in Gazebo. Friction 1.0, the same as the fingertips.
SDF = """<?xml version="1.0"?>
<sdf version="1.8">
  <model name="{name}">
    <link name="link">
      <inertial>
        <mass>{mass}</mass>
        <inertia><ixx>{ixx}</ixx><iyy>{iyy}</iyy><izz>{izz}</izz></inertia>
      </inertial>
      <collision name="collision">
        <geometry>{geometry}</geometry>
        <surface><friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode></friction></surface>
      </collision>
      <visual name="visual">
        <geometry>{geometry}</geometry>
        <material><diffuse>{colour}</diffuse></material>
      </visual>
    </link>
  </model>
</sdf>"""


class Spawner(Node):
    """Replace the objects on the belt with a new stream."""

    def __init__(self):
        """Declare the parameters and connect to Gazebo's services."""
        super().__init__('spawner', parameter_overrides=[
            Parameter('use_sim_time', value=True)])
        # Height of the belt surface (m, config/cell.yaml).
        self.belt_z = self.declare_parameter('belt_z', Parameter.Type.DOUBLE).value
        # The random seed, the number of objects, and the distance between them (m).
        self.declare_parameter('seed', 0)
        self.declare_parameter('count', 10)
        self.declare_parameter('gap', GAP)
        # The file the stream is written to (JSON).
        self.declare_parameter(
            'record', os.path.expanduser('~/.ros/sorter_objects.json'))
        # Remove each object this long after it lands in a bin or on the floor (sim s); 0 keeps
        # them all. This empties the bins, as a real line does: about 7 tall glasses fill the
        # glass bin. The metric measures where an object ended within one pick, long before.
        self.remove_after = self.declare_parameter('remove_after', 0).value
        # Drop objects only while the belt runs this fast or slower (m/s); 0 drops them at any
        # speed. An object lands at rest, and friction pulls it up to belt speed, which can tip
        # a tall one on a fast belt. A stop-and-go belt is loaded while it is slow or stopped.
        self.land_speed = self.declare_parameter('land_speed', 0.0).value
        # Objects on the belt, at the normal gap, before it first moves. A stop-and-go belt
        # needs a full first batch: dropped later, on the fast belt, the row would get a gap.
        self.first_batch = self.declare_parameter('first_batch', 1).value

        self.spawn_client = self.create_client(
            SpawnEntity, '/world/sorting/create')
        self.remove_client = self.create_client(
            DeleteEntity, '/world/sorting/remove')
        # The belt's speed topic (m/s, through ros_gz_bridge; config/cell.yaml).
        belt_topic = self.declare_parameter('belt_topic', Parameter.Type.STRING).value
        self.belt = self.create_publisher(Float64, belt_topic, 10)

        # The belt's speed, as pick_place sets it: how fast the stream moves.
        self.belt_speed = 0.0
        self.create_subscription(Float64, belt_topic, self.on_belt, 10)

    def on_belt(self, msg):
        """Remember the belt's speed (m/s), without its direction."""
        self.belt_speed = abs(msg.data)

    def call(self, client, request):
        """Call a service and wait for the answer. Return True on success."""
        client.wait_for_service()
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self, future)
        return future.result() is not None and future.result().success

    def plan_row(self, seed, count, gap):
        """
        Return `count` objects in a row, `gap` apart along the belt.

        Random class and place across the belt, from `seed`. The row starts
        at START_Y and goes on past the belt's upstream end: those objects
        are spawned later.
        """
        rng = random.Random(seed)
        objects = []
        for i in range(count):
            cls = rng.choice(list(OBJECTS))
            x = rng.uniform(*AREA_X)
            objects.append((cls, x, START_Y + i * gap,
                            ALONG_BELT_YAW.get(cls, 0.0)))
        return objects

    def stream(self, names, objects, preload=0.0):
        """
        Spawn each object of the row when the belt has room for it.

        Adds up how far the belt has moved (sim time × its speed), starting at preload (m):
        that much of the row is on the belt at the start. An object is spawned once its
        place in the row has moved onto the belt, so the gaps stay the same whatever the speed.
        Returns the landed objects, for empty_bins().
        """
        travelled, last = preload, self.get_clock().now()
        landed = {}  # name -> sim time first seen in a bin or on the floor, for empty_bins()
        for name, (cls, x, y, yaw) in zip(names, objects):
            # The objects move towards -y, so its place is now y - travelled.
            # Wait until that place is on the belt, and the belt is slow enough to land on.
            # A late object lands further down, at its place in the row, so the gaps stay.
            # The 1e-9 m: a place exactly at SPAWN_Y counts as on the belt despite rounding.
            while y - travelled > SPAWN_Y + 1e-9 or self.too_fast():
                rclpy.spin_once(self, timeout_sec=0.05)
                now = self.get_clock().now()
                travelled += self.belt_speed * (now - last).nanoseconds / 1e9
                last = now
            # After a long move its place may be past the camera's view: land it at the end
            # of the view instead. Lowering travelled moves the rest of the row back too.
            travelled = min(travelled, y - LAND_MIN_Y)
            if not self.spawn(name, cls, x, y - travelled, yaw):
                self.get_logger().error(f'Could not spawn {name} ({cls}).')
            # Each new object: empty what has lain in the bins long enough.
            self.empty_bins(landed)
        return landed

    def too_fast(self):
        """Return True if the belt runs too fast to drop an object on it (land_speed)."""
        # The small margin lets a belt set to exactly land_speed count as slow enough.
        return self.land_speed > 0 and self.belt_speed > self.land_speed + 1e-6

    def stop_belt(self):
        """Stop the belt, so the new objects lie still until a run starts it."""
        # A few times: the first message can come before the bridge connects.
        for _ in range(3):
            self.belt.publish(Float64(data=0.0))
            time.sleep(0.2)

    def read_last(self, record):
        """Return the objects listed in the last record file, or none if there is no file."""
        if not os.path.exists(record):
            return []
        with open(record) as f:
            return json.load(f)

    def remove(self, name):
        """Remove one object from Gazebo."""
        request = DeleteEntity.Request()
        request.entity.name = name
        request.entity.type = Entity.MODEL
        self.call(self.remove_client, request)

    def empty_bins(self, landed):
        """
        Remove the objects that have lain in a bin or on the floor for remove_after (sim s).

        landed: name -> the sim time it was first seen there (s). Objects still on the belt
        are never removed.
        """
        if self.remove_after <= 0:
            return
        now = self.get_clock().now().nanoseconds / 1e9
        positions, _ = gazebo_positions()
        for name, pose in positions.items():
            # Below the belt's surface: in a bin (its top is level with the belt) or on the floor.
            if name.startswith('obj_') and pose[2] < self.belt_z:
                landed.setdefault(name, now)
        for name in [n for n, t in landed.items() if now - t > self.remove_after]:
            self.remove(name)
            del landed[name]

    def spawn(self, name, cls, x, y, yaw):
        """Spawn one object of class `cls`, standing on the belt."""
        shape, mass, (ixx, iyy, izz), colour = OBJECTS[cls]
        length, width, height = SIZES[cls]
        if shape == 'box':
            geometry = f'<box><size>{length} {width} {height}</size></box>'
        else:
            geometry = (f'<cylinder><radius>{length / 2}</radius>'
                        f'<length>{height}</length></cylinder>')
        request = SpawnEntity.Request()
        request.entity_factory.name = name
        request.entity_factory.sdf = SDF.format(
            name=name, mass=mass, ixx=ixx, iyy=iyy, izz=izz,
            geometry=geometry, colour=colour)

        # Just above the belt, turned yaw around z.
        pose = request.entity_factory.pose
        pose.position.x = x
        pose.position.y = y
        pose.position.z = self.belt_z + height / 2 + 0.002
        pose.orientation.z = math.sin(yaw / 2)
        pose.orientation.w = math.cos(yaw / 2)
        return self.call(self.spawn_client, request)

    def run(self):
        """Replace the last stream: record the new one, remove the old one, then spawn."""
        self.stop_belt()
        record = self.get_parameter('record').value
        gap = self.get_parameter('gap').value
        objects = self.plan_row(self.get_parameter('seed').value,
                                self.get_parameter('count').value, gap)
        # The first first_batch objects start on the belt: the row is moved on this far (m).
        preload = (self.first_batch - 1) * gap

        # The last stream's objects, read before the record is overwritten.
        # New names after theirs: Gazebo removes the old objects a moment later,
        # and a name still in use cannot be spawned.
        last = self.read_last(record)
        first = max((int(o['name'].split('_')[1]) + 1 for o in last), default=0)
        names = [f'obj_{first + i}' for i in range(len(objects))]

        # The whole row first, so pick_place knows how many are coming. Before the
        # old objects go: pick_place reads it 5 s after the launch, and removing
        # up to 360 old objects can take longer than that.
        os.makedirs(os.path.dirname(record), exist_ok=True)
        with open(record, 'w') as f:
            json.dump([{'name': name, 'class': cls, 'x': x,
                        'y': min(y - preload, SPAWN_Y), 'yaw': yaw}
                       for name, (cls, x, y, yaw) in zip(names, objects)],
                      f, indent=2)
        self.get_logger().info(
            f'stream: {len(objects)} objects, written to {record}')
        for obj in last:
            self.remove(obj['name'])
        landed = self.stream(names, objects, preload)
        self.get_logger().info('stream: all objects spawned')
        # Keep emptying the bins until the run ends: the last objects are sorted long after
        # the last spawn, and a full bin lets new objects pile above its rim.
        while rclpy.ok() and self.remove_after > 0:
            rclpy.spin_once(self, timeout_sec=1.0)
            self.empty_bins(landed)


def main():
    """Spawn one stream, empty the bins until the run ends, then stop."""
    rclpy.init()
    node = Spawner()
    try:
        node.run()
    # The launch stops the spawner with Ctrl+C when pick_place ends.
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
