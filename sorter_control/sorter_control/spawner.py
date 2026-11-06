"""
Put a stream of waste objects on the moving belt, replacing the last one.

Removes the objects from the last run, then plans `count` objects in a
row, `gap` apart along the belt, each of a random class and at a random
place across it, from `seed`: the same seed always gives the same stream.
The whole row is written to a record file first (name, class and pose of
each object), so pick_place knows how many are coming; that file is the
ground truth for metrics.py.

The belt is too short for the whole row, so the spawner keeps running:
the objects that fit are spawned at once, the rest at the belt's upstream
end, each when the belt has made room for it. It stops when the last one
is spawned.

The belt is stopped first, in case the last run was stopped while it ran.

Services (through ros_gz_bridge):
    /world/sorting/create (ros_gz_interfaces/SpawnEntity)
    /world/sorting/remove (ros_gz_interfaces/DeleteEntity)

Publishes:
    /model/conveyor/link/base_link/track_cmd_vel (std_msgs/Float64): 0.

Subscribes:
    /model/conveyor/link/base_link/track_cmd_vel (std_msgs/Float64): the
        belt's speed, as pick_place sets it.

ROS parameters:
    seed (int): random seed for the classes and places.
    count (int): number of objects in the stream.
    gap (float): distance between objects along the belt (m).
    record (str): file the stream is written to (JSON).
    belt_z (float): height of the belt surface (m, config/cell.yaml).
    belt_topic (str): the topic that sets the belt's speed (config/cell.yaml).
"""

import json
import math
import os
import random
import time

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from ros_gz_interfaces.msg import Entity
from ros_gz_interfaces.srv import DeleteEntity, SpawnEntity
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

# The row starts in the see zone, ahead of the pick zone.
# New objects are spawned just inside the belt's upstream end (y = 1.25).
START_Y = 0.75
SPAWN_Y = 1.10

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
        self.declare_parameter('seed', 0)
        self.declare_parameter('count', 10)
        self.declare_parameter('gap', GAP)
        self.declare_parameter(
            'record', os.path.expanduser('~/.ros/sorter_objects.json'))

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

    def stream(self, names, objects):
        """
        Spawn each object of the row when the belt has room for it.

        Adds up how far the belt has moved (sim time × its speed). An
        object is spawned once its place in the row has moved onto the
        belt, so the gaps stay the same whatever the speed.
        """
        travelled, last = 0.0, self.get_clock().now()
        for name, (cls, x, y, yaw) in zip(names, objects):
            # The objects move towards -y, so its place is now y - travelled.
            while y - travelled > SPAWN_Y:
                rclpy.spin_once(self, timeout_sec=0.05)
                now = self.get_clock().now()
                travelled += self.belt_speed * (now - last).nanoseconds / 1e9
                last = now
            if not self.spawn(name, cls, x, y - travelled, yaw):
                self.get_logger().error(f'Could not spawn {name} ({cls}).')

    def stop_belt(self):
        """Stop the belt, so the new objects lie still until a run starts it."""
        # A few times: the first message can come before the bridge connects.
        for _ in range(3):
            self.belt.publish(Float64(data=0.0))
            time.sleep(0.2)

    def remove_last(self, record):
        """
        Remove the objects listed in the record file, if there is one.

        Return the first object number after theirs, for the new names.
        """
        if not os.path.exists(record):
            return 0
        with open(record) as f:
            last = json.load(f)
        for obj in last:
            request = DeleteEntity.Request()
            request.entity.name = obj['name']
            request.entity.type = Entity.MODEL
            self.call(self.remove_client, request)
        return max((int(o['name'].split('_')[1]) + 1 for o in last), default=0)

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
        """Replace the last stream: record the new one, then spawn it."""
        self.stop_belt()
        record = self.get_parameter('record').value
        objects = self.plan_row(self.get_parameter('seed').value,
                                self.get_parameter('count').value,
                                self.get_parameter('gap').value)

        # New names after the last stream's: Gazebo removes the old objects
        # a moment later, and a name still in use cannot be spawned.
        first = self.remove_last(record)
        names = [f'obj_{first + i}' for i in range(len(objects))]

        # The whole row first, so pick_place knows how many are coming.
        os.makedirs(os.path.dirname(record), exist_ok=True)
        with open(record, 'w') as f:
            json.dump([{'name': name, 'class': cls, 'x': x,
                        'y': min(y, SPAWN_Y), 'yaw': yaw}
                       for name, (cls, x, y, yaw) in zip(names, objects)],
                      f, indent=2)
        self.get_logger().info(
            f'stream: {len(objects)} objects, written to {record}')
        self.stream(names, objects)
        self.get_logger().info('stream: all objects spawned')


def main():
    """Spawn one stream and stop."""
    rclpy.init()
    node = Spawner()
    node.run()
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
