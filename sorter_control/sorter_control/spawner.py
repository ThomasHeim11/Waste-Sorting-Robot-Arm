"""
Put a set of waste objects on the belt, replacing the last set.

Removes the objects from the last run, spawns the new set in Gazebo and
writes it to a record file: name, class and pose of each object. That
file is the ground truth for metrics.py.

Sets:
    fixed: the four test objects, one per class, always in the same place.
        Used for the experiment, so every speed gets the same objects.
    random: one object of each class, in random places and at random
        angles on the belt, from `seed`. The same seed always gives the
        same set.

With area upstream (for the moving belt), the set is instead one object
of each class in a row upstream of the camera, for the belt to carry in.

The belt is stopped first, in case the last run was stopped while it ran.

Services (through ros_gz_bridge):
    /world/sorting/create (ros_gz_interfaces/SpawnEntity)
    /world/sorting/remove (ros_gz_interfaces/DeleteEntity)

Publishes:
    /model/conveyor/link/base_link/track_cmd_vel (std_msgs/Float64): 0.

ROS parameters:
    set (str): fixed or random.
    area (str): belt (in the camera's view) or upstream (moving belt).
    seed (int): random seed for the random set, or the upstream order.
    record (str): file the spawned set is written to (JSON).
"""

import json
import math
import os
import random
import time

import rclpy
from rclpy.node import Node
from ros_gz_interfaces.msg import Entity
from ros_gz_interfaces.srv import DeleteEntity, SpawnEntity
from std_msgs.msg import Float64

# Height of the belt surface in the world frame (m).
BELT_Z = 0.4

# Per class: geometry (SDF), height (m), mass (kg), inertia (ixx, iyy,
# izz) and colour (RGBA). The same objects as the bins' colours.
OBJECTS = {
    'plastic': ('<box><size>0.06 0.06 0.06</size></box>',
                0.06, 0.05, (3.0e-5, 3.0e-5, 3.0e-5), '0.1 0.3 0.9 1'),
    'paper': ('<box><size>0.10 0.07 0.04</size></box>',
              0.04, 0.03, (1.6e-5, 2.9e-5, 3.7e-5), '0.6 0.4 0.2 1'),
    'metal': ('<cylinder><radius>0.033</radius><length>0.12</length></cylinder>',
              0.12, 0.05, (7.4e-5, 7.4e-5, 2.7e-5), '0.6 0.6 0.6 1'),
    'glass': ('<cylinder><radius>0.035</radius><length>0.15</length></cylinder>',
              0.15, 0.2, (4.4e-4, 4.4e-4, 1.2e-4), '0.2 0.7 0.3 1'),
}

# The fixed set: class, x, y (m) and yaw (rad), the old test positions.
FIXED = [
    ('plastic', 0.35, -0.30, 0.0),
    ('paper', 0.45, -0.10, 0.0),
    ('metal', 0.35, 0.10, 0.0),
    ('glass', 0.45, 0.30, 0.0),
]

# Where random objects may go: inside the belt and the camera's view,
# and this far apart so the open gripper fits between them (m).
AREA_X = (0.33, 0.47)
AREA_Y = (-0.30, 0.30)
SPACING = 0.13

# Moving belt: one of each class in a row; the belt carries them past the
# camera to the arm. Far enough apart (m) that the arm is done with one
# before the next arrives: 0.35 m / 0.02 m/s = 17.5 s per object. The first
# starts in the camera's view, 0.40 m before the catch line (y = -0.55),
# so a run does not begin with a long wait.
UPSTREAM_X = 0.40
UPSTREAM_Y = (-0.15, 0.20, 0.55, 0.90)

# Paper lies along the belt, so its short side (7 cm) is across it, where
# the gripper closes. The rest are square or round.
UPSTREAM_YAW = {'paper': math.pi / 2}

# The belt's speed (m/s), through ros_gz_bridge.
BELT_TOPIC = '/model/conveyor/link/base_link/track_cmd_vel'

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
    """Replace the objects on the belt with a fixed or random set."""

    def __init__(self):
        """Declare the parameters and connect to Gazebo's services."""
        super().__init__('spawner')
        self.declare_parameter('set', 'fixed')
        self.declare_parameter('area', 'belt')
        self.declare_parameter('seed', 0)
        self.declare_parameter(
            'record', os.path.expanduser('~/.ros/sorter_objects.json'))

        self.spawn_client = self.create_client(
            SpawnEntity, '/world/sorting/create')
        self.remove_client = self.create_client(
            DeleteEntity, '/world/sorting/remove')
        self.belt = self.create_publisher(Float64, BELT_TOPIC, 10)

    def call(self, client, request):
        """Call a service and wait for the answer. Return True on success."""
        client.wait_for_service()
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self, future)
        return future.result() is not None and future.result().success

    def random_set(self, seed):
        """
        Return one object of each class, at random places and angles.

        Places closer than SPACING to an earlier object are drawn again.
        """
        rng = random.Random(seed)
        objects = []
        for cls in OBJECTS:
            for _ in range(1000):
                x = rng.uniform(*AREA_X)
                y = rng.uniform(*AREA_Y)
                if all(math.dist((x, y), (o[1], o[2])) >= SPACING
                       for o in objects):
                    yaw = rng.uniform(-math.pi / 2, math.pi / 2)
                    objects.append((cls, x, y, yaw))
                    break
        return objects

    def upstream_set(self, seed):
        """
        Return one object of each class in a row upstream of the camera.

        Seed 0 keeps the classes in a fixed order; any other seed shuffles
        them, the same way every time.
        """
        classes = list(OBJECTS)
        if seed:
            random.Random(seed).shuffle(classes)
        return [(cls, UPSTREAM_X, y, UPSTREAM_YAW.get(cls, 0.0))
                for cls, y in zip(classes, UPSTREAM_Y)]

    def stop_belt(self):
        """Stop the belt, so the new set lies still until a run starts it."""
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
        geometry, height, mass, (ixx, iyy, izz), colour = OBJECTS[cls]
        request = SpawnEntity.Request()
        request.entity_factory.name = name
        request.entity_factory.sdf = SDF.format(
            name=name, mass=mass, ixx=ixx, iyy=iyy, izz=izz,
            geometry=geometry, colour=colour)

        # Just above the belt, turned yaw around z.
        pose = request.entity_factory.pose
        pose.position.x = x
        pose.position.y = y
        pose.position.z = BELT_Z + height / 2 + 0.002
        pose.orientation.z = math.sin(yaw / 2)
        pose.orientation.w = math.cos(yaw / 2)
        return self.call(self.spawn_client, request)

    def run(self):
        """Replace the last set with the new one and record it."""
        self.stop_belt()

        which = self.get_parameter('set').value
        record = self.get_parameter('record').value
        seed = self.get_parameter('seed').value
        if self.get_parameter('area').value == 'upstream':
            which = 'upstream'
            objects = self.upstream_set(seed)
        elif which == 'fixed':
            objects = FIXED
        else:
            objects = self.random_set(seed)

        # New names after the last set's: Gazebo removes the old objects
        # a moment later, and a name still in use cannot be spawned.
        first = self.remove_last(record)

        # Spawn and remember each object: the ground truth for metrics.py.
        spawned = []
        for i, (cls, x, y, yaw) in enumerate(objects):
            name = f'obj_{first + i}'
            if self.spawn(name, cls, x, y, yaw):
                spawned.append({'name': name, 'class': cls,
                                'x': x, 'y': y, 'yaw': yaw})
            else:
                self.get_logger().error(f'Could not spawn {name} ({cls}).')

        os.makedirs(os.path.dirname(record), exist_ok=True)
        with open(record, 'w') as f:
            json.dump(spawned, f, indent=2)
        self.get_logger().info(
            f'{which} set: {len(spawned)} objects, written to {record}')


def main():
    """Spawn one set and stop."""
    rclpy.init()
    node = Spawner()
    node.run()
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
