"""
MoveIt's planning scene for pick_place.py: what the arm must not hit.

The belt and the bins are fixed obstacles. The other objects on the belt
are obstacles for each pick. The grasped object is attached to the gripper,
so MoveIt plans the arm and what it carries around all of them.
"""

import math

from geometry_msgs.msg import Pose
from moveit_msgs.msg import AttachedCollisionObject, CollisionObject
from shape_msgs.msg import SolidPrimitive

# The gripper's links, which may touch the object they hold.
TOUCH_LINKS = ['gripper_base', 'left_finger', 'right_finger']


def box(name, size, centre, yaw=0.0):
    """Return a box CollisionObject in the world frame, turned yaw (rad)."""
    pose = Pose()
    pose.position.x, pose.position.y, pose.position.z = centre
    pose.orientation.z = math.sin(yaw / 2)
    pose.orientation.w = math.cos(yaw / 2)

    obstacle = CollisionObject()
    obstacle.header.frame_id = 'world'
    obstacle.id = name
    obstacle.operation = CollisionObject.ADD
    obstacle.primitives.append(
        SolidPrimitive(type=SolidPrimitive.BOX, dimensions=list(size)))
    obstacle.primitive_poses.append(pose)
    return obstacle


class Scene:
    """Keep MoveIt's planning scene in step with the belt and the gripper."""

    def __init__(self, moveit):
        """Use MoveIt's planning scene; no objects on the belt yet."""
        self.monitor = moveit.get_planning_scene_monitor()
        self.belt_objects = []

    def add_obstacles(self, bins, bin_half, bin_top, belt_x, belt_z, belt_width, belt_end_y):
        """
        Add the belt and bins as boxes that reach the floor.

        The objects are left out, since the gripper must reach them.
        """
        # Name: (size x, y, z), (centre x, y, z). Belt box: floor to surface.
        # The belt where the arm works: y = -1.25 to 1.25. Upstream of that (in the world
        # up to y = 1.85), the arm never goes.
        boxes = {'belt': ((belt_width, -2 * belt_end_y, belt_z), (belt_x, 0.0, belt_z / 2))}
        for name, (x, y) in bins.items():
            size = (2 * bin_half, 2 * bin_half, bin_top)
            boxes[f'bin_{name}'] = (size, (x, y, bin_top / 2))

        with self.monitor.read_write() as scene:
            for name, (size, centre) in boxes.items():
                scene.apply_collision_object(box(name, size, centre))
            scene.current_state.update()

    def set_obstacles(self, boxes):
        """
        Replace the belt objects with these boxes: (size, centre, yaw) each.

        pick_place.py makes each box cover where the belt takes the object
        during a pick, so MoveIt plans the arm and the held object around
        them.
        """
        old, self.belt_objects = self.belt_objects, []
        with self.monitor.read_write() as scene:
            for name in old:
                scene.apply_collision_object(
                    CollisionObject(id=name, operation=CollisionObject.REMOVE))
            for i, (size, centre, yaw) in enumerate(boxes):
                name = f'belt_object_{i}'
                scene.apply_collision_object(box(name, size, centre, yaw))
                self.belt_objects.append(name)
            scene.current_state.update()

    def attach(self, size, centre, yaw):
        """
        Attach the grasped object to the gripper.

        MoveIt then plans with the object hanging under the gripper and
        keeps it clear of the belt and the bins. The gripper may touch it.
        """
        held = AttachedCollisionObject()
        held.link_name = 'grasp_point'
        held.object = box('held_object', size, centre, yaw)
        held.touch_links = TOUCH_LINKS
        with self.monitor.read_write() as scene:
            scene.process_attached_collision_object(held)
            scene.current_state.update()

    def detach(self):
        """Detach the released object and remove it from the scene."""
        # Detaching puts the object back in the world; then remove it there.
        held = AttachedCollisionObject()
        held.link_name = 'grasp_point'
        held.object.id = 'held_object'
        held.object.operation = CollisionObject.REMOVE
        gone = CollisionObject()
        gone.id = 'held_object'
        gone.operation = CollisionObject.REMOVE
        with self.monitor.read_write() as scene:
            scene.process_attached_collision_object(held)
            scene.apply_collision_object(gone)
            scene.current_state.update()
