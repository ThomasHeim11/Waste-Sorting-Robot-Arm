"""
MoveIt's planning scene for pick_place.py: what the arm must not hit.

The belt and the bins are fixed obstacles. The other objects on the belt
are obstacles for each pick, and the grasped object is attached to the
gripper, so MoveIt plans the arm and what it carries around all of them.
"""

import math

from geometry_msgs.msg import Pose
from moveit_msgs.msg import AttachedCollisionObject, CollisionObject
from shape_msgs.msg import SolidPrimitive

# Footprints (x, y) of the belt and a bin as boxes (m); both reach the
# floor. The belt's centre x, from sorting.world.
BELT_SIZE = (0.3, 2.5)
BELT_X = 0.4
BIN_SIZE = (0.24, 0.24)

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

    def add_obstacles(self, bins, belt_z, bin_top):
        """
        Add the belt and bins as boxes.

        The objects are left out, since the gripper must reach them.
        """
        # Name: (size x, y, z), (centre x, y, z). Belt box: floor to surface.
        boxes = {'belt': ((*BELT_SIZE, belt_z), (BELT_X, 0.0, belt_z / 2))}
        for name, (x, y) in bins.items():
            boxes[f'bin_{name}'] = ((*BIN_SIZE, bin_top), (x, y, bin_top / 2))

        with self.monitor.read_write() as scene:
            for name, (size, centre) in boxes.items():
                scene.apply_collision_object(box(name, size, centre))
            scene.current_state.update()

    def avoid(self, objects):
        """
        Make objects on the belt obstacles.

        Replaces the last round's. Each is a box with its measured size,
        place and angle, so MoveIt plans the arm and the held object
        around them.
        """
        boxes = []
        for obj in objects:
            centre, size = obj.bbox.center, obj.bbox.size
            yaw = 2 * math.atan2(centre.orientation.z, centre.orientation.w)
            boxes.append((
                (size.x, size.y, size.z),
                (centre.position.x, centre.position.y, centre.position.z),
                yaw))
        self.set_obstacles(boxes)

    def set_obstacles(self, boxes):
        """
        Replace the belt objects with these boxes: (size, centre, yaw) each.

        Used by avoid() for still objects, and by pick_place.py for boxes
        that also cover where the moving belt takes an object.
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
        return True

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
        return True
