"""
Work out where and when to catch an object on the moving belt.

Predicts where an object is, and picks its catch point: where on the belt the gripper meets it.
Works out the grip heights, and checks that the arm will not hit another object.
"""

import math

# Objects on the belt move this way along y.
BELT_DIR = -1.0

# Half the gripper's size (m), across and along the belt (gripper.xacro: 0.14 x 0.05).
GRIPPER_HALF = (0.07, 0.025)

# Sides this close (m) count as square: the same width every 90 degrees.
SQUARE_TOLERANCE = 0.01

# catch_point()'s answer when the object will leave the pick zone before the arm gets there.
TOO_LATE = 'too late'


class CatchPlanner:
    """Catch points, grip heights and the collision check with other objects."""

    def __init__(self, arm, scene, clock, *, belt_speed, belt_z, belt_clearance, grip_depth,
                 catch_above, close_time, lift_time,
                 pick_start, pick_end, largest_half):
        """Remember the helpers and the values; pick_place.py declares and explains them."""
        self.arm = arm
        self.scene = scene
        self.clock = clock
        self.belt_speed = belt_speed
        self.belt_z = belt_z
        self.belt_clearance = belt_clearance
        self.grip_depth = grip_depth
        self.catch_above = catch_above
        self.close_time = close_time
        # The planned times of the last move above and move down (s), from lead().
        self.travel = 0.0
        self.down_time = 0.0
        self.lift_time = lift_time
        self.pick_start = pick_start
        self.pick_end = pick_end
        # An object is under the gripper this close to the catch point (across, along):
        # half the gripper plus half the largest object.
        self.under = (GRIPPER_HALF[0] + largest_half, GRIPPER_HALF[1] + largest_half)
        # The other objects during the current catch: obstacles for its moves.
        self.others = []
        # t_cal: what a catch takes beyond its planned moves, up to the closed fingers (s).
        # pick_place measures it in a practice catch before the belt starts.
        self.cal = 0.0
        # t_move: the planned moves of the last lead() (s), to above the object, then down.
        self.move = 0.0

    def predict(self, track, t):
        """Return where a tracked object is at sim time t (s): (x, y)."""
        # The belt carries it along y: where it was last seen, plus speed x time since then.
        return (track['x'],
                track['y'] + BELT_DIR * self.belt_speed * (t - track['t']))

    def arrival(self, track, y):
        """Return the sim time (s) the object's centre reaches y along the belt."""
        return track['t'] + (y - track['y']) / (BELT_DIR * self.belt_speed)

    def across(self, track):
        """Return the object's width across the belt (along x), for the grip."""
        if abs(track['length'] - track['width']) < SQUARE_TOLERANCE:
            return max(track['length'], track['width'])  # square or round
        # A turned rectangle: both sides add to the width along x.
        return (abs(track['length'] * math.cos(track['yaw']))
                + abs(track['width'] * math.sin(track['yaw'])))

    def grasp_z(self, track):
        """Return the grasp point's height for an object: fingertips grip_depth below its top."""
        # Never lower than belt_clearance over the belt, for flat objects.
        tips_z = max(track['top_z'] - self.grip_depth, self.belt_z + self.belt_clearance)
        return tips_z + self.arm.tip_below_grasp

    def lead(self, track, y):
        """
        Return the time the arm needs to catch an object at y along the belt (s), or None.

        MoveIt's planned times to above the object and down to it, plus t_cal.
        """
        z = track['top_z'] + self.catch_above
        times = self.arm.travel_time(track['x'], y, z, self.grasp_z(track), self.arm.grasp_yaw())
        if times is None:
            return None
        self.travel, self.down_time = times
        self.move = self.travel + self.down_time
        # t_lead = t_move + t_cal
        return self.move + self.cal

    def catch_point(self, track, now):
        """
        Return where and when to catch an object, (y, t).

        TOO_LATE if it will have left the pick zone. None if no plan was found: try again later.
        """
        # The catch point and the lead time depend on each other: a few rounds settle them.
        # First guess: where the object is now, kept inside the pick zone.
        y = min(max(self.predict(track, now)[1], self.pick_end), self.pick_start)
        for _ in range(3):
            # The time the arm needs until its fingers close at y.
            lead = self.lead(track, y)
            if lead is None:
                return None
            # Where the object is when the arm can be there, kept inside the pick zone:
            # a point past its end is out of reach, and IK would search for 1 s in vain.
            y = min(max(self.predict(track, now + lead)[1], self.pick_end), self.pick_start)
        y = self.predict(track, now + lead)[1]
        # Past the end of the pick zone by then: too late.
        if y < self.pick_end:
            # For the log: how much later than the end of the pick zone the arm would be (s).
            late = now + lead - self.arrival(track, self.pick_end)
            self.arm.node.get_logger().info(
                f"{track['class']}: too late by {late:.2f} s (the arm needs {lead:.2f} s)")
            return TOO_LATE
        # Not in the pick zone yet: wait for it at the start.
        y = min(y, self.pick_start)
        return y, self.arrival(track, y)

    def approach_z(self, track, catch_y, catch_t):
        """
        Return the grasp point's height above the catch point, where it waits and lifts to.

        catch_above over the tallest object under the gripper until the lift.
        """
        now = self.clock.seconds()
        lifted = catch_t + self.close_time + self.lift_time
        top = track['top_z']
        for other in self.others:
            x, y_now = self.predict(other, now)
            y_end = self.predict(other, lifted)[1]
            # Under the gripper if it is in line across the belt and crosses the catch point.
            near_x = abs(x - track['x']) < self.under[0]
            if near_x and y_end - self.under[1] <= catch_y <= y_now + self.under[1]:
                top = max(top, other['top_z'])
        return top + self.catch_above

    def can_grip(self, track, catch_y, catch_t):
        """
        Return True if the arm can grip the object without hitting another one.

        Checks the arm and open gripper at the catch point against the other objects,
        swept along the belt from going down until the lift.
        """
        # The joint angles the arm will have at the grip.
        yaw = self.arm.grasp_yaw()
        state = self.arm.ik_state(track['x'], catch_y, self.grasp_z(track), yaw)
        if state is None:
            return False
        # Fingers wide open, as they go down. A new state has them closed.
        state.set_to_default_values('gripper', 'open')
        state.update()
        # The others as boxes over the whole time near the belt.
        # The boxes stay in the scene, so the catch's moves avoid them too.
        self.avoid_tracks(
            self.others, catch_t - self.close_time - self.down_time,
            catch_t + self.close_time + self.lift_time)
        # Ask MoveIt if the robot in that state would touch anything in the scene.
        with self.arm.moveit.get_planning_scene_monitor().read_only() as scene:
            # '' checks the whole robot, fingers too. 'arm' leaves them out.
            return not scene.is_state_colliding(state, '', False)

    def avoid_tracks(self, tracks, t_from, t_to):
        """
        Make other objects obstacles for MoveIt, from t_from to t_to (sim time, s).

        Each box covers the strip the object sweeps along the belt in that time.
        """
        # How far the belt carries each object in that time.
        travel = self.belt_speed * (t_to - t_from)
        boxes = []
        for track in tracks:
            x, y = self.predict(track, t_from)
            # A square of the longest side, so the object's angle does not matter.
            side = max(track['length'], track['width'])
            height = track['top_z'] - self.belt_z
            # Box size (stretched along the belt by travel), centre and angle.
            boxes.append((
                (side, side + travel, height),
                (x, y + BELT_DIR * travel / 2, self.belt_z + height / 2),
                0.0))
        self.scene.set_obstacles(boxes)

    def obstacles_now(self):
        """Make the other objects obstacles where they are now, for the moves while holding."""
        now = self.clock.seconds()
        self.avoid_tracks(self.others, now, now)
