# Garbage sorter — todo

Build order. Each phase ends with something that runs.

## Phase 0: Setup (week 1)

- [x] Install the stacks:
  ```bash
  sudo apt install ros-jazzy-moveit ros-jazzy-ur-description \
    ros-jazzy-gz-ros2-control ros-jazzy-ros2-controllers ros-jazzy-cv-bridge
  ```
- [x] Create the packages inside `garbage_sorter/`: `sorter_description`, `sorter_bringup`, `sorter_control` (all `ament_python`). `sorter_moveit_config` is generated in Phase 2
- [x] Ask the TA which build types and layout they used, and match it
- [x] Build the empty packages to confirm `colcon` finds them

## Phase 1: One arm in Gazebo (weeks 1–2)

- [x] `sorter_description`: a torso link, plus **one** UR arm from `ur_description` mounted on it
- [x] Add the `ros2_control` tags and the `gz_ros2_control` plugin
- [x] `sorter_bringup`: a world with a table and four bins (the table is a conveyor belt, stopped by default)
- [x] A launch file: Gazebo + robot + controllers + RViz
- [x] Check: joint commands move the arm in Gazebo

## Phase 2: MoveIt (week 2)

- [x] Run the MoveIt Setup Assistant and save to `sorter_moveit_config/`
- [x] Planning group `arm`, plus the collision matrix
- [ ] Add `move_group` to the launch
- [ ] Check: drag the arm to a target in RViz, plan, execute, and see it move in Gazebo

## Phase 3: Camera and perception (week 3)

- [ ] Add an overhead camera to the URDF or world, and bridge `/image` to ROS 2
- [ ] Spawn a few simple objects on the table
- [ ] `perception.py`: HSV threshold → contours → centroid, area, class
- [ ] Camera calibration: pixel → (x, y) on the table, in the world frame
- [ ] Check: it prints the correct world position of each object

## Phase 4: Pick and place = the C baseline (weeks 3–4)

- [ ] `suction.py`: attach/detach objects with Gazebo's detachable joint. Test on one cube first
- [ ] `pick_place.py`: approach above → descend → suction on → lift → move to the bin → release
- [ ] `spawner.py`: spawn objects at random positions and orientations
- [ ] `metrics.py`: log each attempt with its result, time and failure reason
- [ ] Check: it sorts a table of objects into the right bins on its own
- [ ] Measure: single-arm success rate and throughput. This is the baseline. Save the numbers.

**This is the C.**

## Phase 5: Waste classes (week 5)

- [ ] Four classes from primitives: plastic, paper, metal, glass
- [ ] Shape features: aspect ratio, solidity, area
- [ ] Include one deliberately hard-to-separate pair
- [ ] Measure: confusion matrix over N objects

## Phase 6: Second arm and allocation (weeks 5–6)

- [ ] Second arm with prefixes `left_` / `right_` on the shared torso
- [ ] Rerun the Setup Assistant with two planning groups in one `move_group`
- [ ] `allocator.py`, naive version: nearest arm wins
- [ ] `allocator.py`, our version: load balancing + reach awareness
- [ ] Measure: throughput for 1 arm, 2 arms naive, and 2 arms with ours

**This is the A core.**

## Phase 7: Moving belt (week 7, bonus)

- [ ] `spawner.py` steps object poses along the belt, with speed as a parameter
- [ ] Predict each object's position at grasp time
- [ ] Measure: success rate against belt speed

## Phase 8: Report and presentation (weeks 7–8)

- [ ] Write the report in IMRaD form, 4,000–6,000 words
- [ ] Add a section on own work vs reused work
- [ ] Add an AI declaration
- [ ] Record a demo video
- [ ] Prepare a 10-minute presentation

## Throughout

- [ ] Keep a running note of what we wrote, what we configured, and what we reused
- [ ] Save the numbers from every measurement as we go, rather than reconstructing them later

## Notes

### World
- Hinder: box, cylinder


- Two robots arm have diffrent id. 
- 6 axes of robot arm?