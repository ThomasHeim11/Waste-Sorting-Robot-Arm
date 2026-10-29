# Scoping: garbage sorter (ACIT4820)

## Mission
Sort colour-coded waste objects from a belt into their bins.

## Deadlines
| Date | What |
|---|---|
| 8 Nov | Assignment 4 due |
| **12 Nov** | **Own target: implementation done + first draft of the report** |
| 30 Nov | Last build day is over: only runs, figures and writing after this |
| 2 Dec 23:59 | Report due |
| 7 Dec | Talk |

## Scope
| | |
|---|---|
| **New world** | Belt (standing still), four bins, test objects |
| **New sensor** | Overhead RGB-D camera (colour + depth) |
| **New loop** | `pick_place.py`: see → grasp → place in the correct bin |
| **Borrowed** | UR5e (`ur_description`), MoveIt 2, ros2_control, Gazebo, `ros_gz`, OpenCV, `image_geometry`, tf2 |
| **Written** | Perception + calibration, own parallel gripper, `pick_place.py`, `metrics.py` (logging) |

## Faked on purpose (declared in Methods and Discussion)
| Fake | Why |
|---|---|
| Waste class = colour | Colour stands in for material recognition (as in Kujala et al. 2016) |
| Grasp straight down from above | Objects lie on a flat belt; no grasp planning needed |
| Camera calibration from Gazebo's exact values | Lens and pose are known in simulation; a real robot needs checkerboard / hand-eye calibration |
| Belt stands still | Isolates arm precision; matches "objects on a table" in the task |
| Grip locked with the detachable joint (only if needed) | Friction grasps can slip in Gazebo |

## Experiment
| | |
|---|---|
| **Question** | How does the arm's speed affect grasp precision, correct-bin rate and cycle time? |
| **Parameter swept** | MoveIt velocity scaling: 20 / 40 / 70 / 100 % |
| **Numbers reported** | Grip precision (mm, gripper vs object centre at grasp), correct bin (%), cycle time (s) |
| **Runs** | 4 speeds × 5 runs × 4 objects = 80 picks; failed runs kept in the table as DNF |
| **Logging** | `metrics.py` writes one CSV row per object, built together with `pick_place.py` |

## Plan
| When | What |
|---|---|
| 27 Oct – 1 Nov | Depth camera, `pick_place.py` on the still belt + `metrics.py` = the C |
| 2 – 6 Nov | Run the experiment, make the figures |
| 7 – 12 Nov | First draft of the report (Assignment 4 due 8 Nov) |
| 13 – 29 Nov | Buffer: fixes, re-runs, polish; extras only if everything is solid |
| 30 Nov – 2 Dec | Final writing, submit |

## Only if time (otherwise future work)
1. Belt that moves all the time ("wait and catch")
2. Shape features + a same-colour hard pair + confusion matrix
3. Throwing instead of placing
4. Two arms

## Done
Robot + ros2_control, MoveIt, overhead camera, perception (HSV), camera calibration (1–38 mm error), own gripper (open/close, friction, MoveIt group).
