# Waste-Sorting Robot Arm: Moving Belt versus Stop-and-Go Belt

A UR5e arm in Gazebo sorts objects of four classes from a conveyor belt into four bins.
The project compares a belt that never stops with a stop-and-go belt that stops while the
arm sorts a batch of five objects. ACIT4820 course project, OsloMet.

![The sorting cell in Gazebo](docs/gazebo_cell.png)

## How it works

The overhead camera finds each object by its color and size. The red outline is the object,
and the green outline is the top that the arm grips.

![Camera image with the found objects](docs/camera_image.png)

MoveIt plans every move around the belt, the bins and the other objects, shown as boxes in RViz.

![Gazebo and the MoveIt planning scene in RViz](docs/rviz_planning_scene.png)

## Requirements

Ubuntu 24.04, ROS 2 Jazzy, Gazebo Sim 8 (Harmonic) and MoveIt 2.

## Download and build

```bash
mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src
git clone https://github.com/ThomasHeim11/Waste-Sorting-Robot-Arm.git garbage_sorter
cd ~/ros2_ws
rosdep install --from-paths src --ignore-src -y
colcon build --symlink-install
source install/setup.bash
```

## Run a test (40 objects, with the Gazebo window)

From `~/ros2_ws/src/garbage_sorter`:

```bash
# Stop-and-go belt
GUI=1 SEEDS=1 OBJECTS=40 REMOVE_AFTER=20 STOP_GO=1 SPEEDS="1.6" scripts/run_series.sh test_sg kp:=1.0

# Moving belt
GUI=1 SEEDS=1 OBJECTS=40 REMOVE_AFTER=20 SECONDS_APART=4 SPEEDS="0.4" scripts/run_series.sh test_mb kp:=1.0
```

A run takes about 4 minutes and ends with a summary. Results are saved in
`~/.ros/series/<name>_<speed>_s<seed>.csv`. A run whose file already exists is skipped, so
delete the file or use a new name to run it again. Leave out `GUI=1` to run without the window.

## Reproduce the main experiment

Ten runs of 50 objects per belt, seeds 2 to 11, each in a fresh simulation:

```bash
for s in 2 3 4 5 6 7 8 9 10 11; do SEEDS=$s OBJECTS=50 CAMERA_CHECK=1 REMOVE_AFTER=20 RUN_TIMEOUT=900 STOP_GO=1 SPEEDS="1.6" scripts/run_series.sh main_sg kp:=1.0; done
for s in 2 3 4 5 6 7 8 9 10 11; do SEEDS=$s OBJECTS=50 CAMERA_CHECK=1 REMOVE_AFTER=20 RUN_TIMEOUT=900 SECONDS_APART=4 SPEEDS="0.4" scripts/run_series.sh main_mb kp:=1.0; done
```

## Data and tables

The result files behind the report are in `results/`: one row per object, and one row per camera
detection in the `_camera` files. This prints every table in the report from them:

```bash
python3 scripts/summarize.py
```

The output is saved in `results/tables.txt`.

## If a run hangs at the start

Stop all ROS processes and clear the Fast DDS shared memory, then start again:

```bash
pkill -f "ros2 launch"; sleep 3; pkill -9 -f "/opt/ros/jazzy|ros2_ws/install|gz sim|ros2-daemon"
rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_*; ros2 daemon start
```