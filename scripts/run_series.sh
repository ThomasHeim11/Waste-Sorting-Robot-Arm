#!/usr/bin/env bash
# Run one experiment setting over all belt speeds and seeds, headless.
#
# Starts sim.launch.xml once. Then one run.launch.xml per speed and seed.
# The gap between objects is speed x SECONDS_APART, so every speed gets the same time per object.
#
# Usage:
#   scripts/run_series.sh <setting> [sim launch args...]
# Examples:
#   scripts/run_series.sh base
#   scripts/run_series.sh inpos_off in_position:=false
#   scripts/run_series.sh kp05 kp:=0.5                         # write Kp with a decimal point
#   scripts/run_series.sh fps5 camera_rate:=5
#   scripts/run_series.sh res1280 camera_width:=1280 camera_height:=960
#   SEEDS="1" SPEEDS="0.1" scripts/run_series.sh test        # one short run
#   GUI=1 scripts/run_series.sh base                           # with the Gazebo window
#   SECONDS_APART=5 OBJECTS=10 SPEEDS="0.05" scripts/run_series.sh close5s   # closer objects
#   CAMERA_CHECK=1 scripts/run_series.sh base                  # also log camera error and lag
#   OBJECTS=360 REMOVE_AFTER=20 RUN_TIMEOUT=3600 scripts/run_series.sh long   # 30-min runs
#
# Results: ~/.ros/series/<setting>_<speed>_s<seed>.csv, logs in ~/.ros/series/logs/.
# A finished run (OBJECTS rows) is skipped on a rerun, so a stopped series can resume.

SETTING=${1:?usage: run_series.sh <setting> [sim launch args...]}
shift
SPEEDS=${SPEEDS:-"0.05 0.1 0.15 0.2 0.25 0.3"}
SEEDS=${SEEDS:-"1 2 3"}
GUI=${GUI:-0}       # 1: open the Gazebo window too (for watching; costs CPU)
SECONDS_APART=${SECONDS_APART:-7}   # time between objects at every speed (s)
OBJECTS=${OBJECTS:-10}              # objects per run
CAMERA_CHECK=${CAMERA_CHECK:-0}     # 1: also log the camera's position error and lag
REMOVE_AFTER=${REMOVE_AFTER:-0}     # remove each object this long after it lands in a bin (s); 0: never
RUN_TIMEOUT=${RUN_TIMEOUT:-600}     # stop a run that hangs (wall time, s)
STOP_GO=${STOP_GO:-0}               # 1: stop-and-go belt, objects STOP_GO_GAP apart
STOP_GO_GAP=0.18                    # objects apart on a stop-and-go belt (m): 5 fit the pick zone

# pick_place needs the sim's Kp for the metric's grip lag.
KP_ARG=""
for arg in "$@"; do
    [[ $arg == kp:=* ]] && KP_ARG=$arg
done

SCRIPTS=$(cd "$(dirname "$0")" && pwd)
# The workspace: this script is in <workspace>/src/<repository>/scripts.
WS=$(cd "$SCRIPTS/../../.." && pwd)
CELL=$WS/install/sorter_bringup/share/sorter_bringup/config/cell.yaml
OUT=~/.ros/series
LOGS=$OUT/logs
mkdir -p "$LOGS"

source /opt/ros/jazzy/setup.bash
source "$WS/install/setup.bash"

# Our own sim must be the only one: two sims share the same topics.
if pgrep -f "gz sim" > /dev/null; then
    echo "A Gazebo sim is already running. Stop it first."
    exit 1
fi

# Each launch in its own process group, so one kill stops it and its children.
start() {
    local log=$1; shift
    setsid "$@" > "$log" 2>&1 &
    echo $!
}

# Stop each group, give it 10 s to shut down, then kill what is left.
# SIGTERM, not SIGINT: a script's background jobs ignore SIGINT. ROS 2 shuts down on both.
stop() {
    for pid in "$@"; do
        kill -TERM -- "-$pid" 2> /dev/null
    done
    for pid in "$@"; do
        for _ in $(seq 20); do
            kill -0 "$pid" 2> /dev/null || break
            sleep 0.5
        done
        kill -KILL -- "-$pid" 2> /dev/null
    done
}

# Prints one line per object as metrics.py writes its row (about one pick late).
ROW_PY=$(cat <<'EOF'
import csv, sys
from sorter_control.helpers.metrics import COLUMNS
for row in csv.DictReader(sys.stdin, fieldnames=COLUMNS):
    if row["run"] == "run":
        continue  # the header
    grip = row["grip_error_mm"] or "-"
    why = f" ({row['failure']})" if row["failure"] else ""
    flag = "" if row["correct_bin"] == "1" else "  <-- NOT IN ITS BIN"
    print(f"    = {row['object']} {row['true_class']}: grip error {grip} mm, "
          f"ended in {row['final_place']}{why}{flag}", flush=True)
EOF
)

# Live view of one run in this terminal: key pick_place lines and each object's result.
# Sets WATCH_PID. Not called as $(...): that would wait for the view's output to end.
watch_run() {
    setsid bash -c '
        tail -F "$1" 2> /dev/null | grep --line-buffered -E \
            "grip lag|finger gap|in its bin|missed|too close|failed|ERROR" \
            | grep --line-buffered -v "process has died" | sed -u "s/.*\]: /    /" &
        tail -F "$2" 2> /dev/null | python3 -u -c "$3"
    ' _ "$1" "$2" "$ROW_PY" &
    WATCH_PID=$!
}

# One summary line per run, from its CSV, and one for the camera if it was logged.
summarize() {
    python3 - "$1" "$2" <<'EOF'
import csv, os, statistics, sys
rows = list(csv.DictReader(open(sys.argv[1])))
grips = [float(r["grip_error_mm"]) for r in rows if r["grip_error_mm"]]
ok = sum(r["correct_bin"] == "1" for r in rows)
mean = f"{statistics.mean(grips):.1f}" if grips else "-"
# Sorted per minute: objects in their bin over the run's sim time (the sum of time per object).
span = sum(float(r["time_per_object_s"]) for r in rows if r["time_per_object_s"])
rate = f"{ok * 60 / span:.1f}" if span else "-"
# Time per pick: the median sim time from the first move to the last, per gripped object.
picks = [float(r["cycle_time_s"]) for r in rows if r["cycle_time_s"] and r["grip_error_mm"]]
pick = f"{statistics.median(picks):.1f}" if picks else "-"
print(f"    in its bin {ok}/{len(rows)}, grip error mean {mean} mm, "
      f"sorted per minute {rate}, time per pick {pick} s")
# Why the rest failed: the two reasons metrics.py writes (dropped / too late).
lost = [r for r in rows if r["correct_bin"] != "1"]
dropped = sum(r.get("reason") == "dropped" for r in lost)
late = sum(r.get("reason") == "too late" for r in lost)
print(f"    not sorted: dropped {dropped}, too late {late}")
# The camera: median position error and lag over all detections (camera_check.py).
if sys.argv[2] and os.path.exists(sys.argv[2]):
    cam = list(csv.DictReader(open(sys.argv[2])))
    err = [float(r["error_mm"]) for r in cam if r["error_mm"]]
    lag = [float(r["lag_ms"]) for r in cam]
    med = lambda v: f"{statistics.median(v):.1f}" if v else "-"
    print(f"    camera: position error {med(err)} mm, lag {med(lag)} ms "
          f"({len(cam)} detections)")
EOF
}

SIM_PID=""
RUN_PID=""
WATCH_PID=""
CAM_PID=""
# A second Ctrl+C (or closing the terminal) must not cut the cleanup short: pick_place
# hangs in MoveIt's shutdown, and only stop()'s final kill -KILL ends it.
cleanup() {
    trap '' INT TERM HUP
    echo "== stopping (up to 40 s, Ctrl+C is ignored now)"
    stop $WATCH_PID $CAM_PID $RUN_PID $SIM_PID
}
trap cleanup EXIT
trap 'exit 130' INT TERM HUP

echo "== $SETTING: speeds [$SPEEDS], seeds [$SEEDS]"
SIM_PID=$(start "$LOGS/${SETTING}_sim.log" \
    ros2 launch sorter_bringup sim.launch.xml headless:=$([ "$GUI" = 1 ] && echo false || echo true) \
    rviz:=false "$@")

# Ready when the gripper controller publishes its state.
for _ in $(seq 60); do
    timeout 3 ros2 topic echo --once /gripper_controller/controller_state > /dev/null 2>&1 && break
    sleep 2
done
sleep 5

total=$(( $(wc -w <<< "$SPEEDS") * $(wc -w <<< "$SEEDS") ))
n=0
for speed in $SPEEDS; do
    gap=$(python3 -c "print(round($speed * $SECONDS_APART, 3))")
    # Stop-and-go: a fixed distance apart, so a batch fills the pick zone at every speed.
    [ "$STOP_GO" = 1 ] && gap=$STOP_GO_GAP
    for seed in $SEEDS; do
        n=$((n + 1))
        run="${SETTING}_${speed}_s${seed}"
        results="$OUT/$run.csv"
        if [ -f "$results" ]; then
            echo "[$n/$total] $run: done already, skipped"
            continue
        fi

        # Results go to a temporary file; it is kept only if the run finished.
        partial="$OUT/.$run.csv"
        rm -f "$partial"
        echo "[$n/$total] $run"
        watch_run "$LOGS/$run.log" "$partial"
        # The camera logger listens during the run; it is stopped when the run ends.
        camera="$OUT/.${run}_camera.csv"
        rm -f "$camera"
        if [ "$CAMERA_CHECK" = 1 ]; then
            CAM_PID=$(start "$LOGS/${run}_camera.log" python3 "$SCRIPTS/camera_check.py" \
                --ros-args --params-file "$CELL" -p out:="$camera")
        fi
        # The launch ends by itself when pick_place ends.
        RUN_PID=$(start "$LOGS/$run.log" timeout -s INT "$RUN_TIMEOUT" \
            ros2 launch sorter_bringup run.launch.xml belt_speed:="$speed" gap:="$gap" \
            seed:="$seed" count:="$OBJECTS" remove_after:="$REMOVE_AFTER" run:="$run" \
            stop_go:="$([ "$STOP_GO" = 1 ] && echo true || echo false)" \
            results:="$partial" $KP_ARG)
        # Poll, not wait: Ctrl+C then stops the script at once.
        while kill -0 "$RUN_PID" 2> /dev/null; do
            sleep 1
        done
        RUN_PID=""
        sleep 1  # let the last rows print
        stop $WATCH_PID $CAM_PID
        WATCH_PID=""
        CAM_PID=""
        [ -f "$partial" ] && summarize "$partial" "$camera"

        # pick_place ends with a harmless segfault, so count the rows instead of the exit code.
        rows=0
        [ -f "$partial" ] && rows=$(( $(wc -l < "$partial") - 1 ))
        if [ "$rows" -eq "$OBJECTS" ]; then
            mv "$partial" "$results"
            [ -f "$camera" ] && mv "$camera" "$OUT/${run}_camera.csv"
            echo "[$n/$total] $run: $rows rows"
        else
            mv "$partial" "$OUT/${run}_incomplete.csv" 2> /dev/null
            [ -f "$camera" ] && mv "$camera" "$OUT/${run}_camera_incomplete.csv"
            echo "[$n/$total] $run: INCOMPLETE ($rows of $OBJECTS rows), see $LOGS/$run.log"
        fi
    done
done
echo "== $SETTING finished"
