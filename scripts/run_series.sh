#!/usr/bin/env bash
# Run one experiment setting over all belt speeds and seeds, headless.
#
# Starts the sim and perception once. Then per speed and seed: spawner, tracker, pick_place.
# The gap between objects is speed x 7 s, so every speed gets the same time per object.
#
# Usage:
#   scripts/run_series.sh <setting> [sim launch args...]
# Examples:
#   scripts/run_series.sh base
#   scripts/run_series.sh inpos_off in_position:=false
#   SEEDS="1" SPEEDS="0.1" scripts/run_series.sh test        # one short run
#   PICK_PARAMS="-p some_param:=false" scripts/run_series.sh some_try
#   GUI=1 scripts/run_series.sh base                           # with the Gazebo window
#   SECONDS_APART=5 OBJECTS=10 SPEEDS="0.05" scripts/run_series.sh close5s   # closer objects
#
# Results: ~/.ros/series/<setting>_<speed>_s<seed>.csv, logs in ~/.ros/series/logs/.
# A finished run (10 rows) is skipped on a rerun, so a stopped series can resume.

SETTING=${1:?usage: run_series.sh <setting> [sim launch args...]}
shift
SPEEDS=${SPEEDS:-"0.05 0.1 0.15 0.2 0.25 0.3"}
SEEDS=${SEEDS:-"1 2 3"}
PICK_PARAMS=${PICK_PARAMS:-""}
GUI=${GUI:-0}       # 1: open the Gazebo window too (for watching; costs CPU)
SECONDS_APART=${SECONDS_APART:-7}   # time between objects at every speed (s)
OBJECTS=${OBJECTS:-10}              # objects per run
RUN_TIMEOUT=600     # stop a run that hangs (s)

WS=~/Documents/ACIT4820/Assignments/ros2_ws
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

# Each node in its own process group, so one kill stops it and its children.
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
from sorter_control.metrics import COLUMNS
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
            "grip lag|finger gap|in its bin|missed|too close|failed|ERROR" | sed -u "s/.*\]: /    /" &
        tail -F "$2" 2> /dev/null | python3 -u -c "$3"
    ' _ "$1" "$2" "$ROW_PY" &
    WATCH_PID=$!
}

# One summary line per run, from its CSV.
summarize() {
    python3 - "$1" <<'EOF'
import csv, statistics, sys
rows = list(csv.DictReader(open(sys.argv[1])))
grips = [float(r["grip_error_mm"]) for r in rows if r["grip_error_mm"]]
ok = sum(r["correct_bin"] == "1" for r in rows)
mean = f"{statistics.mean(grips):.1f}" if grips else "-"
print(f"    in its bin {ok}/{len(rows)}, grip error mean {mean} mm")
EOF
}

SIM_PID=""
PERCEPTION_PID=""
cleanup() {
    stop $PERCEPTION_PID $SIM_PID
}
trap cleanup EXIT
trap 'exit 130' INT TERM

echo "== $SETTING: speeds [$SPEEDS], seeds [$SEEDS]"
SIM_PID=$(start "$LOGS/${SETTING}_sim.log" \
    ros2 launch sorter_bringup sim.launch.xml headless:=$([ "$GUI" = 1 ] && echo false || echo true) \
    rviz:=false "$@")

# Ready when the gripper controller publishes its state.
for _ in $(seq 60); do
    timeout 3 ros2 topic echo --once /gripper_controller/controller_state > /dev/null 2>&1 && break
    sleep 2
done
PERCEPTION_PID=$(start "$LOGS/${SETTING}_perception.log" ros2 run sorter_control perception)
sleep 5

total=$(( $(wc -w <<< "$SPEEDS") * $(wc -w <<< "$SEEDS") ))
n=0
for speed in $SPEEDS; do
    gap=$(python3 -c "print(round($speed * $SECONDS_APART, 3))")
    for seed in $SEEDS; do
        n=$((n + 1))
        run="${SETTING}_${speed}_s${seed}"
        results="$OUT/$run.csv"
        if [ -f "$results" ]; then
            echo "[$n/$total] $run: done already, skipped"
            continue
        fi

        # The spawner writes the stream first, then keeps spawning; wait for the write.
        spawner_log="$LOGS/${run}_spawner.log"
        SPAWNER_PID=$(start "$spawner_log" \
            ros2 run sorter_control spawner --ros-args -p gap:="$gap" -p seed:="$seed" \
            -p count:="$OBJECTS")
        for _ in $(seq 60); do
            grep -q "stream:" "$spawner_log" 2> /dev/null && break
            sleep 1
        done
        TRACKER_PID=$(start "$LOGS/${run}_tracker.log" ros2 run sorter_control tracker)
        sleep 2

        # Results go to a temporary file; it is kept only if the run finished.
        partial="$OUT/.$run.csv"
        rm -f "$partial"
        echo "[$n/$total] $run"
        watch_run "$LOGS/${run}_pick_place.log" "$partial"
        # shellcheck disable=SC2086  # PICK_PARAMS holds several words on purpose
        timeout -s INT "$RUN_TIMEOUT" ros2 run sorter_control pick_place --ros-args \
            -p belt_speed:="$speed" -p results:="$partial" -p run:="$run" $PICK_PARAMS \
            > "$LOGS/${run}_pick_place.log" 2>&1
        sleep 1  # let the last rows print
        stop "$WATCH_PID" "$TRACKER_PID" "$SPAWNER_PID"
        [ -f "$partial" ] && summarize "$partial"

        # pick_place ends with a harmless segfault, so count the rows instead of the exit code.
        rows=0
        [ -f "$partial" ] && rows=$(( $(wc -l < "$partial") - 1 ))
        if [ "$rows" -eq "$OBJECTS" ]; then
            mv "$partial" "$results"
            echo "[$n/$total] $run: $rows rows"
        else
            mv "$partial" "$OUT/${run}_incomplete.csv" 2> /dev/null
            echo "[$n/$total] $run: INCOMPLETE ($rows of $OBJECTS rows), see $LOGS/${run}_pick_place.log"
        fi
    done
done
echo "== $SETTING finished"
