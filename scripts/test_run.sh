#!/usr/bin/env bash
# Test runs with the Gazebo window: everything in one command, one run per speed.
#
# Usage: scripts/test_run.sh <speed> [speed...]    e.g. scripts/test_run.sh 0.1 0.2 0.3
#        SEED=2 scripts/test_run.sh 0.2            (seed 1 if not given)
# Always reruns: the last results for these speeds and seed are deleted first.

[ $# -gt 0 ] || { echo "usage: test_run.sh <speed> [speed...]"; exit 1; }
SEED=${SEED:-1}
for speed in "$@"; do
    rm -f ~/.ros/series/test_"${speed}"_s"${SEED}".csv
done
GUI=1 SEEDS="$SEED" SPEEDS="$*" "$(dirname "$0")/run_series.sh" test
