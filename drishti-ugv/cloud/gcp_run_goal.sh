#!/usr/bin/env bash
# One goal, start to finish, with evidence kept in a results folder.
# Usage: bash cloud/gcp_run_goal.sh [world] [goal_x] [goal_y]
set -o pipefail
WORLD=${1:-easy.sdf}; GX=${2:-8}; GY=${3:-0}
cd "$(dirname "$0")/../ugv_ws"
source /opt/ros/jazzy/setup.bash
source install/setup.bash
OUT=$HOME/drishti_results/$(date +%Y%m%d_%H%M%S)_${WORLD%.sdf}
mkdir -p "$OUT"
git rev-parse HEAD > "$OUT/commit.txt"

setsid ros2 launch drishti_bringup bringup.launch.py \
    sim:=gazebo headless:=true world:="$WORLD" > "$OUT/stack.log" 2>&1 &
STACK=$!
# Only the process group started above.
trap 'kill -INT -- -$STACK 2>/dev/null; sleep 5; kill -KILL -- -$STACK 2>/dev/null' EXIT

setsid timeout -s INT 900 ros2 bag record -o "$OUT/bag" /ground_truth/pose /odom \
    /cmd_vel /cmd_vel_nav /safety/state /perception/health \
    /perception/nearest_obstacle /rtabmap/localization_pose /plan /tf /tf_static \
    > "$OUT/bag.log" 2>&1 &
BAG=$!

ros2 run drishti_eval run_goal --goal "$GX" "$GY" --out "$OUT/result.json"
CODE=$?

ros2 topic info /cmd_vel --verbose > "$OUT/cmd_vel.txt" 2>&1
kill -INT -- -$BAG 2>/dev/null; wait $BAG 2>/dev/null
echo "results: $OUT"
exit $CODE
