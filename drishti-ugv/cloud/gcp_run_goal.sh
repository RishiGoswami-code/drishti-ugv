#!/usr/bin/env bash
# One goal, start to finish, with evidence kept in a results folder.
# Usage: bash cloud/gcp_run_goal.sh [world] [goal_x] [goal_y] [launch args...]
#   e.g. bash cloud/gcp_run_goal.sh easy.sdf 8 0 fault:=T17_depth_freeze fault_onset:=3
# OUT=<folder> chooses where the results go.
# RTF=<0..1> slows simulated time on a machine that cannot keep up. Otherwise
# images arrive late in simulated time and the staleness checks (correctly) stop
# the vehicle. Keep it well below the speed the machine reaches on its own.
set -o pipefail
WORLD=${1:-easy.sdf}; GX=${2:-8}; GY=${3:-0}
shift $(( $# < 3 ? $# : 3 ))
cd "$(dirname "$0")/../ugv_ws"
source /opt/ros/jazzy/setup.bash
source install/setup.bash
OUT=${OUT:-$HOME/drishti_results/$(date +%Y%m%d_%H%M%S)_${WORLD%.sdf}}
mkdir -p "$OUT"
git rev-parse HEAD > "$OUT/commit.txt"
echo "$WORLD $GX $GY $* RTF=${RTF:-1}" > "$OUT/command.txt"

# Interrupt a process group started here, then force it. Never waits forever:
# a hung shutdown would keep a paid machine running.
stop_group() {
    kill -INT -- "-$1" 2>/dev/null
    for _ in $(seq "$2"); do kill -0 -- "-$1" 2>/dev/null || return 0; sleep 1; done
    kill -KILL -- "-$1" 2>/dev/null
}

# Room for whole camera frames between processes; see fastdds.xml. DDS=default
# or DDS=udp exist to compare against.
case "${DDS:-big}" in
    big) export FASTRTPS_DEFAULT_PROFILES_FILE="$PWD/../cloud/fastdds.xml" ;;
    udp) export FASTDDS_BUILTIN_TRANSPORTS=UDPv4 ;;
esac
sudo -n sysctl -q -w net.core.rmem_max=16777216 net.core.wmem_max=16777216 \
    net.core.rmem_default=8388608 net.core.wmem_default=8388608 \
    || echo "warning: network buffers not raised"

setsid ros2 launch drishti_bringup bringup.launch.py sim:=gazebo headless:=true \
    detector:=false world:="$WORLD" "$@" > "$OUT/stack.log" 2>&1 &
STACK=$!
trap '[ -n "$BAG" ] && stop_group $BAG 20; stop_group $STACK 15' EXIT

if [ -n "$RTF" ]; then
    for _ in $(seq 30); do
        timeout 10 gz service -s "/world/${WORLD%.sdf}/set_physics" \
            --reqtype gz.msgs.Physics --reptype gz.msgs.Boolean --timeout 3000 \
            --req "max_step_size: 0.001, real_time_factor: $RTF" 2>&1 \
            | tee "$OUT/rtf.txt" | grep -q "data: true" && RTF_SET=1 && break
        sleep 1
    done
    [ -n "$RTF_SET" ] || { echo "could not slow the simulator"; exit 2; }
fi

setsid ros2 bag record --use-sim-time -o "$OUT/bag" --topics \
    /ground_truth/pose /odom /cmd_vel /cmd_vel_nav /safety/state \
    /perception/health /perception/nearest_obstacle /rtabmap/localization_pose \
    /perception/freeze_scores /rtabmap/info /plan /tf /tf_static /fault_events > "$OUT/bag.log" 2>&1 &
BAG=$!

# CHECK=images counts lost camera frames instead of driving.
if [ "$CHECK" = images ]; then
    timeout -k 10 260 python3 tools/measure_image_rate.py 10 | tee "$OUT/images.txt"
    exit "${PIPESTATUS[0]}"
fi

timeout -k 10 1200 ros2 run drishti_eval run_goal --world "$WORLD" \
    --goal "$GX" "$GY" --out "$OUT/result.json"
CODE=$?

timeout 15 ros2 topic info /cmd_vel --verbose > "$OUT/cmd_vel.txt" 2>&1
stop_group $BAG 20
echo "results: $OUT"
exit $CODE
