#!/usr/bin/env bash
# A batch of seeded missions, each run once per variant. Safe to stop and start
# again: a mission that already has a result is skipped.
# Usage: bash cloud/gcp_run_suite.sh <name> <count> [variant ...]
# A variant is one quoted string of launch arguments; "" is a clean run.
#   e.g. bash cloud/gcp_run_suite.sh pilot 5 "" "fault:=T17_depth_freeze fault_onset:=3"
# VARY=1 gives every mission its own sunlight, camera noise and ground friction.
# SCENARIO=T04 drives that scenario of EVALUATION.md, in its own world.
# SHARD=i/n runs only every n-th mission, so n machines can share a suite.
set -o pipefail
SHARD=${SHARD:-0/1}; LINE=-1
NAME=${1:?suite name}; COUNT=${2:?number of missions}; shift 2
[ $# -gt 0 ] || set -- ""
HERE=$(cd "$(dirname "$0")" && pwd)
ROOT=$HOME/drishti_results/$NAME
mkdir -p "$ROOT"
PYTHONPATH=$HERE/../ugv_ws/src/drishti_eval python3 -m drishti_eval.plan_suite \
    --count "$COUNT" $([ -n "$SCENARIO" ] && echo "--scenario $SCENARIO" || echo "--world easy.sdf") --json "$ROOT/plan.json" || exit 1

FAILED=0
while read -r SEED WORLD GX GY ARGS; do
    LINE=$((LINE + 1))
    [ $((LINE % ${SHARD#*/})) -eq "${SHARD%/*}" ] || continue
    N=0
    for VARIANT in "$@"; do
        N=$((N + 1))
        DIR=$ROOT/seed${SEED}_v$N
        [ -s "$DIR/result.json" ] && continue
        rm -rf "$DIR"
        # shellcheck disable=SC2086  # both are lists of arguments on purpose
        OUT=$DIR bash "$HERE/gcp_run_goal.sh" "$WORLD" "$GX" "$GY" $ARGS $VARIANT < /dev/null
        # Three missions in a row without a result means the stack is broken.
        # Stop paying for it.
        if [ -s "$DIR/result.json" ] && ! grep -q '"status": "not ready"' "$DIR/result.json"
        then FAILED=0; else FAILED=$((FAILED + 1)); rm -f "$DIR/result.json"; fi
        [ "$FAILED" -lt 3 ] || { echo "SUITE STOPPED: 3 failures in a row"; exit 1; }
    done
done < <(PYTHONPATH=$HERE/../ugv_ws/src/drishti_eval python3 - "$ROOT" "$HERE" "$VARY" <<'PY'
import json, sys
from drishti_eval.randomise import write_world
from drishti_eval.scenarios import Randomisation
root, here, vary = sys.argv[1:]
for m in json.load(open(root + "/plan.json"))["missions"]:
    extra = ""
    if vary == "1":
        r = Randomisation(**m["randomisation"])
        world = "%s/worlds/seed%d.sdf" % (root, m["seed"])
        write_world("%s/../ugv_ws/src/drishti_sim/worlds/%s" % (here, m["world"]), world, r)
        # Given twice, a launch argument takes its last value.
        extra = " world:=%s camera_noise:=%.5f" % (world, r.camera_noise_stddev)
    print(m["seed"], m["world"], "%.3f %.3f" % tuple(m["goal_xy"]),
          "x:=%.3f y:=%.3f z:=%.3f yaw:=%.4f"
          % (*m["start_xy"], m["spawn_z"], m["start_yaw"]) + extra)
PY
)
echo "SUITE DONE: $ROOT"
