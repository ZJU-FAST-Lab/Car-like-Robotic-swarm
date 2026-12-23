#!/bin/bash
# run_batch.sh <scene> <planner> <max speed> <first trial> <last trial>: see the header of the Dockerfile
set -eo pipefail
source /ws/devel/setup.bash
set -u
export ROS_MASTER_URI=http://localhost:11311 ROS_HOSTNAME=localhost
if [ -z "${OUT:-}" ]; then
  if [ -d /out ] && [ -w /out ]; then OUT=/out; else OUT=$(mktemp -d); fi
fi
C=/ws/docker/carswarm
for trial in $(seq "$4" "$5"); do
  python3 "$C/run_trial.py" "$1" "$2" "$3" "$trial" "$OUT" || echo "[batch] trial $trial did not finish"
done
python3 "$C/evaluate.py" "$OUT/$1_$2_v$3_t*.npz"
