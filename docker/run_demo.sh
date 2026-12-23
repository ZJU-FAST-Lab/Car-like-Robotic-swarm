#!/bin/bash
# One trial of the upstream swarm.launch scene; PASS when no car touches a car or an obstacle and all arrive.
set -uo pipefail
echo "[demo] swarm.launch scene, 8 cars, 6 m/s, simulated time at ${RTF:-0.25} x real time"
out=$(/ws/docker/run_batch.sh released full 6 0 0)
echo "$out"
if grep -q "collision-free and all arrived 1/1" <<< "$out"; then
  echo "[demo] RESULT: PASS"
else
  echo "[demo] RESULT: FAIL"
  exit 1
fi
