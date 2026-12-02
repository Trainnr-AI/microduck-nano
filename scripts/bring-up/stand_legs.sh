#!/bin/sh
# Hold the leg stance: knees bent 20 deg, hip pitch 5, ankles 12 (mirrored on the right), in the trainnr model's
# angles. Needs the board's joint table to match the model (docs/project/servo-placement.md). The neck and head stay
# limp. Groups of GROUP joints (default 4) move in turn, PERIOD seconds each (default 2); held for the seconds given
# (default 30), then every servo is switched off and the robot goes limp.
# Usage: stand_legs.sh [SECONDS]   (from the folder that holds duckd)
cd "$(dirname "$0")" || exit 1
python3 "${ROUTER_CALL:-$HOME/router_call.py}" '["duck_bench_disarm"]' >/dev/null
exec ./duckd bench-set --supervised --excite zero --group "${GROUP:-4}" --period "${PERIOD:-2}" --seconds "${1:-30}" \
  --joints left_knee,right_knee,left_ankle,right_ankle,left_hip_pitch,right_hip_pitch,left_hip_roll,right_hip_roll,left_hip_yaw,right_hip_yaw \
  --to left_knee=20,right_knee=-20,left_ankle=12,right_ankle=-12,left_hip_pitch=5,right_hip_pitch=-5,left_hip_roll=0,right_hip_roll=0,left_hip_yaw=0,right_hip_yaw=0
