#!/bin/sh
# The leg stance of stand_legs.sh plus the neck 15 deg forward and the head pitched 15 to stay about level: twelve
# servos. Legs first, then the hip yaws with the neck and head, PERIOD seconds a group (default 3). Held for the
# seconds given (default 60), then every servo is switched off.
# On a 5 V regulator twelve servos hold, but lifting the robot with twelve armed pulls the supply under the
# firmware's cut-off: start from the stance, or with the feet off the ground.
cd "$(dirname "$0")" || exit 1
python3 "${ROUTER_CALL:-$HOME/router_call.py}" '["duck_bench_disarm"]' >/dev/null
exec ./duckd bench-set --supervised --excite zero --group 4 --period "${PERIOD:-3}" --seconds "${1:-60}" \
  --joints left_knee,right_knee,left_ankle,right_ankle,left_hip_pitch,right_hip_pitch,left_hip_roll,right_hip_roll,left_hip_yaw,right_hip_yaw,neck_pitch,head_pitch \
  --to left_knee=20,right_knee=-20,left_ankle=12,right_ankle=-12,left_hip_pitch=5,right_hip_pitch=-5,left_hip_roll=0,right_hip_roll=0,left_hip_yaw=0,right_hip_yaw=0,neck_pitch=-15,head_pitch=15
