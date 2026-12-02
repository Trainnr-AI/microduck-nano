#!/bin/sh
# Stand at power-on, run by duck-stand.service. Waits for the firmware and twelve servos (legs, neck, head), cues the
# builder with the beak, then holds the leg stance (stand_legs.sh) until the service is stopped or the power goes.
# Stopping it (systemctl --user stop duck-stand) switches the servos off: the robot goes limp, so hold it first.
# If the servos are not all there within five minutes (servo power off), it gives up and moves nothing.
#
# On the 5 V regulator the legs cannot lift the robot out of the slump it falls into when switched off (the hip-pitch
# servos pull the supply under the firmware's cut-off), but they take the stance easily with the feet off the
# ground. So the beak flaps for 10 s (the LED matrix faces down in the bay; it says LIFT ME for anyone who can see
# it): lift the robot; 2 s after the beak stops the legs move, in the air; set it down on its feet and it holds.
# With the 6 V UBEC the lifting step is meant to go.
cd "$(dirname "$0")" || exit 1
RC="${ROUTER_CALL:-$HOME/router_call.py}"
WANTED="12 1 15 13 4 7 5 8 3 6 10 11"
ready() {
  python3 "$RC" '["duck_scan",0,31]' 2>/dev/null | python3 -c "
import sys, re
t = sys.stdin.read()
if 'None, [' not in t: sys.exit(1)
ids = set(int(x) for x in re.findall(r'-?\d+', t.split('None, [', 1)[1])[1:])
sys.exit(0 if set(int(i) for i in '$WANTED'.split()) <= ids else 1)"
}
n=0
until ready; do
  n=$((n + 1))
  # What is missing, so a slow start can be told apart: the firmware not up yet, or a servo not answering.
  echo "waiting ($n): $(python3 "$RC" '["duck_scan",0,31]' 2>&1 | tail -c 160)"
  [ "$n" -ge 150 ] && { echo "servos not all answering after 5 min: not standing"; exit 0; }
  sleep 2
done
echo "all twelve answering after $n checks"
./duckd say "LIFT ME" >/dev/null 2>&1
python3 "$RC" '["duck_bench_disarm"]' >/dev/null 2>&1
./duckd bench-set --supervised --joints beak --amplitude 10 --period 0.6 --seconds 10 >/dev/null 2>&1
./duckd say "STAND" >/dev/null 2>&1; sleep 2
# All ten leg joints together over 3 s; the neck stays where it fell (forward helps against the heavy rear).
GROUP=10 PERIOD=3 exec ./stand_legs.sh 86400
