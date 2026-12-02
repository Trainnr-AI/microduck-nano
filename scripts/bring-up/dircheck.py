#!/usr/bin/env python3
"""Direction check: one joint at a time (named on the command line, or all twelve in order), +12 deg in the
board's table (or -12 if +12 would leave its range), shown on the LED matrix by its number; held 1.5 s, then
switched off. Someone watches and says which way each one went; compare with what a positive angle does in the
trainnr model. Run from the folder that holds duckd and the board's robot.json."""
import json, os, subprocess, sys, time
HERE = os.path.dirname(os.path.abspath(__file__))
ROUTER_CALL = os.environ.get("ROUTER_CALL", os.path.expanduser("~/router_call.py"))
DUCKD = os.path.join(HERE, "duckd")
ORDER = ['left_hip_pitch', 'right_hip_pitch', 'left_knee', 'right_knee', 'left_ankle', 'right_ankle',
         'left_hip_roll', 'right_hip_roll', 'left_hip_yaw', 'right_hip_yaw', 'neck_pitch', 'head_pitch']
NAMES = ['left_hip_yaw', 'left_hip_roll', 'left_hip_pitch', 'left_knee', 'left_ankle', 'neck_pitch', 'head_pitch',
         'head_yaw', 'head_roll', 'right_hip_yaw', 'right_hip_roll', 'right_hip_pitch', 'right_knee', 'right_ankle', 'beak']
def call(*a):
    out = subprocess.run(['python3', ROUTER_CALL, json.dumps(list(a))], capture_output=True, text=True).stdout
    return json.loads(out.split('->', 1)[1].strip().replace('None', 'null').replace("'", '"'))
table = {}
def walk(o):
    if isinstance(o, dict):
        if 'servo_id' in o and 'name' in o: table[o['name']] = o
        for v in o.values(): walk(v)
    elif isinstance(o, list):
        for v in o: walk(v)
walk(json.load(open(os.path.join(HERE, 'robot.json'))))
only = sys.argv[1:] or ORDER
for i, name in enumerate(ORDER, 1):
    if name not in only: continue
    cur = call('duck_joints')[3][NAMES.index(name)]
    if cur == -32768: print(f'{i:2} {name}: no reading, skipped'); continue
    cur /= 10; lo, hi = table[name]['min_deg'], table[name]['max_deg']
    start = min(max(cur, lo + 1), hi - 1); sign = 1 if start + 12 <= hi - 1 else -1; tgt = round(start + 12 * sign, 1)
    subprocess.run([DUCKD, 'say', f'{i}'], capture_output=True)
    time.sleep(1.0)
    call('duck_bench_disarm')
    r = subprocess.run([DUCKD, 'bench-set', '--supervised', '--excite', 'zero', '--period', '1',
                        '--seconds', '2.5', '--joints', name, '--to', f'{name}={tgt}'], capture_output=True, text=True)
    line = [l for l in r.stdout.splitlines() if name in l]
    print(f'{i:2} {name}: from {cur:+.1f} to {tgt:+.1f} ({"+" if sign > 0 else "-"}12)  {line[-1].strip() if line else r.stderr.strip()[-120:]}', flush=True)
    time.sleep(2.0)
