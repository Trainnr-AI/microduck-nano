#!/usr/bin/env python3
"""Write a walk for `duckd bench-set --keys`: every leg joint on one continuous rhythm, keyed every control tick.

Open loop: positions only, nothing reads the IMU. Angles are the trainnr model's, as on the board (left leg: hip pitch
+ takes the leg back; the right leg is mirrored). A step: both hip rolls rock the robot onto one foot (negative puts
the weight on the left foot), the other leg draws up on sin^2 (zero speed at lift-off and landing; knee +LIFT, hip
pitch and ankle half that, so the foot stays flat) and rolls OUT further out, its foot going from STRIDE behind to
STRIDE ahead while the standing leg pushes back. The rock runs LEAD radians ahead of the step.

    python3 make_walk.py [--stride 9] [--lift 24] [--rock 9] [--out 4] [--lead 0.8] [--cycle 1.4] [--steps 24] > walk.keys

2026-12-04: the defaults are the version the builder judged "much better" (servo-placement.md); bigger strides at
two steps a second fell.
"""
import argparse
import math


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--stride', type=float, default=9.0, help='deg of hip pitch ahead and behind')
    ap.add_argument('--lift', type=float, default=24.0, help='knee bend added at the top of the lift, deg')
    ap.add_argument('--rock', type=float, default=9.0, help='both hip rolls, deg')
    ap.add_argument('--out', type=float, default=4.0, help='extra roll taking the lifted leg out, deg')
    ap.add_argument('--lead', type=float, default=0.8, help='the rock ahead of the step, rad')
    ap.add_argument('--cycle', type=float, default=1.4, help='seconds for two steps')
    ap.add_argument('--steps', type=int, default=24, help='steps at full size')
    a = ap.parse_args()

    dt, t0 = 0.04, 4.0
    ramp_in, full, ramp_out = 2 * a.cycle, a.steps * a.cycle / 2, 1.5 * a.cycle

    def env(t):
        if t < ramp_in:
            x = t / ramp_in
        elif t < ramp_in + full:
            return 1.0
        else:
            x = max(0.0, 1 - (t - ramp_in - full) / ramp_out)
        return x * x * (3 - 2 * x)

    def leg(side, fwd, up):
        hp, kn, an = 5 - fwd + up * a.lift / 2, 20 + up * a.lift, 12 + up * a.lift / 2
        s = 1 if side == 'left' else -1
        return f"{side}_hip_pitch={s*hp:.1f} {side}_knee={s*kn:.1f} {side}_ankle={s*an:.1f}"

    print(f"# Written by make_walk.py --stride {a.stride:g} --lift {a.lift:g} --rock {a.rock:g} --out {a.out:g} "
          f"--lead {a.lead:g} --cycle {a.cycle:g} --steps {a.steps}")
    print("# Open loop: nothing reads the IMU. ON THE DESK, hands close. Run with all fifteen joints and --seconds a")
    print("# little past the last key.")
    print(f"3.00 left_hip_roll=0 right_hip_roll=0 {leg('left', 0, 0)} {leg('right', 0, 0)} "
          "left_hip_yaw=0 right_hip_yaw=0 neck_pitch=-15 head_pitch=15 head_yaw=0 head_roll=0 beak=2")
    n = int(round((ramp_in + full + ramp_out + a.cycle / 2) / dt))
    for i in range(n + 1):
        tt = i * dt
        e = env(tt)
        ph = (tt / a.cycle) % 1.0
        x = (ph % 0.5) / 0.5
        up = math.sin(math.pi * x) ** 2 * e
        swing, stand = -a.stride * e * math.cos(math.pi * x), a.stride * e * math.cos(math.pi * x)
        if ph < 0.5:
            ur, ul, fr, fl = up, 0.0, swing, stand
        else:
            ul, ur, fl, fr = up, 0.0, swing, stand
        base = -a.rock * math.sin(2 * math.pi * tt / a.cycle + a.lead) * e
        lr, rr = base + a.out * ul, base - a.out * ur
        print(f"{t0+tt:.2f} left_hip_roll={lr:.1f} right_hip_roll={rr:.1f} {leg('left', fl, ul)} {leg('right', fr, ur)}")
    print(f"{t0 + n*dt + 1.0:.2f} left_hip_roll=0 right_hip_roll=0 {leg('left', 0, 0)} {leg('right', 0, 0)}")


if __name__ == '__main__':
    main()
