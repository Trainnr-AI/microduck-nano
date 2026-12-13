# Bring-up scripts

What brought the assembled robot to its first stand (2026-12-02), on the board beside `duckd`. They run the bench
build's `duckd bench-set` (firmware with `DUCK_ENABLE_MOTION 1` and `DUCK_BENCH_MOTION 1`) and assume the board's
joint table matches the trainnr model: each joint's servo ID, `zero_step` and `direction` found as in
[docs/project/servo-placement.md](../../docs/project/servo-placement.md). With the repository's bench-safe
`robot.json` they refuse, because nothing is calibrated.

Every one of them moves servos. Run them with the robot held or lying where its legs and head are free, and the
power switch in reach. The firmware keeps each joint inside its limits and speed limit and switches everything off
on a fault, an under-voltage (4.05 V on the test board) or `duckd` stopping.

| File | What |
|---|---|
| `dircheck.py [JOINT...]` | Moves one joint at a time by 12 deg and says which; a person watches which way it goes. How every joint's `direction` was found. The head yaw, roll and beak are done by hand with `bench-set`: the yaw only with `--hold head_roll`, its roll level |
| `stand_legs.sh [SECONDS]` | The ten leg servos to the stance (knees 20, hip pitch 5, ankles 12 deg, mirrored) and hold; the neck and head limp |
| `stand_all.sh [SECONDS]` | The same with the neck and head held as well: twelve servos |
| `autostand.sh` | Stand at power-on: waits for the servos, flaps the beak as the cue to lift the robot, moves the legs in the air, holds |
| `duck-stand.service` | The user service that runs `autostand.sh` at boot (its own header says how to install it) |
| `duckd bench-set --keys FILE` files (`*.keys`) | Animations: lines of `SECONDS NAME=DEG ...`, eased from key to key; `#` starts a comment. Run with all fifteen joints in `--joints` and `--seconds` a little past the last key |
| `exercise.keys` | Every joint in turn from the desk: squats, hip roll and yaw, nods, head up and down, left and right, ear to ear, beak |
| `show.keys`, `make_show.py` | A short show from the air (two quacks: set it down), and the generator of a longer one |
| `tantrum.keys` | The legs hold the stance while the neck, head and beak throw a fit |
| `dance.keys` | All fifteen in sync at 120 bpm: bounce, twist, rock, finale, bow. Big fast neck swings and deep fast bounces toppled earlier versions (its header) |
| `stress_air.keys`, `stress_desk.keys` | Everything at the firmware's speed limit, held in the air; squats at full speed on the desk |
| `smoothwalk.keys` | The best walk so far by a fixed sequence: every leg joint on one continuous rhythm, keyed every tick; sin^2 lift, 24 steps |
| `make_walk.py` | Writes `smoothwalk.keys` and its variants (`--stride`, `--lift`, `--rock`, `--out`, `--lead`, `--cycle`, `--steps`); its defaults reproduce `smoothwalk.keys` |
| `walk11.keys`, `walk16.keys` | `make_walk.py --stride 11` and `make_walk.py --steps 16`. Both reset the board partway (a low battery most likely: servo-placement.md, 2026-12-04) |
| `softstand.keys` | The stance from wherever the robot is, eased over 6 s, neck and head held; the beak left out |
| `cam_stream.py [--size 1600x1200]` | Not a motion: serves the head camera as MJPEG on `127.0.0.1:8090` (`/stream`, `/frame.jpg`), for an SSH tunnel and trainnr's camera capture (docs/robot/build-and-flash.md) |
| `slide.keys` | A sliding shuffle (the unloaded foot skates ahead); written but never run |
| `step.keys`, `walk.keys`, `fastwalk.keys`, `strongwalk.keys` | Earlier walking tries, kept as the record of what did not work (servo-placement.md, 2026-12-04) |
| `rock_check.keys`, `lean_check.keys`, `jump.keys` | Checks: which way the hip rolls rock the robot and the hip pitch leans it; a jump (it does not leave the desk) |

They expect `duckd`, the board's `robot.json` (for `dircheck.py`) and themselves in one folder (`~/duck` on the
test board), and `firmware/tools/router_call.py` at `~/router_call.py` (or `ROUTER_CALL` set to it).

On the 5 V regulator the legs could hold the robot but not lift it out of its slump, which is why `autostand.sh`
asks to be lifted. Since 2026-12-04 the servos run from the 6 V UBEC and stand up from the desk; the lift step is
still in `autostand.sh`. Fixed sequences read no sensor: nothing in them catches a fall.
