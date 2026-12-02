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

They expect `duckd`, the board's `robot.json` (for `dircheck.py`) and themselves in one folder (`~/duck` on the
test board), and `firmware/tools/router_call.py` at `~/router_call.py` (or `ROUTER_CALL` set to it).

On the 5 V regulator the legs can hold the robot but not lift it out of its slump, which is why `autostand.sh`
asks to be lifted; with the 6 V UBEC that step should go.
