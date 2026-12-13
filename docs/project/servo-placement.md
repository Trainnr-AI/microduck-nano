# Which servo is in which joint, and how each one turns

Kept during assembly and bring-up (2026-11-29 to 2026-12-02). The firmware addresses each joint by its servo's ID and
converts steps to the model's angle with the joint's `zero_step` and `direction` (`firmware/config/robot.json`). On
this robot those live in **the board's own table**, not the repository's `robot.json`, which keeps bench-safe defaults
(no servo IDs, nothing calibrated). The first section is where things stand; the log below it is the dated record of
how it got there, superseded where the first section says otherwise.

## Where it stands (2026-12-02)

| Joint | Servo | `zero_step` | `direction` | Limits on the board (deg) | Checked how |
|---|---|---|---|---|---|
| left_hip_yaw | 12 | 512 | -1 | -6.3 .. 19.0 | watched, toe turns in for + |
| left_hip_roll | 1 | 512 | -1 | -12.0 .. 18.5 | watched, leg out for + |
| left_hip_pitch | 15 | 512 | -1 | -90 .. 85 | watched, leg back for + |
| left_knee | 13 | 512 | -1 | -90 .. 68 | watched, foot forward for + |
| left_ankle | 4 | 512 | -1 | -85 .. 90 | watched, toe down for + |
| right_hip_yaw | 7 | 512 | -1 | -19.0 .. 6.3 | watched, toe in for - |
| right_hip_roll | 5 | 512 | -1 | -18.5 .. 12.0 | watched, leg out for - |
| right_hip_pitch | 8 | **561** | -1 | -85 .. 90 | watched, leg forward for +; horn one spline tooth off |
| right_knee | 3 | **469** | -1 | -68 .. 90 | watched, foot back for +; horn about one tooth off |
| right_ankle | 6 | 512 | -1 | -90 .. 85 | watched, toe up for + |
| neck_pitch | 10 | 512 | **+1** | -80 .. 30 | watched, head forward for - |
| head_pitch | 11 | 512 | **+1** | -5 .. 65 | watched, head back for - (stops on its cable hubs) |
| head_yaw | 2 | 512 | -1 | -149.5 .. 149.5 | watched, head left for + |
| head_roll | 14 | **448** | -1 | -10 .. 10 | watched, right ear down for -; horn one tooth off; level set by hand |
| beak | 9 | 512 | -1 | 0 .. 35 | watched, opens for + |

- Every direction was seen on the robot, one joint at a time (`scripts/bring-up/dircheck.py`), and compared with the
  trainnr model: an angle on the robot now means what it means in the model. The design's reading that every joint
  follows one convention held for the legs, the head yaw, roll and beak, not for the neck and head pitch.
- Every servo was centred before its horn went on, so `zero_step` is the servo's middle (512) unless a horn landed a
  spline tooth off (14.4 deg). The right leg's were found by standing the limp robot with both feet flat side by side
  and making the right foot the mirror of the left in the model; the head roll's by setting the head level by hand.
  The other zeros are good to a tooth's play, a few degrees.
- The head yaw turns only with the roll level (the design's interlock): anything that moves the yaw holds the roll
  at 0 (`bench-set --hold head_roll`).
- The robot as built: bay v2 with the UBEC pod behind, v3 neck cradle, 765 g; its trainnr model is
  `microduck-nano-built` ([sim-to-real.md](../design/sim-to-real.md)).
- It stands: ten leg servos hold knees 20, hip pitch 5, ankles 12 deg (mirrored), the neck and head limp
  (`scripts/bring-up/stand_legs.sh`). Twelve with the neck and head also hold (`stand_all.sh`). On the 5 V
  regulator the legs cannot lift the robot out of its slump, so at power-on the robot is lifted while the beak flaps
  and the legs take the stance in the air (`autostand.sh`). Since 2026-12-04 the servos run from the UBEC at 6.0 V
  and all fifteen stand up from the desk and hold (log below); `autostand.sh` still has the lift step.
- Open: the 4.4 deg between the hip rolls and the ankles' 1.2 deg in the symmetry check; whether `bench-set` at 50 Hz
  breaks the link (once, below); the head yaw's high load before the roll was levelled may have strained it.

## Log

### Centring and fitting (2026-11-29 to 12-01)

Each servo is put at the middle of its travel with `duckd centre` before a horn goes on it.

| Joint | ID the firmware expects | Servo fitted (its ID today) | Centred | Fitted | To do |
|---|---|---|---|---|---|
| right_ankle | 8 | **6** | 2026-11-29, stopped at -0.3 deg | 2026-11-29 | table changed on the board, 2026-11-30 |
| right_knee | 7 | **3** | 2026-11-29, stopped at 0.6 deg | 2026-11-29 | table changed on the board, 2026-11-30 |
| right_hip_pitch | 6 | **8** | 2026-11-29, stopped at 0.0 deg | 2026-11-29 (in the thigh's top slot; nothing on its shaft yet) | table changed on the board, 2026-11-30 |
| right_hip_roll | 14 | **5** | 2026-11-29, stopped at 0.0 deg | 2026-11-29 (in its yaw connector, which is not on the body yet; nothing on its shaft) | table changed on the board, 2026-11-30 |
| right_hip_yaw | 13 | **7** | 2026-11-29, stopped at -0.6 deg | 2026-11-29 (in the body, the seat away from the neck fork; nothing on its shaft yet) | table changed on the board, 2026-11-30 |
| left_ankle | 2 | **4** | 2026-11-29, stopped at 0.3 deg | 2026-11-29 | table changed on the board, 2026-11-30 |
| left_knee | 1 | **13** | 2026-11-29, stopped at 0.0 deg | 2026-11-29 | table changed on the board, 2026-11-30 |
| left_hip_pitch | 4 | **15** | 2026-11-29, stopped at 0.3 deg (second try: on the first the whole bus went silent part way and came back after a power cycle) | 2026-11-29 (in the thigh's top slot; nothing on its shaft yet) | table changed on the board, 2026-11-30 |
| left_hip_roll | 11 | **1** | 2026-11-29, stopped at 0.0 deg | 2026-11-29 (in its yaw connector, which is not on the body yet; nothing on its shaft) | table changed on the board, 2026-11-30 |
| left_hip_yaw | 10 | **12** | 2026-11-29, stopped at 0.0 deg | 2026-11-29 (in the body, the seat beside the neck fork; nothing on its shaft yet) | table changed on the board, 2026-11-30 |
| neck_pitch | 5 | **10** | 2026-12-01, stopped at 0.0 deg | (the lower servo of the neck column) | |
| head_pitch | 9 | **11** | 2026-12-01, stopped at 0.0 deg | (the upper servo of the neck column) | |
| head_yaw | 15 | **2** | 2026-12-01, stopped at 0.3 deg | | |
| head_roll | 12 | **14** | 2026-12-01, stopped at 0.3 deg | | |
| beak | 3 | **9** | 2026-12-01, stopped at 0.3 deg | | |

### Notes from fitting

- A servo is limp once centred and switched off. If its spline is turned by hand before the horn is on, it is centred
  again.
- The spline's teeth leave each joint a few degrees off its zero. That is measured per joint afterwards and stored as
  `zero_step`, with `calibrated: true`, in `robot.json`.
- Renumbering writes the servo's memory: provisioning build, one servo alone on the bus.
- 2026-11-29: body, both hips and both legs joined (photo from the builder). The knee, hip-pitch, hip-roll and hip-yaw
  servos were not read again before their horns went on, and which horns are in the hip joints (cut short or not) is
  not confirmed. To check: with all ten leg servos on the bus and the legs held straight, read every joint; one that
  reads far from 0 was fitted off its centre and is refitted.
- 2026-11-30, all ten leg servos on the bus, the builder holding both legs straight (degrees, left / right): hip yaw
  3.8 / 5.3, hip roll -2.1 / 12.9, hip pitch 73.9 / -60.7, knee 71.0 / -66.9, ankle 10.9 / 10.3. Hip pitch and knee
  on both legs are 60 to 74 degrees from zero: either those four horns went on with the servo off its centre, or the
  pose held is not the model's zero pose. Open until a side photo of the held pose is compared with the model.

### First calibration of the legs (2026-11-30, superseded on 2026-12-02)

Done in software, with nothing taken apart: the board's own joint table (its `robot.json` and generated header, not
the repository's defaults) now names the servo that is really in each leg joint, and each joint's zero is the step
its servo read while the builder held both legs straight. The repository's `robot.json` is unchanged.

| Joint | Servo | `zero_step` | Off the servo's middle |
|---|---|---|---|
| left_hip_yaw | 12 | 525 | 3.8 deg |
| left_hip_roll | 1 | 505 | -2.1 deg |
| left_hip_pitch | 15 | 764 | 73.9 deg |
| left_knee | 13 | 754 | 71.0 deg |
| left_ankle | 4 | 549 | 10.9 deg |
| right_hip_yaw | 7 | 530 | 5.3 deg |
| right_hip_roll | 5 | 556 | 12.9 deg |
| right_hip_pitch | 8 | 305 | -60.7 deg |
| right_knee | 3 | 284 | -66.9 deg |
| right_ankle | 6 | 547 | 10.3 deg |

- So no servo needs renumbering: the table follows the servos. The five joints not built yet carry the five servos
  left over as bench labels (neck_pitch 2, head_pitch 9, head_yaw 10, head_roll 11, beak 14), zero 512.
- The left hip pitch sits so far from its servo's middle that the servo runs out of travel before the joint does:
  its leg-back limit is 75 deg on the board instead of 85, and the right leg's is set to match. Refitting that horn
  nearer the servo's middle gives the range back.
- The zeros are as good as a pose held by hand: a few degrees. Every `direction` is still the placeholder 1; which
  way each joint turns for a positive angle has not been compared with the model.
- Moved afterwards with `duckd bench-set`, all ten leg joints together, a slow sine: +-3 deg for 7 s, then +-8 deg
  for 10 s. No fault, every joint followed; the lowest voltage a servo read was 4.5 V and the highest load 34.5 %.
- The table the board had before is in its `duck/backup/table-before-assembly-20261130/`.
- 2026-12-01: the board's table follows the head and neck as well: head_roll 14, head_yaw 2, beak 9, neck_pitch 10
  (the lower servo of the neck column), head_pitch 11 (the upper), all zero 512 until they are built in and measured.
  head_yaw has its design speed of 180 deg/s back and limits of +-149.5 deg: the design's +-150 is one step more than
  the servo has when its zero is at step 512.
### The assembled robot (2026-12-02)

- 2026-12-02: the whole robot assembled (the builder's report). All fifteen servos answer on one bus, three scans
  running, no fault flag, 4.7 to 4.9 V, 20 to 22 deg C, torque off. The neck, head and beak zeros are still the
  placeholder 512: to be read with the neck straight up, the head level and facing forward, and the beak closed.
- 2026-12-02, first move of the assembled robot: `duckd bench-set`, the ten leg joints and head_yaw together, +-5
  deg, a sine every 3 s for 8 s. No fault. Lowest voltage 4.3 V (left ankle), highest load 61.5 % (left knee). Five
  leg joints started a little outside their limits and came in at the speed limit, the left knee by 21 deg.
  neck_pitch, head_pitch, head_roll and the beak were left out: their zeros are not measured, and the first three
  read outside their limits in the pose the robot was in.
- 2026-12-02, every servo moved, in two batches to spare the supply: the ten leg joints (+-5 deg, lowest 4.4 V,
  highest load 31.5 %), then neck_pitch, head_pitch, head_yaw, head_roll and the beak (+-4 deg, lowest 4.5 V, highest
  load 25.5 %). No fault. The first try at the leg batch was refused with "fault latched" and went through after a
  bench disarm; what latched it was not found.
- For that second batch the board's zeros of three joints were set to the step each servo read in the pose the robot
  lay in, so that none started outside its limits: neck_pitch 699, head_pitch 756, head_roll 459. These are
  **provisional, not measured zeros**, and the limits of those three joints mean nothing until the zeros are read
  with the neck straight up and the head level. head_yaw and the beak keep 512.
- 2026-12-02, later: photos of the slumped robot show the head tipped far back and the neck leaning, as the servos
  read, so those horns were fitted near the servos' middle. The three provisional zeros are taken back: neck_pitch,
  head_pitch and head_roll are at 512 again on the board, still to be measured.
- 2026-12-02, the legs driven to the straight pose: `duckd bench-set --excite zero` (new that day), the ten leg
  joints to their zeros over 6 s and held to 20 s, the builder holding the robot in the air. Every joint ended
  within 2.3 deg of zero, no fault, lowest voltage 4.3 V, highest load 36 %. The neck and head were limp.
- 2026-12-02, the same move on neck_pitch, head_pitch, head_yaw, head_roll and the beak: stopped after 4 s. The
  neck servo (10) reported overload itself (fault "servo status") at 22 deg, on its way from 55 deg to 0, with its
  load at 73.5 % and head_pitch at 55.5 %; the firmware switched all five off. 22 deg C, 4.3 V at the lowest. Not
  known yet whether the neck met something, a cable held it, or the head is too heavy for it from that pose.
- 2026-12-02, directions worked out from the design, not yet seen on the robot: in the model every one of the
  fourteen joints turns positive when its servo's horn turns the same way about its shaft (counter-clockwise seen
  from the horn, by the right-hand rule), allowing for which side of the joint carries the servo. So the fourteen
  `direction` values are all 1 or all -1, and one observed joint settles them all.
- 2026-12-02, first try at a held pose: `bench-set --excite zero --group 4 --to ...` (new that day), fourteen
  servos armed and held, four moving at a time, legs to 15 deg of hip pitch back with the ankles keeping the feet
  flat. Stopped after 10 s, in the second group: head_roll read 4.0 V, under the board's 4.05 V limit, with the hip
  pitch servos at 61.5 % and 46.5 % load. The 5 V regulator does not hold fourteen armed servos.
- 2026-12-02, the same held pose with the legs only (neck and head limp), the builder holding the robot: all ten
  leg joints reached it (hip pitch +-14.5, ankles +-16, the rest within 1.2 deg of zero) and held to 60 s. No
  fault, lowest voltage 4.5 V, highest load 40.5 % (left hip yaw, which started at -45 deg after a board restart).
- 2026-12-02, the same pose at 1.5 s a group, the builder putting the robot on the desk: the whole board lost power
  within the first seconds (Linux rebooted; its log stops dead, no shutdown), so `duckd` lost its socket. The legs
  were already near the pose from the run before, so they had little to move. After the restart all fifteen
  servos answered, torque off, 4.7 to 4.9 V. Cause not known: the battery's own supply to the board dipping as the
  legs took the weight, or a plug or switch tugged as the robot was set down (the bay hangs on its leads).
- 2026-12-02, tried again straight after: the ten leg joints reached the pose (hip pitch 13.5 / -15, ankles -14.1
  / 16.7, the rest within 1.5 deg) and held to 45 s. No fault, no reset, lowest voltage 4.5 V, highest load 37.5 %
  (left hip pitch).
- 2026-12-02, a standing pose set by hand: the builder moved the limp robot until it stood on the desk without
  falling back. Read three times (degrees, left / right): hip yaw 0.3 / -0.3, hip roll -3.8 / 2.9, hip pitch
  6.2 / -9.1, knee 38.1 / -47.8, ankle 41.3 / -50.7; neck pitch 21.4, head pitch 20.5, head yaw 4.7, head roll
  -5.3, beak -0.6. A crouch: knees bent about 40 to 48 deg, the ankles turned back by about as much. The two legs
  differ by up to 10 deg; part of that is how it was placed, part the zeros held by hand. Kept on the board as
  `duck/stand.sh`, which drives the legs to it with `bench-set --excite zero --to`.
- 2026-12-02, mass: the builder weighed the whole robot at 765 g. Estimated from the design (bay v2 and UBEC as
  modelled, printed parts at the design's 75 % fill, component masses from the BOM and listings, wires by length):
  the body with everything rigid on it is about 315 g with its centre about 33 mm behind the hip-yaw axes; the
  simulation model still has 220.5 g at 12.5 mm (the v1 enclosure and a 3 g Mini560). With the model's other bodies
  that makes 760 g, within 5 g of the scale, if the battery (75 g) was on the robot when weighed. The biggest moves:
  the UBEC, 36 g at 103 mm behind the hips; the bay v2 box, about 56 g at 45 mm. The whole robot's centre moves about
  11 mm back. A static check of the hand-set crouch against the feet is not conclusive while the joint directions
  are unverified; with the directions as assumed it puts the centre at the heels' edge and the body about 11 deg
  nose-up, where the IMU read about 6.5 deg.
- 2026-12-02, the as-built model in trainnr: `microduck-nano-built` (`microduck-nano-built@b2ce89341000`), the v2
  model with the trunk at 315 g and its centre 33 mm behind the hips (the estimate above), and a keyframe
  STAND_BUILT: a crouch (hip pitch 20, knee 30, ankle 10 deg, mirrored on the right) with the centre of mass over
  the middle of the feet, the trunk 13 mm lower than the zero pose. Its files are in the design repository's
  working copy (`sim/robot_scs0009_built.xml`, `sim/scene_scs0009_built.xml`, `sim/limits.json` from
  `export_trainnr_limits.py`), not committed. The task `nano-stand-built` (legged-walk, every command zero, neck and
  head pinned) passed its check; experiment `nano-stand-built-1` is its first training.
- The design's zero pose is not "legs straight": in the model each leg is a Z at zero, the thigh back and the shin
  straight down. The leg zeros on the board were read on 2026-11-30 with the legs held straight, 60 to 74 deg from
  the servos' middle at hip pitch and knee, which is what a horn fitted at the middle (the design's zero) would read
  in a straight leg. If so, those zeros are not the model's, and a policy's targets would land 60 to 74 deg away.
  To settle before anything trained runs on the robot: the legs driven to the servos' middle, compared with the
  design's side view.
- 2026-12-02, the newest design (agent-cad3d `2d1445e`, branch `neck-bay-v3-2026-12-01`, 2026-12-01) has a bay v3:
  the box moved forward over the hip-yaw servos and the UBEC flat under the UNO Q, modelled but not yet checked or
  printed (an open clash between the switch's plugs and the UBEC). With it the trunk would be about 291 g with its
  centre 18.5 mm behind the hips, against 315 g at 33 mm with the bay v2 on the robot. The robot keeps the bay v2,
  so `microduck-nano-built` stays on it; its revision `microduck-nano-built@5daa4ff79d7c` adds the bay v2's
  outline behind and above the old trunk mesh (two boxes, to 110 mm behind the hips), touching the floor only. Task
  `nano-stand-built-bay`, experiment `nano-stand-built-2`. The same commit gives the neck cradle side walls (about
  3 g more); which cradle is on the robot is not known, and the model keeps the plain one.
- 2026-12-02, the builder: the robot has the v3 neck cradle (side walls) and the bay v2. The model now carries the
  v3 cradle, 2.97 g more on the neck body (`microduck-nano-built@56514ef4cc8f`, 763 g in all against 765 weighed).
  Task `nano-stand-asbuilt` (its check names that stamp), experiment `nano-stand-asbuilt-1`; the two earlier runs
  were stopped. A task checked again after its robot's new revision keeps the old verdict and stamp, hence the new
  task: reported as trainnr#155.
- 2026-12-02, the first standing policy on the as-built model, all in trainnr: experiment `nano-stand-asbuilt-1`
  (1500 iterations, 39 min), policy `nano-stand-asbuilt-1-model_1499@45eaf93d75e4`. Evaluation
  `nano-stand-asbuilt-1-model_1499-cuda-seed1000-n40-pc62337@5b10fb1c8f8c`: it stayed up in 39 of 40 trials; the
  verdict says 12 of 40 because most trials were run with a speed command although the task declares none
  (trainnr#157). Exported as deployment `nano-stand-asbuilt-1`; the MuJoCo gate passed 20 of 20; the pre-flight
  refused it: the policy asks for targets up to 8.4 rad past left_hip_yaw's range, which the simulation hides and
  the firmware would clamp (trainnr#158). Not run on the robot.
- 2026-12-02, the legs driven to the servos' middle (`duck/mid.sh`: `bench-set --excite zero --to`, the angles of
  step 512 in the board's table), four at a time, held 20 s, the builder holding the robot: every joint reached it
  (within 1.6 deg), no fault, lowest 4.5 V, highest load 33 %. Raw steps read just after switch-off: 504 to 518.
  The builder compares the pose with the design's zero (side, front and three-quarter views).
- 2026-12-02, after the servo-middle hold and switch-off the builder reports the robot "comfortable standing".
  Raw steps then (left / right): hip yaw 511 / 515, hip roll 475 / 522, hip pitch 403 / 670, knee 359 / 641, ankle
  440 / 599; from the servos' middle, in degrees: hip pitch -32.0 / +46.3, knee -44.9 / +37.8, ankle -21.1 / +25.5,
  hip roll -10.9 / +2.9, hip yaw -0.3 / +0.9. IMU up vector (sensor axes) -0.985, -0.093, 0.143. A mirrored crouch:
  the legs settled from the middle pose under the robot's weight. Placed in the model it fits the feet only with
  every direction -1 (centre over the feet, trunk 102 mm up), against the design's reading of +1; open until a side
  photo is compared.
- 2026-12-02, direction test: the left hip pitch driven positive (direction 1 in the board's table) swung the leg
  **forward**; in the model a positive left hip pitch swings it back. With the design's finding that every joint
  follows one convention, and the limp crouch fitting the feet only that way, all fourteen joints get direction -1.
  The board's table now has `direction: -1` on the fourteen, every leg `zero_step` back to 512 (the servos were
  centred before their horns went on; the 2026-11-30 zeros were the straight-leg pose, not the model's zero) and the
  design's hip-pitch limits (85, mirrored) back. The beak keeps direction 1, not tested. Earlier table in the board's
  `duck/backup/table-before-directions-20261202/`. The robot's angles and the model's should now agree, to within
  a horn's spline tooth or two.
- The builder: limp, the robot sags and falls back; held stiff it stands a little taller, leaning slightly forward
  with the neck and head forward. `duck/stand.sh` now holds such a stance in the model's angles: knees 20, hip pitch
  5, ankles 12, neck -20 (forward: a positive neck pitch tips the head back in the model), head pitch 20, mirrored on
  the right; twelve servos.
- 2026-12-02, `stand.sh` with twelve servos: the legs reached the stance (every joint within 2.1 deg), then, with
  the head pitch lifting the head (from -38 toward 20 deg, load 78 %), right_hip_pitch read 4.0 V and the firmware
  switched all twelve off, 6 s in. The 5 V regulator again: twelve held with one lifting is too much.
- 2026-12-02, `stand.sh` again with 3 s groups: the same stop, 4.0 V (neck_pitch) while the head pitch lifted the
  head (load 79.5 %), 9 s in; the legs had reached the stance. The builder, of the first try: the neck was tilted
  back and one foot was forward. The neck read -17 deg, which in the model (direction -1) is forward: so the neck at
  least does not follow the legs' direction. Photo to come.
- 2026-12-02, direction check one joint at a time (`duck/dircheck.py`: each joint 12 deg in the board's table, the
  builder watching), with `direction: -1` everywhere: all ten leg joints move as the model says (hip pitch left back /
  right forward, knee left forward / right back, ankle left toe down / right toe up, hip roll and hip yaw both legs
  as the model). The neck went **forward** for a positive angle and the head pitch **back** (until the cable hubs
  on its rear stopped it), both the opposite of the model: neck_pitch and head_pitch get `direction: 1` (reflashed).
  head_yaw, head_roll (still -1) and the beak (1) are not checked. So the design's "one convention for every joint"
  holds for the legs and not for the neck and head pitch.
- 2026-12-02, leg zeros from symmetry: the builder stood the limp robot with both feet flat and side by side. Read
  (model degrees, zero 512, left / right): hip yaw 0.3 / 1.5, hip roll 6.7 / -11.1, hip pitch 2.1 / -12.9, knee
  24.9 / -9.1, ankle 17.9 / -19.1. Making the right foot the mirror of the left in the model takes right hip pitch
  +14.4 deg, right knee -12.6, right ankle +1.2: one spline tooth (14.4 deg on a 25-tooth spline) at the hip and
  about one at the knee. The other way round (the left leg off) would leave the body 23 deg nose-up with its centre
  on the heels, which a robot standing flat cannot be; with the right leg corrected the body is 5 deg nose-down and
  the centre over the middle of the feet, as the IMU roughly says. So right_hip_pitch `zero_step` 561 and
  right_knee 469 on the board (reflashed); the ankle's 1.2 deg and the hip rolls' 4.4 deg left as they are.
- 2026-12-02, **it stands.** `duck/stand_legs.sh` (the stance above, legs only, neck and head limp and tipped
  forward by hand): the ten leg servos reached it (within 1.7 deg), the builder set the robot on the desk, and it
  stood on its own until the hold ended at 40 s. No fault, lowest voltage 4.4 V, highest load 22.5 %. IMU after
  switch-off: up vector -0.997, -0.060, 0.045 in the sensor's axes, about 3.5 deg from level.
- 2026-12-02, stand at power-on (on the board only, the builder's request): the board's default app is now
  Microduck Nano (`arduino-app-cli properties set default`), so it starts at boot, and a user service
  `duck-stand.service` (enabled; the arduino user lingers, so it runs without a login) runs `duck/autostand.sh`:
  it waits up to five minutes for all ten leg servos, shows STAND 5..1 on the LED matrix, then holds the leg
  stance (`stand_legs.sh`) for up to a day. `systemctl --user stop duck-stand` switches the servos off (the robot
  goes limp); `systemctl --user disable duck-stand` turns the behaviour off. It is the scripted stance, not the
  trained policy, and it needs the bench build (`bench-set`).
- 2026-12-02, power-on stand tried: switched on, the service waited for the app and servos, counted down and stood
  the robot about 30 s after power-on (legs within 2 deg, 4.6 to 4.8 V, loads at most 16.5 %).
- Then the neck and head held as well (`duck/stand_all.sh`, twelve servos: the legs, neck -15, head pitch 15; legs
  first, 3 s a group): held the full 60 s, no fault, lowest 4.4 V (neck), highest load 30 %. The neck stopped at -11
  of -15. The two earlier twelve-servo tries failed while the head was lifted about 58 deg; this one lifted it about
  17. The power-on service now waits for all twelve and holds `stand_all.sh`.
- 2026-12-02, two more power-ons. One took about 2 minutes to stand (the app's container started 18 s after the
  board; the service then waited 1.5 min for the twelve servos; cause not recorded). The service now logs each
  check and checks every 2 s. The next took 18 s to find all twelve answering (the firmware's functions appeared
  then), but 4 s into standing up from the slump right_hip_pitch read 4.0 V at 58.5 % load and the firmware
  switched all twelve off: lifting the whole robot with twelve armed is too much for the 5 V regulator, where
  holding twelve was not. `autostand.sh` now stands up with 5 s groups and, if the twelve stop early, falls back to
  the legs alone (LEGS 3..1 on the matrix).
- 2026-12-02, stand-up from a pose the builder bent by hand (hip pitch 26 / -36 deg): `duck/standup.sh` (legs
  alone first, then all twelve) and its legs-alone fallback both stopped at 4.0 V with right_hip_pitch at 58.5 %
  load, the hip still at -34 deg: even ten servos cannot lift the robot out of a deep hip bend on the 5 V
  regulator, where they could from the slump it settles into by itself. Idle afterwards 4.7 to 4.9 V, so not a flat
  battery. Getting up from an arbitrary pose waits for the UBEC.
- 2026-12-02, head direction check, one servo at a time with the builder watching: head_yaw positive turned the
  head to the robot's left, as the model (direction -1 kept; it reached only 10 of 20 deg at 64.5 % load the first
  time). head_roll was stuck against its left stop (reading 15.0 deg all day, 72 % load to move it); once freed by
  hand it moved at under 20 % load, and negative tilted the head to the robot's right, as the model (direction -1
  kept); its right stop came at about -9 deg, so the travel is about -9..+15 in the old zero: `zero_step` 502
  (3 deg) and limits +-11 on the board. The beak, at direction 1, pushed into its closed stop (76.5 % load, no
  movement); with `direction: -1` it opened 14 deg at 16.5 % load. Reflashed.
- So every joint's direction is now checked on the robot: the ten leg joints, head yaw, head roll and the beak are
  -1; neck pitch and head pitch are +1.
- 2026-12-02, fast head moves (the builder asked to see how fast the head can go): a run of four `bench-set` sines
  at `--hz 50` (yaw, head pitch, neck, beak) left the firmware not answering (the router logged undecodable packets
  at 15:50:06; `router socket: Resource temporarily unavailable`); restarting the app brought it back. Every earlier
  `bench-set` ran at 25 Hz without this; why 50 Hz broke the link is not known. Then head_yaw alone, +-30 deg every
  1.5 s at 25 Hz: 94.5 % load and 4.0 V, under-voltage, at -9.4 deg. With the first yaw test (64.5 % at +10 deg),
  the head's yaw seems blocked beyond about +-10 deg.
- 2026-12-02, head roll and yaw: the yaw jammed (84 to 97.5 % load, under-voltage, at -10 deg) whenever the roll was
  not level, as the design's interlock says (yaw outside +-1 deg only with the roll within +-1). Narrowing the roll
  to +-8, then +-5 did not help, because the roll's zero was wrong: the builder set the head level by hand and it
  read step 448, 54 steps (about 16 deg, one spline tooth) from the 502 used. So the "15 deg" the roll sat at all
  day was level, and every "0" tilted the head about 16 deg to its right. Now `zero_step` 448, limits +-10.
  `bench-set --hold NAME,...` (new) keeps the roll level and armed while the yaw swings: +-25 deg every 1.5 s at
  31.5 % load and 4.7 V, no fault.
- 2026-12-02, power-on after a restart: the twelve-servo stand-up stopped on under-voltage at the neck and the
  legs-alone fallback took over; the builder: it first leaned back and fell on its back, then the legs straightened,
  and it had to be stood on its feet by hand. Moving the knees and ankles first (the first group) and lifting the
  neck both move the weight back. `autostand.sh` now stands up on the legs alone with all ten joints moving
  together over 4 s (`GROUP=10 PERIOD=4 stand_legs.sh`); in the as-built model that path keeps the centre at least
  26 mm in front of the heels, against 18 mm for knees-and-ankles first. The neck is left where it falls (forward).
- 2026-12-02, power-on with all ten leg joints together over 4 s: under-voltage at right_hip_pitch (4.0 V, 58.5 %)
  2.4 s in, the hips still at 20 / -23 deg: lifting the robot out of its slump trips the 5 V regulator whichever way
  the joints are ordered. Until the UBEC: `autostand.sh` shows LIFT ME for 8 s, counts down, and the legs take the
  stance in the air (where every move today stayed well inside the supply), then the builder sets it down and it
  holds.
- 2026-12-02, power-on with the beak as the cue (the LED matrix faces down in the bay, so the builder cannot see
  it): the beak flaps for 10 s, the builder lifts the robot, the legs take the stance in the air 2 s after the beak
  stops, the robot is set down and holds (legs within 1 deg of the stance, 4.6 to 4.9 V, loads at most 13.5 %).
  One try before it did not move the legs; its log was lost to a restart.
- 2026-12-02 evening, the power-on stand's hold ended by itself: `duckd: router socket: Resource temporarily
  unavailable` after holding a while at 25 Hz, the firmware no longer answering until the app was restarted. The
  same as the 50 Hz head run earlier, so not the rate alone. Open: the link between the two processors stalls during
  long runs.
- 2026-12-03, a show (`scripts/bring-up/show.keys`, `bench-set --keys`, new): all fifteen servos, the robot taken to
  the stance in the air and set down, then two squats (knees 8 deg deeper, feet kept flat), looking left and right
  with the roll level, two nods, a head tilt, a neck bob and two quacks. Played to the end (40 s), no fault, lowest
  4.1 V (neck), highest load 46.5 % (left knee in the squats).
- 2026-12-02 evening, the microcontroller hang again, a third time: the power-on stand held about 3 minutes, then
  `duckd` got `router socket: Resource temporarily unavailable` and every call timed out until the app was
  restarted; the router logged nothing at that moment. Each time a run was in progress (a 25 Hz hold twice, a 50 Hz
  sine once); this time a second `duckd` had just connected to the router (it refused its arguments before calling
  the firmware). Board software: arduino-router 0.11.0, arduino-app-cli 0.14.1, the zephyr core's
  Arduino_RouterBridge. Others report Bridge hangs on this board, and arduino-router once ran calls in parallel and
  answered them out of order (forum, not confirmed as this). Until it is found: one client on the router while a run
  holds, and a soak test (a long hold with the robot lying down) to reproduce it. The firmware has no watchdog, so a
  hung microcontroller leaves the servos as they were last told.
- 2026-12-02 evening, the fall on the face pulled the UNO Q-to-adapter jumpers off: no servo answered, not a byte
  on the bus, until the builder reseated them; afterwards all fifteen answered.
- 2026-12-03, a tantrum (`scripts/bring-up/tantrum.keys`): the stand stopped and at once all fifteen servos armed,
  the legs held in the stance while the head shook (yaw +-25 to +-30), the neck stamped, the head shook ear to ear,
  the beak snapped and squawked, then a huff; held to 45 s. No fault, lowest 4.2 V, highest load 55.5 % (beak),
  neck and head pitch about 52 %; the right hip roll pushed to -5.9 deg at 52.5 % by the head's swinging.
- 2026-12-04, the UBEC in place of the Mini560 (jumper on 6.0 V; battery -> main switch -> UBEC in and the board's
  VIN; both UBEC output leads into the adapter's screw terminal). At rest all fifteen servos read 5.8 to 6.1 V.
  From the desk, with nobody lifting it: the ten leg joints together over 3 s, held 120 s: lowest 5.7 V, highest
  load 28.5 %. Then all fifteen together over 3 s (legs in the stance, neck -15, head pitch 15, yaw and roll 0,
  beak 2), held 120 s: lowest 5.5 V (neck, right hip pitch), highest load 30.5 % (ankles), every joint within 2 deg
  of its goal, no fault. On 5 V the same moves stopped at the 4.05 V cut-off.
- 2026-12-04, every joint in turn on the UBEC (`scripts/bring-up/exercise.keys`, 48 s, all fifteen): handed over
  from the power-on stand, three squats (knee +10, hip pitch and ankle +5), hip roll +-4 and hip yaw +-6 (mirrored),
  neck nods with the head level, head pitch 30 / 0, yaw +-40, roll +-8, three quacks. No fault, no missed
  exchange; lowest 5.4 V (neck), highest load 64.5 % (head pitch). The right hip roll again ended pushed off its
  goal (-3.5 deg at 43.5 %), as in the tantrum; the right hip pitch -7.3 for -5.
- 2026-12-04, stepping in place held in the air (`scripts/bring-up/step.keys`: both hip rolls -5 / +5 to rock, one
  leg drawn up knee +12, hip pitch and ankle +6): 20 s, no fault, lowest 5.5 V, highest load 39 % (left knee).
  The first try was refused: a fault latched in a bench-set slot since the run before; `duck_bench_disarm` clears it.
- 2026-12-04, stress tests at the firmware's own limits (180 deg/s, stop at 90 % for 1 s): in the air, all fifteen
  swinging at full speed together (`stress_air.keys`): lowest 5.1 V (neck), highest load 57 % (neck; knees, head
  pitch and yaw, beak 51-55 %). On the desk, squats at full speed, three each at knee +10, +20, +30 with hip pitch
  and ankle half that, 0.35 s down and up, then fast head shakes (`stress_desk.keys`): lowest 5.3 V, highest load
  69 % (left knee; right knee 61.5 %), no fault.
- 2026-12-04, a dance on the desk (`scripts/bring-up/dance.keys`, all fifteen keyed every half beat at 120 bpm:
  bounce, twist, side-to-side rock with hip roll +-4, finale with knee +24 bounces and neck stamps, a bow): played
  to the end, no fault; lowest 5.1 V (left knee), highest load 79.5 % (head pitch, in the bow or the stamps),
  knees 75-76.5 %, neck 72 %. The hardest run yet: about 10 % under the 90 % stop.
- 2026-12-04, the dance's first version toppled in its bow (neck -45 in 0.6 s with the knees bent) and nearly fell
  in the bounce (neck swinging -25 / -6 every beat): fast, large neck swings move the robot's balance point and
  kick the body. Second version, the neck kept within -20..-12 and the head pitch alone nodding, the bow shallow
  (neck -28) and slow (1.2 s): played to the end, no fault, lowest 5.2 V; neck 36 % (was 72), head pitch 58.5 %
  (was 79.5); the right knee 82.5 % in the finale's knee +24 bounces, the closest any run has come to the 90 % stop.
- 2026-12-04, the second dance toppled at its end (the finale's last knee +24 bounce, just before the quacks).
  Third version: finale bounces knee +16, a second's rest, the bow by the neck and head only (neck -24 over 1.2 s):
  played to the end, no fault, lowest 5.3 V, highest load 72 % (left knee; right knee 58.5 %, neck 28.5 %).
- 2026-12-04, a jump tried at the end of the dance (crouch to knee +48, then stretched as fast as the firmware allows
  to knee +5): the stretch pushed the robot forward as well as up (it stands leaning forward over its feet, rear
  heavy) and it fell on its front; it never left the desk. Not expected to: holding the robot in a deep crouch takes
  much of the knees' torque, and 180 deg/s of knee gives the body about 0.15 m/s. Taken out of the dance. After the
  fall the board restarted four times within about four minutes (most likely a power lead shaken loose; not
  confirmed); after the builder's restart it stayed up, all fifteen servos at 5.8 to 6.1 V.
- 2026-12-04, walking by a fixed sequence (open loop: positions only, nothing reads the IMU). The rock check showed
  the sign is right (both hip rolls -9 lean the robot onto its left foot). Slow keyed steps (`walk.keys`; rock 5 to
  10, knee lift 12 to 18, the lifted leg rolled out 5) never lifted a foot: with no ankle roll the robot only tips
  onto its feet's edges, and the feet slid a few mm. Fast keyed steps (`fastwalk.keys`, `strongwalk.keys`, two a
  second) slid or fell, the servos out of step (a few keys a step, each eased into and out of, some joints held at
  180 deg/s) and the right hip pitch up to 85.5 %. Every joint on one continuous rhythm keyed every tick
  (`smoothwalk.keys`) moved together: at two steps a second with knee +26 and stride 14 it fell (right hip pitch
  91.5 %); at 1.4 s for two steps, a sin^2 lift (knee +24, zero speed at lift-off and landing), stride 9 and the
  rock 0.8 rad ahead, the builder judged it much better: highest load 55.5 %, lowest 5.4 V.
- 2026-12-04, the microcontroller hang a fourth time, with no second client: after a power-on, the power-on stand
  armed the legs and 12 s into the hold `duckd` got `router socket: Resource temporarily unavailable`; nothing else
  had called the router since the boot. The app's restart brought all fifteen back. So the hang does not need two
  clients at once; a watchdog in the firmware (and `duckd` retrying the socket) are still to do.
- 2026-12-04, the board resets under load: `walk11.keys` (`make_walk.py --stride 11`) ran about 20 s, to where the
  steps reach full size, then the router logged a burst of `decoding packet: invalid packet, expected array` and the
  board's log ends: the Linux side lost power. After the builder's restart it reset twice more while the power-on
  stand lifted the robot; with the stand stopped it stayed up, and all fifteen servos answered (5.7-6.0 V, 20-25 C).
  After a power-off the stand held, but `walk16.keys` (the `smoothwalk` settings, 16 steps) reset the board again
  partway through. The servos have the UBEC's 6 V; the board's VIN is the battery itself, so a sag under the servos'
  current resets it. Most likely the battery (850 mAh, on for most of the day's tests); not measured, as nothing on
  the robot reads VIN. Charged before the next walk; if a full pack still resets, look at the VIN and GND jumpers and
  the splices. A low-battery reading (VIN to an ADC through a divider) is worth adding: the pack has no cut-off.
- 2026-12-04, later, on the charged battery: still resets, so not the battery. The power-on stand reset the board
  as it armed the legs; so did a 6 s soft stand from a pose already near the stance (`softstand.keys`), which draws
  little. One servo held still (left hip yaw) did not reset it, but after 9 ticks an exchange with the firmware
  failed and the firmware switched the servo off, and the router logged a burst of `decoding packet: invalid packet,
  expected array` at that moment: the link between the Linux side and the microcontroller is corrupted while the
  servos take current, and with more current the whole board resets. Suspected: the servos' ground return is open
  or loose (UBEC IN black at the ground splice, or UBEC OUT black in the adapter's terminal), so their current comes
  back through the UART adapter's thin ground wire and the board. The resets began after the jump fall. Not yet
  checked. The beak servo no longer answered on the bus (its cable, probably knocked loose in a fall).
