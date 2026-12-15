# Faster walking: tracked gait above 0.8 m/s

Notes from the faster-walking work. The physical DCM walker (`locomotion/controller.ts`) is stable up to about 0.6 m/s.
Above that, walking is meant to be driven by an animation: a kinematic gait reference that the fully simulated body
tracks, as in animation-driven simulated characters in games. This document covers the design, the measured numbers and what failed.

**Summary.** The pieces are built and are off by default: the pose-source interface, the procedural walk/jog, the
tracker layer, the switch between walker and tracker, the push hand-over and the walking report. With the feature
unused, the simulation is bit-identical to main. The tracked gait is **not yet robust**. At 1.0 m/s it walks the full
14 s command in 3/3 seeds and passes 2/3 runs. At 1.4, 2.0 and 3.0 m/s it fails every run: it falls or gives the body
to the balancer after 5 to 10 s, at about 1.2 to 1.5 m/s on the way up. A root assist of up to 0.2 m·g does not fix this.

## Design

### Pose source (`gaitSource.ts`)

`GaitPoseSource.sample(time, out)` fills a `GaitSample`:
- the joint targets (`pose`, `weight`);
- the root velocity, in the heading frame;
- the yaw rate;
- the pelvis orientation relative to the heading;
- the foot contacts;
- the stride phase.

Two methods are optional: `setCommand(speed, turnRate)` (for a blendable source) and `reset(phase, speed)`. The procedural
gait is one implementation. A host animation can be another: pass it as `CharacterControllerOptions.tracked.source`.

### Procedural gait (`proceduralGait.ts`)

A parametric walk and jog, with no animation files:
- **Timing.** The cadence, duty factor, step width, swing height and pelvis drop come from the existing `gaitAt` models
  (walk and run). They are blended over 1.9 to 2.3 m/s.
- **Pelvis.** Vertical bob (it inverts for running), lateral sway, yaw and a turn bank of atan(v·ω/g).
- **Stance foot.** Planted: it moves back at the walking speed in the pelvis frame. Heel strike pitches the toe up over
  the first 12 % of stance. The heel rises over the last 40 % of stance, pivoting on the toe.
- **Swing foot.** Minimum-jerk from lift-off to the next foothold, with a clearance arc.
- **Legs** by analytic leg IK. **Arms** swing against the legs. The trunk twists and the head stays level.
- **Test** (`tests/behaviours/trackedGait.test.ts`). The stance foot is planted at 1.0, 1.4 and 3.0 m/s. The duty factor
  is above 0.5 for a walk and below 0.5 for a jog.

### Tracker layer (`tracker.ts`, `TRACK_PARAMS` in `trackerParams.ts`, layer id `gaitTrack`)

The whole body is simulated. Every force is either an internal joint torque pair or the explicit, logged root assist.

**Clip timing and speed**
- The clip runs on its own clock.
- Time warp: the clock slows to ×0.3 (for at most 0.2 s) while a foot that the clip has already put down is still in the
  air. It speeds up to ×1.5 while a foot that landed early waits for the clip's touchdown.
- The clip speed is the command, limited to the body's own speed + `leadSpeed` (0.25 m/s) and to no less than the body's
  speed − 0.3. Without this limit the clip's stride ran away from the body.

**Stance legs**
- IK to the planted feet, with the clip's heel-rise pivot.
- Pelvis target: the clip's pelvis orientation about the heading. Height: the clip's pelvis height above the support
  ground, read from the foot sensors (no fixed penetration offset), with a velocity lead for the damping lag.
- Tone `legStiffness` 3 ("soft keyframe"). The stance ankle tone drops to 0.3 × the leg tone in single support, so the
  feed-forward ankle torque sets the centre of pressure.

**Swing foot**
- Target = the planted support foot + the clip's swing offset from its support foot (led by `swingLead`) + `placeGain` ×
  the capture-point error against the clip, capped by `placeLimit`.
- A minimum step width, a ground probe and `swingClearance` (+4 cm on a sin profile). The tracked foot lags the clip and
  would otherwise scuff.
- 50 % position feedback, capped at 5 cm.
- When a touchdown counts:
  - a contact near the target (within 12 cm) after half the swing;
  - a loaded contact after 75 % of the swing;
  - any contact after 110 % of the swing.
- An earlier contact is a scuff: the foot lifts 4 cm. A foot that has waited too long to lift lands where it is.
- `placement` 1 replaces the target with the walker's DCM foothold plan (periodic-orbit offsets and a closed-loop
  prediction to touchdown). This was measured and is worse (see below), so it is off.

**Feed-forward** (internal torque pairs through `createJointTorques`)
- Stance support force (m·g + height PD) at a centre of pressure that tracks the capture-point error inside the sole,
  split between the feet by the lever rule in double support.
- Trunk attitude torque, reacted by the stance hip(s).
- Gravity of the trunk, head and swing leg.
- Limit: 0.85 × peak torque.

**Strength.** `legStrength` 1.6 = torqueScale of the hip, knee and ankle drives while tracking: hip and knee 352 N·m,
ankle 192 N·m. This is a stronger muscle, not an outside force, and it is reported. Measured: at 1.0 to 2.0 m/s it
raises the mean survival time from about 7 s to 9.7 s (sweep below).

**Root assist** (`rootAssistMax`, default 0 = off)
- Force m·`rootAssistKv`·(v_ref − v), capped at `rootAssistMax`·m·g, plus an upright torque.
- Every step it acts is logged: `TrackDebug.assistF`, `assistFrac` and `CharacterController.state.assist`. The walking
  report prints the mean and the max.

**Hand-over** (`handOver` 1) emits `recover` on any of these:
- a momentum jump above 20 N·s;
- a velocity error above 0.7 m/s for 0.1 s;
- a capture-point error above 0.4 m.

`CharacterController` then gives the body to `bodyBalanceB`, with velocity continuity: the balancer starts warm, as in
the walker's `recoverHandOver` path. The balancer then steps or falls through the existing fall behaviour. When balance
recovers and a velocity is still commanded, the walker restarts, and the tracker takes over again at the next qualifying
footstep. The tracker gives up with `balanceLost` at a trunk tilt above 50° or a pelvis height below 0.7 × the clip's.

### Switching (`characterController.ts`)

`CharacterControllerOptions.tracked = { enabled, upSpeed 0.8, downSpeed 0.6, params, source }`. With `enabled` false,
which is the default, nothing is constructed.

- **Up.** At a walker footstep, when the command is at or above `upSpeed` and the body moves at `upSpeed` − 0.15 or
  faster. The tracker starts from the landed foot. Its command and heading are the body's actual velocity along the
  walker's command, not the command itself. Starting from the command handed the body a 0.35 m/s velocity step and the
  tracker gave up within 0.3 s.
- **Down.** At a tracked footstep, once both the command and the body speed are at or below `downSpeed` (+ 0.1 for the
  body). The walker warm-starts (new `warmStart` param, default 0): no gait initiation, the other foot swings first.
  Switching on the command alone stopped the walker from about 1 m/s and it fell: `walk-track-1.0` went from 0/3 to
  2/3 runs once the body-speed condition was added.
- **Fade.** Each layer fades over 0.25 s. The switch lands at a footstep, so the support foot is the same on both sides.

## Numbers (all measured)

Unless stated otherwise: `npm run walking:report -- --seeds 1,2,3`, defaults (root assist 0, pure physics).
- 14 s command, judged from 5 to 7 s after the start until the command ends.
- Each run has a small seed-dependent pelvis push at 0.5 s.
- The walker runs with the default `recoverHandOver` 1, as a host would use it.
- Determinism: every scenario reproduces its seed-1 hash (16/16 main, 12/12 pushes, 5/5 per assist cap).

### Rungs

Pass needs all of the following: survived, |speed error| ≤ 15 %, mean planted-foot slip ≤ 0.05 m/s, head-height
standard deviation ≤ 4 cm, trunk pitch and roll RMS ≤ 8°, penetration ≤ 3 cm, and still at the end. All values are
medians over 3 seeds. "speed" is the mean speed along the command in the steady window. "slip" is the contact-point
speed of a loaded foot. "tracked" is the fraction of the window on the tracker.

| scenario | pass | fell at (s) | speed (m/s) | speed err | slip mean/p95 (m/s) | pen max (m) | head std (m) | pitch/roll RMS (°) | pelvis (m) | assist |
|---|---|---|---|---|---|---|---|---|---|---|
| walk-track-0.8 | 0/3 | 4.9 | 0.60 | -25 % | 0.050/0.256 | 0.021 | 0.015 | 1.9/1.1 | 0.948 | 0 |
| walk-track-1.0 | 2/3 | (3/3 walk the command; 1 fails "still at end") | 0.94 | -6 % | 0.045/0.276 | 0.020 | 0.013 | 1.4/0.7 | 0.943 | 0 |
| walk-track-1.4 | 0/3 | 11.5 (1 recovered) | 0.49 | -65 % | 0.049/0.229 | 0.010 | 0.020 | 2.2/0.9 | 0.948 | 0 |
| walk-track-2.0 | 0/3 | - (3 recovered) | 0.44 | -78 % | 0.083/0.237 | 0.021 | 0.034 | 3.8/1.5 | 0.939 | 0 |
| walk-track-3.0 | 0/3 | 13.0 (1 recovered) | 0.47 | -84 % | 0.066/0.335 | 0.014 | 0.022 | 2.6/1.3 | 0.947 | 0 |
| walk-phys-0.8 (walker alone) | 1/3 | 5.9 | 0.70 | -12 % | 0.020/0.053 | 0.016 | 0.003 | 1.2/0.4 | 0.941 | 0 |
| walk-phys-1.0 | 0/3 | 6.6 | 0.32 | - | 0.011 | 0.021 | 0.011 | 1.3/0.2 | 0.849 | 0 |
| walk-phys-1.4 | 0/3 | 5.0 | - | - | - | 0.023 | - | - | - | 0 |

How to read the 1.4 to 3.0 rows. "Recovered" means the tracker handed the body to the balancer, the balancer caught it,
and the character walked on from the walker. The speed rows are therefore mostly walker speeds after a recovery. On the
way up to the commanded speed, the tracked gait does not get past about 1.2 to 1.5 m/s.

At 0.8 the walker fails before the switch, at 4.9 s in all three seeds. With `recoverHandOver` 0 and no seed push, the
walker alone walks 0.8 m/s for 12 s (seeds 1 and 2, dev probe). The runs here differ by the hand-over and the push.

The turn, start/stop, slope and push results below were measured before the down-switch fix (commit 3d8ae15). The rung
table above was measured after it; its rows other than 1.0 m/s are identical in both runs.

**Turns** (`walk-turn-90-1.0` / `-1.4`): 0/3 and 0/3. Median fall at 9.7 s and 10.8 s. The 1.4 run had 2 recoveries.

**Start/stop** (`walk-startstop-1.2`, twice from standing): 0/3. Two runs recovered (the hand-over) and one fell. The
speed check fails because the body does not reach 1.2 m/s in the window.

**Slopes** (±5°, 1.0 and 1.4 m/s): 0/12. Median fall times are 4.8 to 10.9 s. The slip is higher downhill:
0.10/0.66 m/s at 1.4.

### Root assist (rungs `walk-track-*`, 3 seeds each)

| cap (× m·g) | pass | 0.8 fell / outcome | 1.0 | 1.4 | 2.0 | 3.0 | assist mean (frac m·g, 1.0 rung) |
|---|---|---|---|---|---|---|---|
| 0 | 2/15* | 4.9 / 3 fell | 3/3 walk the command | 1 rec, 2 fell | 3 rec | 1 rec, 2 fell | 0 |
| 0.05 | 0/15 | 9.2 / 1 rec, 2 fell | 3 fell after the stop | 2 rec, 1 fell | 2 rec, 1 fell | 2 rec, 1 fell | 0.028 |
| 0.1 | 0/15 | 11.3 / 1 rec, 2 fell | 1 walked, 2 fell after the stop | 1 rec, 2 fell | 2 rec, 1 fell | 3 rec | 0.032 |
| 0.2 | 0/15 | 17.9 / 1 walked, 1 rec, 1 fell | 3 fell after the stop | 3 rec | 3 rec | 2 rec, 1 fell | 0.033 |

\* The cap-0 row includes the down-switch fix. The assisted rows were measured before that fix. Every 1.0 m/s fall in
those rows happened after the stop (median 17.4 s), which is the bug the fix removed.

Even 0.2 m·g does not carry the gait past 1.4 m/s. The failure is in stepping, not in a force deficit.

### Pushes while walking

`walk-push-1-{fwd,back,left,right}-{30,60,100}`: walking at 1.0 m/s on the tracker, pelvis push at 6 s, 10 seeds each,
120 runs. Pass = a recovery or a clean fall (balanceLost, then the fall behaviour). **120/120.**

| impulse (N·s) | fwd | back | left | right |
|---|---|---|---|---|
| 30 | 4 recovered / 6 clean fall | 8 / 2 | 8 / 2 | 5 / 5 |
| 60 | 0 / 10 | 7 / 3 | 6 / 4 | 0 / 10 |
| 100 | 0 / 10 | 7 / 3 | 0 / 10 | 0 / 10 |

- Every push of 30 N·s or more triggers the hand-over (threshold 20 N·s), so none is absorbed by the gait itself.
- Switch counts of 29 to 38 per 10 runs at 30 N·s, against 20 in the runs with no hand-back, show that recovered runs go
  back to walking and then to the tracker.
- The pass rule only separates clean from unclean falls. "Recovered" is the useful number.

### Boundary blend (`walk-blend-0.5-1.0`: 0.5 → 1.0 → 0.5 m/s over 4 s ramps)

The jumps are measured over ±0.1 s around each switch. They are compared with the same jump at ordinary moments of the
run (p95):
- **Up and down switches** (8 over 3 seeds, after the down-switch fix): pelvis height jump max 0.069 m (ordinary p95
  0.032 m); speed jump max 0.40 m/s (ordinary 0.37 m/s; 0.28 m/s before the fix). The speed is about as continuous as
  ordinary walking. The pelvis height max comes from a run that fell afterwards.
- **walk-track-1.0 switches** (up at about 1.8 s, down at the stop): pelvis 0.024 m (ordinary 0.036 m), speed 0.26 m/s
  (ordinary 0.41 m/s).
- Blend passes 1/3. The other two fail by a fall in one run and slip/head in the other.

### Gravity compensation (`RAGDOM_MUSCLES='{"gravityCompensation":{"scale":1}}'` vs off)

The walker figures come from the locomotion rungs (`--filter rung --params '{"recoverHandOver":0}'`, 3 seeds); "pelvis"
is pelvis Y.

| | off | on |
|---|---|---|
| walker rungs pass | **8/9** | 6/9 (rung-0.2 "still at end" fails 3/3) |
| walker pelvis Y 0.2 / 0.4 / 0.6 | 0.953 / 0.954 / 0.953 | 0.954 / 0.954 / 0.953 |
| walker capture-point RMS 0.6 | 0.093-0.096 | 0.094-0.105 |
| tracked rungs pass (walk-track, 15 runs) | 2/15 | 2/15 |
| tracked pelvis (1.0 / 1.4 / 2.0) | 0.943 / 0.948 / 0.939 | 0.943 / 0.945 / 0.933 |
| tracked tracking error, m/s (1.0 / 1.4) | 0.15 / 0.21 | 0.15 / 0.24 |
| tracked median fall (1.4 / 3.0) | 11.5 / 13.0 s | 8.2 / 8.7 s |
| walker alone (walk-phys, 9 runs) | 1/9 | 1/9 |

There is no measurable sag to remove: both controllers already carry the gravity of what they move in their own
feed-forward, and the muscle-layer compensation yields to joints that get a behaviour assist. Turned on, it mostly
changes the arms, it costs three walker runs, and the tracked runs fall sooner. **Recommendation: keep it off (the
current default).**

### Existing judges (feature off, this branch)

- `phase2:decide -- --balance B`: 1524/1810.
- `phase3:report`: 779/2080 (699 falls passed + 80 non-fall runs; 0 hash mismatches).
- `phase4:report`: 958/980 (cross-run 132/132).
- Locomotion rungs: 8/9.
- `npx vitest run`: 776 pass before the new test file; 781 with it.
- `npx tsc --noEmit`: clean.
- Bit-identical with the feature off: 30 walker runs (rungs, walk, start/stop, turns) give the same trajectory hash on
  main (410d25d) and on this branch.

## What failed, and what was learned

- **Placing the swing foot at "clip offset + gain × capture-point error"** keeps the clip's step rhythm. The physical
  foot lags the clip by 0.2 to 0.5 m at peak swing speed: the clip's swing foot reaches about 6 m/s at 1.4 m/s. A late
  contact (a scuff) then landed the foot behind the stance foot. Three fixes helped:
  - touchdown only near the target, or loaded late in the swing;
  - extra clearance;
  - a forced landing only when the foot is actually on the ground.
- **The walker's DCM foothold plan in the tracker** (`placement` 1) was worse: mean survival 5.0 s against 9.3 s in the
  sweep. The body's speed swings by about ±0.4 m/s within a step, the closed-loop prediction overshot, and steps came
  out too long (0.8 m at 1.0 m/s).
- **Projecting the capture-point error to touchdown** (× e^{ω·t_remaining}) in the clip-offset placement made it worse
  (1.0 m/s: 6.2 s → 0.6 to 1.9 s).
- **A stiffer swing leg (3.5), a stiffer trunk, a lower or higher placement gain, a wider minimum step width**: all
  within noise or worse. Survival is chaotic in the parameters, which suggests the margins are thin everywhere.
- **The clip's reference velocity.** The COM-minus-sole difference of the clip oscillated between 0.46 and 1.77 m/s,
  because the swing leg moves the COM in the pelvis frame. The pelvis-minus-sole difference is clean. A sign error in it
  once made the reference velocity negative.
- **The lateral failure is shared with the walker.** At 1.0 m/s and above, the walker alone falls the same way. The
  stance foot lands only 8 to 10 cm from the other foot, with the COM over the old foot. The body then falls toward the
  swing side during the next stance: the lateral speed grows from 0.05 to 0.7 m/s in 0.5 s. The side is not
  body-relative: headings 0, π/2 and π fall to different body sides. So this is a lateral foot-placement problem above
  about 1 m/s, common to both controllers, and not a rig asymmetry.
- **Allocation.** A tracked walking step allocated about 2 kB more than a walker step in a coarse V8 counter probe
  (75.6 vs 73.4 kB/step under tsx, both far above the stack-test budget). The per-step state is in Float64Arrays, and
  events reuse their objects. The remaining 2 kB has not been tracked down.

## Next steps

1. **Lateral placement above 1 m/s.** This fails for both the walker and the tracker, so fix it there first. Candidates:
   - a step-width floor that grows with the lateral capture-point error;
   - check the yaw: the pelvis yaw drifts by 4 to 17° before the lateral falls.
2. **Swing execution.** The swing leg cannot follow a minimum-jerk swing at the clip's timing. Options: a swing
   trajectory planned from the actual foot state at lift-off, or swing feed-forward torques (the arm-reach inverse
   dynamics already exists).
3. **Stop on the tracker.** At the stop, the hand-down often goes through a balancer recovery (2 of 3 runs at
   1.0 m/s). A decelerating clip whose last step lands square would be cleaner.
