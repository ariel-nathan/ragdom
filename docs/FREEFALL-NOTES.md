# Free fall: the airborne stage and its judge

What the body does while it is unsupported and falling (dropped, walked off a ledge, thrown), and how it meets the ground.
Code: `src/behaviours/library/falls/airborne.ts` (stage), `falls/poses.ts` (AIR_* pose tables), `falls/params.ts` (air*
params), `falls/fall.ts` (two calls), `falls/index.ts` (`recoverFromAir`). Judge: `src/harness/scenarios/freefall/`,
`npm run freefall:report`.

## Where it lives

The airborne stage is part of `bodyFall`, not a new layer. Any airborne fall therefore goes through one fall layer, whatever
started it (balanceLost 'feetOffGround', the injury director, a walk-off, a scenario). The fall layer already owns the
protective pose, the impact, roll, settle and rest phases, the rest poses and the get-up hand-over. The airborne stage
handles only the flight and the landing, then fades back into that machinery. Nothing is duplicated: a medium or high
landing ends in the fall's own IMPACT / ROLL / SETTLE / REST, and the get-up (AnimatedGetUp) starts from the fall's
`atRest` as before.

- `fall.ts` calls `air.update()` before the protective pose is written, and `air.write()` after it. `write()` nlerps the
  stage's joint targets over the protective ones by the stage weight (times the limb capability `capB`) and sets tone and
  damping. Each call is guarded by `dc === 0 && ko === 0`, and the stage is inactive at consciousness 0.
- There are no external forces: everything goes through joint targets, tone and damping. The judge checks that the net
  assist force stays below 1 N during flight and landing. Measured: 0.00 N in every run.
- Limp, rigid and "today" modes don't run `bodyFall`'s airborne path. Their 660 judge runs are hash-identical to main.

## Stages

1. **Flight.**
   - **Activation:** airborne for `airDelay` (0.05 s), with at least `airMinFlight` (0.12 s) of predicted fall left. The
     prediction is ballistic: the clearance of the lowest part over a raycast to the ground under the predicted landing
     point.
   - **Upright gate:** a body that is not upright (pelvis tilted more than 30°, or trunk turning faster than 2 rad/s about a
     horizontal axis) starts the stage only when at least `airLongFlight` (0.35 s) of fall is left. Bodies tipping over a
     ledge or down a slope are airborne for a moment too. Without this gate, phase 3 lost 19 of 20 ledge runs and 8
     slope-up-backward runs (head impulse); with it, those families match main exactly.
     The upright path also requires a fall that began in the air: airborne for the layer's whole life. A fall that started
     on the ground (pushed off a ledge) and then left it is a topple, so it gets the stage only for a long flight. Without
     this rule, the 21-part body's phase 3 ledge-forward lost 2/10.
   - **Brush rule:** a contact while more than 0.12 s of flight was still predicted ends the stage instead of counting as
     the landing (a foot brushing the ledge edge).
   - **Flail:** the arms windmill (a shoulder flexion/abduction ellipse, elbows following) in the sense of the trunk's
     pitch rate, and the legs pedal. Frequency, phase and amplitude are seeded per limb, and the amplitude grows with the
     rotation rate.
   - **Orient:** an attitude planner about the horizontal rotation axis. It compares the angle still to turn to upright with
     what the current rotation gives by the predicted landing, then tucks (speed up, about 1.8×) or lays out (slow down).
     Near upright the hips are servoed on the predicted pelvis tilt so the legs point down. A forward or sideways velocity
     makes the legs lead ahead of the COM (`airLead`, inverted-pendulum lead v/ω0, ω0 = 3.3/s, clamped). The share of the
     lead depends on the predicted landing class: 0.7× for a medium landing, the full lead for a small or high one. A
     reduced lead on a predicted small landing cost phase 3 ledge-forward 2/10, on joint-limit violations. Measured on
     the 3 m/s walk-offs, 10 seeds:

     | walk-off at 3 m/s | 0.7× lead | 1× lead |
     |---|---|---|
     | from 1 m | 10/10 | 5-7/10 |
     | from 3 m | 3/10 | 10/10 |

   - **Anticipate:** inside `airBraceTime` (0.25 s) of the landing, a feet-first attitude braces: legs reach down with bent
     knees at `airLegTone` (1.3), arms forward and out, chin tucked. If a feet-first landing isn't feasible (predicted tilt
     past 55°), the stage fades out and the protective direction pose (arms reaching for the ground) does the bracing. A
     long drop (predicted landing speed at or above the small threshold) guards the head with the forearms.
2. **Landing.** It starts at the first foot contact (or at the end of airborne) and is classified on the COM's downward
   speed at the last flight step. The speed at the contact step was measured lower: the feet have already started
   braking.
   - **Small** (below `airSmallSpeed`, 3.7 m/s ≈ a 0.7 m drop): also requires upright (pelvis within 25°), sideways speed
     below 1.5 m/s and `airRecover`.
     - The legs absorb overdamped (`airLandTone` 1.5, damping 2.5 for 0.12 s), then rise over 0.6 s to a slight crouch.
     - Capture-point feedback on ankles and hips keeps the COM over the feet, and the ankles take the measured ground
       pitch, so the shanks stand vertical on a slope.
     - **Handover:** once the pelvis is at 0.9 of its standing height over the feet and the COM has stayed below 0.2 m/s
       for 0.3 s, the stage emits `airRecovered`. The host then calls `recoverFromAir(character)`, which stops the fall
       (0.1 s fade) and starts `bodyBalanceB` warm. The handover is the host's job because a behaviour may not start
       layers from inside `update()`.
     - **Abandon:** chest tilt past 55°, capture point 0.25 m out, a non-foot contact, or `airStandTime` (1.2 s) gives
       up the stand (`airStandAbandoned`), and the protective fall carries on.
   - **Medium:** a deep absorb. Knees and ankles yield only: their targets never extend past the measured flexion, because
     an extending target bounced the body back into the air. Hips and spine are held at `airHipTone` 1.5 against the
     jackknife over the hips. The upper body fades to the protective pose after `airAbsorbTime` (0.25 s), and the legs
     keep yielding until the first non-foot impact. The result is a controlled collapse into the fall's own impact, roll
     and rest.
   - **High** (at or above `airHighSpeed`, 5.5 m/s ≈ 1.5 m): crumple. Legs and trunk drop to `airCrumpleTone` (0.35,
     heavily damped), the trunk folds forward, the ankles plantarflex so the body sits back off its feet onto the
     buttocks, the chin tucks and the forearms come up by the head. The upper body hands back after 0.35 s, the legs at
     the first impact.

     Choosing 5.5 m/s: with 7 m/s, the 2 m flat drop (6.3 m/s) was treated as medium, and 5/10 failed (head impulse and
     time to rest). With 5.5 m/s it passes.

     Why the crumple legs hold until impact: when they handed back early, the protective collapse pose straightened the
     knees again and propped the body in a squat on the slope, failing time to rest (2 m slope: 1/10 that way).

Events: `airborne` {timeToLand, landingSpeed}, `airLanded` {speed, landing, part}, `airRecovered` {after},
`airStandAbandoned` {reason}.

`airRecover` is off by default. A host turns it on only where it will hand back to balance: the judge's protective mode
does, and the sandbox Drop control does. With it off, a small landing absorbs like a medium one and the fall goes on as it
did before this stage existed.

## Judge

`npm run freefall:report -- [--modes] [--family] [--variant] [--seeds] [--jobs 3] [--name] [--no-determinism]`.
Output goes to `reports/freefall-<name>/`.

**Scenarios.** The character stands on a 0.8 × 0.8 m kinematic platform (a prop). At t = 1 s the platform drops 20 m in
one step, which is the release. Families:

| family | what | variants |
|---|---|---|
| `drop` | flat ground | 0.3 / 0.6 / 1 / 1.5 / 2 / 3 / 5 m |
| `dropSlope` | 15° slope, facing downhill | same heights |
| `walkoff` | per-part launch velocity at the release, no walking controller ("a launch with equivalent velocity") | 1.4 and 3 m/s, from 1 and 3 m |
| `spin` | 2 m, thrown up at 2 m/s, launch velocity v + ω×(r−com) per part | pitch forward 4 rad/s, pitch back, roll right, yaw 6 rad/s |

That is 22 scenarios. Each runs 10 seeds in 4 modes (protective = today's bodyFall with the airborne stage; limp; rigid;
"today" = the balance's own give-up as in phase 3), for 880 runs.

**Checks.** The thresholds were set in `freefall/targets.ts` before the suite was first run and have not been changed:

| check | threshold |
|---|---|
| head impact speed | ≤ 3 m/s |
| head impulse | ≤ 8 N·s in any 0.1 s window (phase 3 values) |
| joint-limit violation | ≤ 5° |
| time to rest from the landing | ≤ 4 s |
| residual speed | ≤ 0.1 m/s over the last 1 s |
| feet first | plain drops ≤ 1 m (first part to touch the ground is a foot) |
| stands | drops ≤ 0.6 m (posture upright or crouched, COM > 0.7 m over the last 1 s, never below 0.55 m) |
| net assist force | ≤ 1 N |
| sanity | joint separation ≤ 0.03 m, part speed ≤ 30 m/s, no NaN, no penetration |
| determinism | seed 1 of every protective scenario rerun, hashes compared |

## Results

10 seeds, release at 1 s, 8 s runs. The base column is main at 688b6d9 with the same judge.

**19-part body (spine 2)**

| family | protective, base | protective, now | limp | rigid | today |
|---|---|---|---|---|---|
| drop | 53/70 | **68/70** | 10/70 | 10/70 | 19/70 |
| dropSlope | 60/70 | **70/70** | 12/70 | 10/70 | 24/70 |
| walkoff | 18/40 | **40/40** | 2/40 | 15/40 | 17/40 |
| spin | 31/40 | **38/40** | 3/40 | 15/40 | 22/40 |
| all | 162/220 | **216/220** | 27/220 | 50/220 | 82/220 |

- Limp, rigid and today are unchanged: all 660 run hashes match the base.
- Determinism: 22 reruns, 0 mismatches.
- Feet first: 70/70 drops and 40/40 walk-offs.
- Stands: all 20 drops ≤ 0.6 m stand, flat and slope (base: the 0.6 m slope drop failed 5/10).
- Net assist: 0.00 N everywhere.

**21-part body (`RAGDOM_SPINE=4`)**

The protective base is `P3_FALL='{"air":false}'` (stage off). On the 19-part body that setting is hash-identical to main
in all 220 protective runs, so it stands in for main's code on this body.

| family | protective, base | protective, now | limp | rigid | today |
|---|---|---|---|---|---|
| drop | 41/70 | **53/70** | 11/70 | 10/70 | 19/70 |
| dropSlope | 53/70 | **63/70** | 6/70 | 3/70 | 18/70 |
| walkoff | 26/40 | **40/40** | 4/40 | 17/40 | 14/40 |
| spin | 30/40 | **36/40** | 3/40 | 6/40 | 6/40 |
| all | 150/220 | **192/220** | 24/220 | 36/220 | 44/220 |

- Determinism: 22 reruns, 0 mismatches.
- No variant lost runs against its base.
- The airborne stage uses the same pose tables on this body (on the 21-part body the split spine's follower joints share
  the lumbar/thoracic targets) and has not been tuned for it.

Remaining 21-part failures (28):

- `drop h060`, 7/10 don't stand (base 0/10 stood). The stand drifts slowly backward and is given up on the capture point
  about 1 s after the landing. A shorter quiet time (0.1 s at 0.4 m/s) gave 10/10 here, but cost the 19-part 0.6 m slope
  (9/10) and the 21-part one (8/10), so it was not taken.
- `dropSlope h030`, 7/10 (same as base). The flight is too short for the airborne stage: the balancer is still running
  at the landing and gives up on `pelvisLow`. That is the balancer's own landing; balancer parameters are not to be
  changed.
- `drop h300` 2/10, `drop h500` 8/10, and `spin roll` 1/10: head impulse after the crumple. Base: h300 10/10 failed,
  h500 9/10.
- `spin pitch-back` 3/10: joint limit or head impulse. Base: 10/10 failed.

**Remaining protective failures, spine 2 (4/220):**

- `drop h060` seed 2: it stood, but the balancer it was handed to was still swaying at 4.15 s, so time to rest failed
  (limit 4 s). This run appeared after the lead fix for phase 3 ledge-forward.

- `drop h500` seed 10: head impulse 21.8 N·s. After the crumple the body rolled supine and the head struck the ground
  (head speed 1.2 m/s, within its limit).
- `spin pitch-back` seed 8: head impulse 9.4 N·s, with head speed 2.5 m/s within its limit. The landing goes onto the
  hands after a backward rotation the attitude planner could not undo in 0.9 s.
- `spin pitch-back` seed 10: joint-limit violation 5.7°.

The base failures fixed along the way:

- 2 m flat drop: the landing class.
- 0.6 m and 1 m slope drops: the rise speed, slope-compensated ankles, and the quiet time before the hand-back.
- 3 m/s walk-offs: the lead and the firm hips.
- Pitch-back and roll spins: the attitude planner.

## Phase 3 interaction

The airborne stage is on by default (`air: true`) inside every `bodyFall`, so phase 3's ledge, thrown, stairs and slope
families run through it.

- **Before the upright gate and the brush rule:** phase 3 protective went from 548 to 533 out of 640.
- **After them:** the ledge, slope, thrown, stairs and trip families give exactly main's 87/130 with no runs gained or
  lost. The full phase 3 comparison is in the final regression table.

## Sandbox

The toolbar has a **Drop** group with 1 m, 2 m and 5 m buttons. A press runs `LiveSession.drop(selected, h)`:

- the scene resets as with Reset, but the selected character is placed standing h m above its spawn point, at rest;
- its protective fall starts at once with `airRecover` on (without walking and with balance B);
- `manageFalls` calls `recoverFromAir` for the stand-back-up case, then restarts the arms layer the fall had stopped.

With falls set to 'old', Drop only lifts the character and lets go. Other characters are reset too: the control is a
reset with one character lifted.

Checked headless only, no dev server: `npm run build:sandbox`, and a scratch script that drives `LiveSession.drop()` and
renders side-view stick filmstrips to PNG.

| drop | landing | outcome |
|---|---|---|
| 1 m | medium, 4.4 m/s | crouch, controlled collapse, supine, at rest at 4.1 s |
| 2 m | high, 6.1 m/s | crumple, sits back, supine, at rest at 3.7 s |
| 5 m | high, 9.7 m/s | crumple, supine, at rest at 4.0 s |

- The 21-part body gave the same landing classes, with rest at 4.1, 3.7 and 4.2 s.
- A 0.5 m drop (not on the buttons; checked from the script) landed small, emitted `airRecovered` at 1.35 s and was back
  in bodyBalanceB, "Balanced", at pelvis height 0.98 m.
- The filmstrips show the flight with arms out and legs under the body, the feet-first contact, a deep crouch (1 m) or a
  fold onto the buttocks (2 m and 5 m), then lying supine.
- Not looked at in a browser: the button layout and the live rendering.
