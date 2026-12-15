# Animated locomotion: notes

Off by default. Unless a host constructs an `AnimatedLocomotion` and calls `enable()`, nothing in the simulation changes
(a test checks that a constructed but never enabled instance leaves the run bit-identical).

Code: `src/behaviours/library/locomotion/animated/` (`animatedLocomotion.ts`, `animPose.ts`, `animatedGait.ts`,
`params.ts`), backend addition `setKinematicContacts` (`src/backend/types.ts`, `src/backend/jolt/backend.ts`), harness
`src/harness/scenarios/animated/index.ts`, `scripts/anim-report.ts` (`npm run -s anim:report`), tests
`tests/integration/world/animatedLocomotion.real.test.ts`, playground `sandbox/src/liveWorld.ts`.

## Host interface

```ts
const anim = new AnimatedLocomotion(world, character, { source?, params?, handleFalls?, autoReturn?, balanceParams? });
anim.enable();                       // blends from the standing body into the animation (stops a running bodyBalanceB)
loop:
  anim.setVelocity(vx, vz); anim.setFacing(h)   // or anim.setCommand(speed, turnRate)
  world.step();
  anim.update();                     // after every step
  for (const e of anim.events) ...   // takeover / flinch / blendStart / animated / fallen / balanceRecovered
anim.takeOver('host');               // physical now
anim.resumeAnimation();              // back to animation after a get-up (a fallen character stays physical until this)
anim.dispose();                      // bodies dynamic, applyImpulse restored
injuryDirector.setLocomotion(anim);  // strength caps the speed; below stopStrength the body goes physical
```

A host supplies its own animation by passing any `GaitPoseSource` as `source` (joint rotations per step, root
velocity, yaw rate, foot contact flags; optional `pelvisPosition`). The built-in placeholder is `createAnimatedGait(rig)`
(the procedural gait plus stand / start / stop / turn in place through the same interface). Parts and joints are looked
up by name (the stock 21-part rig is tested; tables below that name 19 parts were measured before it became the only
stock body). The `GaitSample` contract (frames, units,
pose convention, contact and planting) is documented field by field in `gaitSource.ts`.

A host that animates its own skeleton passes `createExternalPoseSource(rig, { clock: world })` as `source` and pushes
its bones' world rotations and the hips position once per rendered frame; contacts between two animated characters
are governed by `shadowContacts` (default `'pair'`) and `AnimatedLocomotion.ignoreContacts`. Both are described, with
measurements, in [EXTERNAL-POSE-NOTES.md](EXTERNAL-POSE-NOTES.md).

## Design

- **Animated mode.** Every part is KINEMATIC and moved with `moveKinematic` to the pose solver's targets. The parts stay
  in the world: rays and shots hit them, dynamic bodies are pushed by them, and with `setKinematicContacts` (Jolt
  `SetCollideKinematicVsNonDynamic`) their contacts with static ground and walls are reported (never solved).
- **Pose solver (`animPose.ts`).** Root integration from the source's velocity and yaw rate; clip forward kinematics;
  per foot a plant decision (clip contact flag AND the clip's lowest sole corner near the ground; a foot released while
  the flag is set cannot re-plant before the next touchdown), yaw lock and contact-edge lock (heel / centre / toe) so a
  planted foot does not slide; ground from rays at the sole centre, heel and toe (a step edge gives a flat foot on the
  higher tread), a lookahead ray for a swinging foot (risers), slope tilt to the ground normal; pelvis height follows a
  critically damped ground reference plus a capped reach drop; leg IK; a correction loop re-anchors the lowest corner
  when ankle limits clamp the foot. Flags: groundLost (a touchdown more than stepDownMax below the last stance ground),
  slopeTooSteep.
- **Take-over triggers.** Impulse on a part at or above its threshold (`takeoverImpulse` x region scale, or
  `partImpulse[name]`); an estimated hit by a dynamic body (Jolt reports no impulses: m_other x closing speed) above
  `contactImpulse`; a part predicted to be more than `wallDepth` inside a static or kinematic body after the next step
  (feet: only against surfaces steeper than `groundCos`, twice as deep); ledge; slope; a fall or limp layer started by
  someone else; condition strength below `stopStrength`; host.
- **Switch.** All parts dynamic in the same step. Velocities = the kinematic velocity of the last step (the last two
  animation poses), linear capped relative to the pelvis at `maxRelSpeed`, angular at `maxAngSpeed`; then the triggering
  impulse; bodyBalanceB started warm (`warmStart: true`, fadeIn 0, the host's saved params); the anim layer fades out
  over `handoverFade`. Reactions, falls and injuries run as on any character.
- **Return.** Quiet standing (horizontal COM speed under `returnSpeed`, both feet down, no balance step in flight,
  posture upright) for `returnQuiet` s after `balanceRecovered` (or `returnQuietNoEvent` s without the event), and at
  least `minPhysical` s physical: kinematic again, pose-space blend from the measured pose to the
  source over `returnBlend` s with feet planted where they are, then animated. A fall (balanceLost, or a fall layer) gives
  mode `fallen`, which stays physical until `resumeAnimation()`.
- **Light hits: additive flinch** (chosen over partial upper-body take-over). Below the threshold the impulse adds a
  rise-decay bend to the trunk, neck / head or the hit arm (`flinchGain` rad per N·s, capped). Reason: a partial
  take-over means a kinematic lower body joined to a dynamic upper body. The joint forces between them go to an
  infinite mass, so the upper body is driven by its muscles against an immovable base. That is stiff and pops at the
  boundary when it is handed back, and the balance cannot use the hit's momentum because the legs ignore it. The
  additive flinch keeps the animation exact and costs nothing; anything big enough to matter for balance is above the
  threshold and goes fully physical.

## Numbers (measured, `npm run -s anim:report`, 19-part rig; reports/anim-final)

All numbers below were measured on the code as it was when this note was written. Undisturbed: 3 seeds per scenario. Take-overs: 10 seeds per cell (seed
shifts the disturbance by 0 to 0.7 s, so it lands at a different gait phase, and scales the speed by up to ±3 %).
Determinism: 85/85 scenarios reproduce their seed-1 hash.

### Undisturbed (animated, no take-over in any run)

| scenario | slip mean / p95 / max (m/s) | foot pen max (mm) | speed (cmd) | turn err |
|---|---|---|---|---|
| walk 0.5 | 0.000 / 0.000 / 0.000 | 0.6 | 0.500 (0.5) | |
| walk 1.0 | 0.001 / 0.001 / 0.052 | 0 | 0.998 (1.0) | |
| walk 1.4 | 0.000 / 0.002 / 0.041 | 0 | 1.398 (1.4) | |
| walk 2.0 | 0.103 / 1.11 / 2.03 | 5.6 | 1.994 (2.0) | |
| walk 3.0 | 0.128 / 0.76 / 1.31 | 0.8 | 2.987 (3.0) | |
| turn 1.0 m/s, 0.8 rad/s | 0.075 / 0.73 / 1.34 | 0 | 0.998 | 0.000 |
| turn 2.0 m/s, 0.8 rad/s | 0.159 / 0.67 / 3.56 | 2.1 | 1.995 | 0.000 |
| turn in place 1.2 rad/s | 0.007 / 0.000 / 0.55 | 0.8 | | 0.000 |
| start / stop 1.4 | 0.004 / 0.002 / 1.25 | 5.7 | | |
| idle | 0 | 0 | | |
| slope +5 / -5 deg, 1.0 | 0.057 / 0.031 mean | 0 / 2.8 | 0.998 | |
| slope +10 / -10 deg, 1.0 | 0.110 / 0.063 mean | 9.4 / 1.8 | 0.998 | |
| stairs up / down (0.12 x 0.32 m), 0.8 | 0.018 / 0.051 mean | 6.1 / 5.5 | | |

Slip is the speed of the lowest sole corner of a foot the sensors report as supporting; the slip max values are single
frames at touchdown and lift-off. Speed error is under 0.005 m/s everywhere (turn in place: 0.04 m/s of drift). Joint
limit violation 0.00 deg in every undisturbed run. Part penetration max is 6-9 mm except stairs-up: 8.1 cm, a single
frame of a toe catching a nosing (see limitations). The 21-part rig gives the same table to within 0.001
(reports/anim-final4).

### Take-overs (recovered / clean fall / failed, of 10; failed = part > 5 cm into anything, NaN or > 10 deg past a limit)

| trigger | 1.0 m/s | 2.0 m/s | 3.0 m/s |
|---|---|---|---|
| host request, no impulse | 10 / 0 / 0 | 2 / 8 / 0 | 0 / 10 / 0 |
| push 30 fwd / left / back / right | 10/0/0, 10/0/0, 10/0/0, 8/2/0 | 0/10/0, 2/8/0, 10/0/0, 2/8/0 | all 0/10/0 |
| push 60 fwd / left / back / right | 8/2/0, 8/2/0, 10/0/0, 10/0/0 | 0/10/0, 0/10/0, 10/0/0, 0/10/0 | all 0/10/0 |
| push 100 fwd / left / back / right | 0/10/0, 0/10/0, 10/0/0, 0/10/0 | 0/10/0, 0/10/0, 10/0/0, 0/10/0 | 0/10/0, 0/10/0, 1/9/0, 0/10/0 |
| push 150 fwd / left / back / right | 0/10/0, 0/10/0, 10/0/0, 0/10/0 | 0/10/0, 0/10/0, 10/0/0, 0/10/0 | 0/10/0, 0/10/0, 9/1/0, 0/10/0 |
| shot 25 N·s head | 0 / 10 / 0 | 0 / 10 / 0 | 0 / 10 / 0 |
| shot chest | 10 / 0 / 0 | 10 / 0 / 0 | 0 / 10 / 0 |
| shot thigh | 10 / 0 / 0 | 0 / 10 / 0 | 0 / 10 / 0 |
| shot shin | 0 / 10 / 0 | 0 / 10 / 0 | 0 / 10 / 0 |
| walking into a wall | 9 / 1 / 0 | 0 / 6 / 4 | 0 / 10 / 0 |
| walking off a 0.6 m ledge | 0 / 10 / 0 | 0 / 9 / 1 | 0 / 10 / 0 |

Totals: 690 runs, 690 take-overs, 199 recovered (198 of them back in animation), 486 clean falls, 5 failed. Head and
shin shots fall because the injury director starts its fall layer (fall reason "fall"), not the balance. Pushes are on
the pelvis, in the walker's frame. 21-part rig, 1.0 m/s subset: 126 / 104 / 0 of 230, the same pattern.

Continuity at the switch: no part moves (0.0000 m in every run), and the switch itself changes the COM velocity by
0.000 m/s beyond J/M (wall 2.0: 0.005). The velocity caps never bit, except wall 2.0 (0.32 m/s on one run). Over the
first physical step the horizontal COM velocity changes by 0.01-0.16 m/s at 1 m/s and up to 0.36 m/s at 3 m/s. This is
the ground contact response of a body that was moving kinematically (a wall: the wall stopping the body).

Return to animation (re-measured after a harness fix, reports/anim-ret, 181 returns): the largest per-step change in
pelvis velocity during the blend and the 0.5 s after it is median 0.16, p95 0.38, max 0.55 m/s. Ordinary animated
walking gives 0.03 (p95 per run), so the blend is visible as a small pop. Pelvis height change over the same window:
median 3.4 cm, max 9.2 cm (it includes the walking start). Take-over to animated: median 2.25 s.

Step time (world.timings.total): animated 0.078 ms/step, physical 0.58 ms/step (mean over all runs).

## What failed / limitations

- **The hand-over above about 1.5 m/s mostly ends in a fall, even with no impulse** (host 2.0: 8/10 fall, 3.0: 10/10;
  seeds 1-10 of host-2.0 / host-3.0). bodyBalanceB is a standing balancer. It is started warm on a body whose capture
  point is 0.5-1 m ahead and whose stance foot is often heel-up. Its footRoll / edge give-up fires within 0.05-0.3 s.
  Back pushes (which slow the body) are the exception. Fixing this needs a running-stop capability in the balancer
  (see "changes needed" below) or handing over to the walking CharacterController at speed. Neither was done.
- **Slip at 2-3 m/s** (mean 0.10-0.16 m/s, single frames up to 2-3.6 m/s). It comes from the procedural placeholder:
  in the walk-run blend its contact flags stay on while the clip drags the toe, and stance is longer than the leg can
  reach, so the solver must release the foot early. With a clip whose contact flags match its feet this goes away.
  At 0.5-1.4 m/s slip is 0.
- **Wall at 2 m/s**: 4/10 failed because a swinging hand is 5-8 cm inside the wall in the take-over step
  (wall-2.0 seeds 1, 2, 4, 5). The kinematic hand moves about 7 cm per step and Jolt reports contacts only about
  2 cm ahead, so the predictive check cannot see it coming. Physics pushes it out in the next step.
- **Stairs up**: one frame per run of a toe 8 cm inside a nosing (part penetration 0.081 m, seeds 1-3). The foot's own
  corner metric shows 6 mm; the deep contact is the toe edge against the riser for one step during swing.
- **Ledge 2.0 seed 7**: 11.5 deg past a joint limit during the fall (counted as failed).
- **Return pop**: a per-step pelvis velocity change of 0.16-0.55 m/s at the start of the blend (physical to
  kinematic).
- **Allocation**: update() allocates about 0.7-1.1 kB per step. That is about 0.3 kB in the procedural gait
  placeholder's sample (existing code), 20-40 B per ground ray inside the Jolt backend raycast (about 12 rays per
  step), and the rest V8 boxing in the pose solver. It is not allocation-free. A test bounds it at 2 kB.
- **Light hits**: flinch only (no partial take-over); the threshold is 20 N·s on the trunk (x0.4 head, x0.6 arms,
  x0.7 legs).
- **Pushes with a sustained force** (playground Shift-hold) do not reach a kinematic body (backend forces ignore
  non-dynamic bodies). Only impulses and contacts trigger a take-over.
- Tried and dropped: issuing take-over velocities from (next target - current pose) / dt. It was zero for switches
  detected after the step (walls) and gave a 1-3 m/s COM jump. It was replaced by the kinematic velocity of the last
  step.

## Changes needed in files I may not edit

- `balance2/controller.ts` / `params.ts`: a moving-start mode for `warmStart` (no footRoll / edge give-up for the
  first ~0.3 s while the stance foot is heel-up from the gait, and recovery steps planned for a capture point 0.5-1.5 m
  ahead with a step length up to 1.1 m) would turn most 2-3 m/s take-overs from clean falls into recoveries.
  Nothing else was needed: everything else uses setParams-style params (`warmStart`, fadeIn 0) and existing events.
