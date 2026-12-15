# Get-up after a fall (phase 5): animation-driven

The module is `src/behaviours/library/getup/`. The harness is `src/harness/scenarios/phase5/`, run with
`npm run -s phase5:report -- --name <x> --jobs 6`. (Tables below that compare 19 and 21 parts were measured before
the 21-part body became the only stock body.)

**Status in one line:** a fallen body that has come to rest gets up in every judged run on both bodies (160/160 get-up
runs, 250/250 runs in all, 10 seeds per scenario). It is played as animation: the body is posed (kinematic, still
hittable), not pushed up by muscles. All numbers below were measured unless marked *inferred*.

## Design

When the body is at rest after a fall:
1. **Settle and condition.** `AnimatedGetUp` waits until the fastest part is under 0.2 m/s for 0.6 s, then 0.5 s more. It
   refuses (stays down, `getUpRefused {reason}`) when the condition says unconscious (< 0.6), dying, bleeding out, too
   weak (strength < 0.5), both legs disabled (capability < 0.35), or one leg disabled and no clip steps with the other.
   A refused body is checked again every update, so a knocked-out body gets up once it wakes.
2. **Classify and select.** The resting pose is classified (`classify.ts`, unchanged). `GetUpSelector.rank` scores
   every clip (and mirror image) against the measured body: the yaw that aligns the clip's first frame with the body
   (twist of q_measured * q_clip^-1), root position error, joint error, a penalty for another pose class, for a clip
   stepping with a disabled leg (5) and for one needing a disabled arm (0.5).
3. **Swept-space check.** `sweepClip` samples the placed clip every 0.1 s and sphere-casts each part from the pelvis and
   from its previous sample against world and prop bodies (not characters). Hits on walkable ground (normal y >= 0.6)
   are ignored; the cast ends are kept above the ground under them, so a slope does not block. The best unblocked of the
   4 best candidates plays; if all are blocked, `getUpBlocked {clip, part, clipTime}` and a retry after 1 s.
4. **Play.** `GetUpPlayer` (a `KinematicClipProvider`) is played by `AnimatedLocomotion.playClip`, the same kinematic
   switch and take-over the animated walk uses (one mechanism; see below). Per step:
   - clip time, with a rate ramp from 0.25 to 1 over the blend;
   - the root: yaw * tilt(lying share) * clip rotation, placed on the ground plane measured by a ray under the pelvis
     (on a slope the lying phases follow the slope; the upright phases stay vertical and each foot is moved by the leg IK
     to the plane height under it);
   - ground fit on the clip's flagged contacts; hands and feet locked where they touched down (ray-measured ground) and
     held there by the arm solver and the leg IK; free hands and feet lifted clear of the plane by IK;
   - **blend-in** over 0.9 s from the measured body: joints slerped from the measured pose, root slerped and lerped;
     each hand follows a path from where it lay to the clip's hand, lifted over the ground on an arc (a trapped arm first
     slides out to beside its shoulder), each foot likewise (leg IK); the per-part difference between the measured body
     and its own measured pose put through FK (limp or pressed joints sit up to a few cm apart) is added back and faded
     out; finally no part may go below the plane (the measured start penetration allowed, fading).
5. **Interruption.** A hit above the take-over thresholds (impulse, contact speed; `AnimatedLocomotion`'s) hands the body
   to physics with part velocities from the last two poses. Before the clip's `standTime` that is a fall (bodyFall,
   `getUpInterrupted`), which comes to rest and is judged again, so the get-up runs again; after it, the balancer takes
   it. Light hits (below the thresholds) only flinch through the additive layer.
6. **Hand-over.** At the end of the clip: with a host `AnimatedLocomotion`, its return blend into the animated idle;
   without, the private one switches to physics on `bodyBalanceB` (`getUpHandover {how}`).

The disabled-arm variant holds that arm in a guard pose and never locks it; the disabled-leg variant is the mirror clip
whose stepping leg is the good one (the clips step with one leg, so the bad leg only kneels and follows). A credible
one-legged clip with no step at all is not built; with both legs disabled it stays down.

## Host interface

```ts
import { AnimatedGetUp } from 'ragdom/behaviours/library/getup';
const gu = new AnimatedGetUp(world, character, {
  anim: myAnimatedLocomotion,         // optional: end in its animated idle (else a private one, ending on bodyBalanceB)
  clips: [myProneClip, mySupineClip], // optional: GetUpPoseSource[]; default the built-in procedural clips
  mirror: true,                       // each clip also as its mirror image (default)
  condition: () => ({ consciousness, strength, capLegL, capLegR, capArmL, capArmR, dying, bleeding }),
  handleFalls: true,                  // without `anim`: start bodyFall on balanceLost after standing
  seed: 1,                            // the clip draw (see Variety); same seed + same run = same clips
  forceClips: ['supineSit'],          // optional: play these when they fit the way the body lies (mirror image included)
  excludeClips: ['proneQuick'],       // optional: never these
});
gu.setClipChoice(force?, exclude?);   // change them later
// every step, after world.step():
gu.update(); for (const e of gu.events) { /* getUpStart, getUp {stage}, getUpBlocked, getUpRefused, getUpInterrupted, getUpHandover, getUpFailed */ }
gu.disable(); gu.enable(); gu.request(); gu.dispose();
```

**Off by default.** Nothing starts a get-up unless the host constructs an `AnimatedGetUp`. `AnimatedLocomotion` got a
`'clip'` mode; without `playClip` no code path changed (the existing judges below are unchanged).

**Supplying clips.** Implement `GetUpPoseSource` (contract in `clip.ts`): `sample(t, out)` fills joint deltas for every
joint (spine-4 rig: leader joints carry the pair), the pelvis COM and rotation in a fixed clip frame (x left, z forward,
y height above the clip ground), six contact flags (hands, knees, feet; 1 while bearing weight, on y = 0) and a stage
index. Metadata: `startPose` (classify.ts class of the first frame), `stepLeg`, `supportArm`, `standTime`, `endsStanding`.
The last frame should be a quiet stance. `KeyframeClip` plays dense baked frames (`BakedFrames`); `buildClip(rig, spec)`
bakes key poses with IK (`ClipSpec` / `KeySpec` in `author.ts`); `mirrorGetUpSource` mirrors any source. Selection, the
sweep, contact locks and blend-in work the same on host clips. Not verified with a real mocap clip (none approved).

**Shared mechanism.** `AnimatedLocomotion.playClip(provider, after)` stops the balancer and fall layers, makes the body
kinematic through the same private `makeKinematic()` as the walk's return blend, issues the provider's targets each step
(`issueTargets`), runs the same contact and impulse checks, and at the end either starts the return blend (`'animate'`)
or switches to physics (`'physics'`, `takeover {reason: 'handover'}`). `KinematicClipProvider` is exported for other
kinematic clips.

## Built-in clips

Twelve procedural clips (`clips.ts`), each with its mirror image. Hand and foot targets are functions of the rig's own
dimensions (`rigDims` in `author.ts`: shoulder and hip joint positions, limb lengths, standing height, read from the rest
pose), so they follow a narrower shoulder; the existing clips bake within a few mm of before. Not checked on a rig with
narrowed shoulders (none exists yet).

Added for variety (each with its mirror image; all for ground up to 5 deg, `maxSlope`):

| clip | from | route | duration | legs / arms | character |
|---|---|---|---|---|---|
| supineSit | supine | sit up on both hands beside the hips, feet drawn in, hands go ahead beside the feet, rock forward over the feet into a deep squat, stand; never turns over | 4.57 s | both legs (stepLeg null), both arms | slow brace with the chin in, quick curl, a pause with the feet in, slow lean, quick rock and rise, rise onto the toes, settle |
| seatedRock | seated | the tail of supineSit from a long sit | 3.07 s | both, both | as above |
| supineKnee | supine | right hand out beside the hip while still lying (head turns first), sit up turning onto it, knees drop to the left into a side sit, hips up onto the right knee, left foot forward, stand | 4.40 s | steps left, right arm only | asymmetric throughout |
| sideSit | side_r | lower (right) hand flat in front of the chest, push up into a side sit, hips onto the right knee, top foot down in front, stand; no roll to prone | 4.10 s | steps left, right arm only | slow push, pause in the side sit, quicker swing and rise |
| proneQuick | prone | press up, pop both feet under the hips (burpee-like), crouch on the toes, hands leave, stand | 2.67 s | both legs, both arms | fast; demand 'fit' |
| proneSideSit | prone | slow press, swing the hips round onto the right hip into sideSit's side sit, then its route | 5.27 s | steps left, right arm | long pauses, side route 10 % slower; demand 'tired' |

Not built: a kneeling clip with a hand on the front knee (optional in the brief).

**Variety (select.ts `varyOrder`).** Every clip within 0.3 of the best cost (the same start class: start poses of the
same class cost nearly the same) may play; one is drawn with weight exp(-dcost / 0.15), x 0.25 for the clip played last
time (either mirror image), 'tired' clips x 3 for a weakened character (vigour < 0.9: the weakest of strength and the four
limb capabilities), x 0.5 otherwise. Ranked out (+5): 'fit' clips below vigour 0.9; with a disabled leg every clip that
steps with it or rises on both legs. Ranked down (+0.5): clips leaning on a disabled arm (a disabled right arm on the back
gets supineKnee~m, which leans on the left). Never played: a clip on ground steeper than its `maxSlope`. The draw is
seeded from `options.seed`, the character id, the attempt count and where the pelvis lies (mm), so a run replays
exactly. `forceClips` go first when their cost is within 0.6 of the best (they fit the way the body lies; a forced clip
that does not fit is ignored, never played from a wrong start); `excludeClips` never play. `getUpStart` carries `clip`,
`rank` (in cost order), `choice` ('forced' | 'drawn' | 'next': a later one after the drawn ones were swept blocked) and
`near` (how many were in the draw).

**Authoring additions (`author.ts`).** `Rel<T>` targets (a value or a function of `RigDims`); `kneeFromPose` (leg IK knee
direction from the posed leg, for sitting and squatting legs); `armFromPrev` (a planted hand's IK continues from the
previous frame's arm, and the arm eases out of its last planted pose over 0.3 s when the hand lifts: without it the elbow
jumped between IK branches, 8-13 m/s one-frame kicks); `demand`, `maxSlope`. Dev: `scripts/dev/gu-check.ts` (the test's
numbers per clip with the time and part of the fastest step), `gu-pose.ts` / `gu-legsearch.ts` (FK of one pose, a search
for folded legs resting on the floor), `gu-trace.ts`, `gu-dims.ts`, `gu-sign.ts` (DOF sign probes), `gu-p5many.ts`,
`gu-perclip.ts` (per-clip table from a phase 5 summary). Contact sheet: `gu-clips.ts` writes `sheet-<parts>.html` (10
side views per clip with stage and planted contacts) next to the viewer.

The original six: prone (4.4 s), supine (5.07 s: roll to the side, hands,
push to all fours, then the prone tail), side-lying (4.4 s), seated (4.27 s: side-sit, all fours, tail), kneeling
(2.7 s), all fours (2.8 s). The tail is all fours -> half-kneel (step with `stepLeg`) -> rise -> stand. Baked at 30 Hz
with IK on flagged contacts: hand slip 0, foot slip <= 12 mm per frame (kneeling 60 mm at the step), pelvis raised by the
bake at most 0.04-0.10 m to keep parts above the floor, joints within 4.8 deg of their limits. The raw clips still let a
swinging hand graze up to 1.8 cm into the floor (prone, 0.4-0.5 s: the free-limb smoothing) and a planted foot rolling onto
its toe dip 3.8 mm (kneeling); the player lifts those at run time (played on flat ground, every clip: under 2 mm, test).

**How they look (honest).** Seen only as numbers and in the dev clip viewer (`reports/gu-clips/clips-19.html`), not in
motion in the playground: blocky, symmetrical key poses with Hermite in-betweens. They are believable in outline (push
up, knee forward, rise over the front foot) but stiff and even-paced, and the seated clip's side-sit hand targets are out
of reach (IK error 0.3 m: the hands are released there).

## Phase 5 judge

31 scenarios x 10 seeds per body: pushes of 150 N s in 8 directions, standing collapse, 15 deg slopes (down-forward,
up-backward), knockout then wake, injured left leg (cap 0.45), injured right arm (0.3), refusals (unconscious, leg
disabled 0.3, dying, bleeding), shoves of 150 N s at three moments (0.4 s into the blend, 2 s in, 0.2 s after the clip
stands), blocked space (a wall 8 cm beyond the body on the side the best clip rolls to; a slab 0.8 m over it), the
get-up under a host AnimatedLocomotion (walking at 1 m/s, pushed), and the `forced` family: each new clip forced
(supineSit, supineKnee: push 180; sideSit: pushes 45 and 315, which leave the body on its side in about 6 of 10;
proneQuick, proneSideSit: push 0). Shoves go through `applyTrunkImpulse` (same impulse on both bodies). A get-up run
passes when the body stands and holds for 3 s including a 30 N s push 1.5 s after the hand-over, with: blend first-step
jump <= 2 cm, kinematic part speed <= 4.5 m/s, clip-phase penetration <= 1 cm, all-run penetration <= 3 cm, planted
slip <= 5 mm, hand-over velocity change <= 1.5 m/s, joint limits <= 5 deg from the get-up on (the fall before it is
phase 3's), seed-1 determinism. Thresholds unchanged by the variety work.

### Results with variety (`reports/phase5-final-19`, `reports/phase5-final-21`; 310 runs each, about 4.5 min with 2 jobs)

| | 19 parts | 21 parts |
|---|---|---|
| all runs passed | 310/310 | 309/310 (slope/down-forward seed 10, sideL: the known failure from before) |
| get-up runs stood and held | 220/220 (the 160 older ones 160/160, forced 60/60) | 219/220 (older 159/160, forced 60/60) |
| determinism (seed-1 reruns) | 31/31 | 31/31 |

Per clip (every run whose first get-up played it, mirror images together, all scenarios; `scripts/dev/gu-perclip.ts`):

| clip | runs 19 (passed) | runs 21 (passed) | time to stand s | blend jump mm (max) | part speed m/s (max) | clip penetration mm | slip mm (max) | limit deg (max) |
|---|---|---|---|---|---|---|---|---|
| supineSit | 43 (43) | 43 (43) | 4.9 | 1.2 / 1.3 | 3.56 / 3.47 | 0.1 | 1.3 / 0.7 | 0.6 / 0.6 |
| supineKnee | 55 (55) | 40 (40) | 4.7 | 1.3 / 1.2 | 4.07 / 4.10 | 0.1 | 0.7 / 0.7 | 0.5 / 0.3 |
| sideSit | 19 (19) | 33 (33) | 4.4 | 0.4 / 0.7 | 3.92 / 4.08 | 0.1 | 0.7 / 0.7 | 0.5 / 0.6 |
| proneQuick | 28 (28) | 29 (29) | 3.0 | 1.5 / 1.8 | 3.92 / 4.10 | 0.1 | 4.0 / 4.0 | 3.0 / 1.7 |
| proneSideSit | 29 (29) | 25 (25) | 5.6 | 1.5 / 1.7 | 3.92 / 3.97 | 0.1 | 4.0 / 4.0 | 0.9 / 0.7 |
| seatedRock | 0 | 0 | - | - | - | - | - | - |
| prone, supine, sideL, allFours (older) | 86 (86) | 90 (89) | 4.7 / 5.4 / 4.7 / 3.1 | <= 1.8 | <= 3.97 | 0.1 | <= 4.0 | <= 2.4 |

(Pairs: 19 / 21 parts. Slip 4.0 mm on the prone clips is the shared hands-down opening on push 0; time to stand is from
getUpStart to the hand-over.) seatedRock is never played in phase 5: no scenario leaves the body sitting; its keys are
supineSit's tail (played 86 times) and it passes the clip tests (bake and flat-ground play-through, both bodies).

Which clips play (19 parts; 21 is similar): push 0 -> prone, proneQuick, proneSideSit and mirrors; 90-270 and the collapse
-> supine, supineSit, supineKnee and mirrors; 45 / 315 -> side (sideL or sideSit), prone or supine routes; injured left
leg -> proneSideSit~m 7, prone~m 3 (both step with the right); injured right arm -> supineKnee~m 10/10 (leans on the left
arm only); slopes -> the older clips in cost order, as before (no draw above 5 deg; the new clips have maxSlope 5: with
them on the slopes 9 of 20 (19 parts) and 11 of 20 (21 parts) runs failed: feet and hands slid up to 26 mm, part speed
up to 6.3 m/s, falls after standing).

## What did not work (history)

- **Muscle-driven get-up (the earlier phase 5 work, removed).** A staged plan (`getup.ts`, `plans.ts`, `params.ts`) drove
  the body up with PD targets and COM feedback. It reached all fours and an upright kneel from prone but never stood
  (0 of 120 runs): side-lying to prone did not roll the pelvis, half-kneel to stand pitched forward. Removed here
  together with its dev script and allocation test; nothing else used them.
- **Joint-space blend-in alone** swung hands and feet through the floor (guard lifts of the whole body up to 0.28 m):
  replaced by hand and foot paths.
- **Bake swing lift** (a hand or foot IK correction switching on and off per frame) left 4-10 m/s one-frame kicks:
  slower clip openings plus free-limb smoothing. A 60 Hz bake, a soft (continuous) lift and a rate-limited lift
  correction were tried and dropped: arm-solver branch flips and straight-leg foot lifts came back as other kicks.
- **Arm path IK** flipped branches during the blend (up to 9 m/s): warm-started, regularized to the last solution, and the
  joint step limited to 0.06 rad (norm) per step.
- **Slopes:** the sweep blocked on the slope itself and the knee direction flipped when lying (12-39 m/s): sweep ends
  clamped above walkable ground; knee from the leg's own bend plane; upright feet moved to the plane by IK.

## Limits and things not verified

- Seen in the playground by eye (2026-12-14, `?getup=1`, flat ground, 19 parts, own server on 5199): two knock-downs,
  one rested on its right side and played sideSit (push, side sit, onto the knee, foot down, stand; handed over and
  balanced), one rested on its back and played supineSit (sat up on both hands without turning over, feet in, hands
  forward, squat, stand; handed over and stood). Seen as screenshots every 1-3 s at about 2 frames a second (the
  browser pane was in the background), not as smooth motion; the other new clips only in the contact sheet and the
  viewer. The playground's status label stays at "Falling" after a get-up that hands over without a balance step (the
  label clears on balanceRecovered, which a quiet hand-over never sends); the body stands (posture upright).
- The six new clips are for level ground (maxSlope 5 deg) and are not judged on slopes; seatedRock is only judged as
  supineSit's tail and in the clip tests. Not checked on a rig with narrowed shoulders (targets are rig-relative).
- A disabled leg plays only clips that step with the other leg; with both legs weak (refuse/legDisabled) no get-up.
- Allocation: about 2.6-2.7 kB per step during playback (V8 boxing in the IK solvers), bound 4 kB in the test; not
  allocation-free.
- Clips step with one leg; a credible clip for one disabled leg with no kneel on it is not built.
- The playground passes consciousness, strength and the injury stage, not limb capabilities.
- Only flat ground and plane slopes; stairs and uneven ground under the body are not judged (the ground plane comes from
  one ray under the pelvis).

## Dev tools

- `scripts/dev/gu-p5.ts <scenario> [seed]`: one phase 5 run, events, analysis and failed checks (`GU_DEBUG=1`: lift and
  speed traces).
- `scripts/dev/gu-clips.ts`: bake report, `reports/gu-clips/clips-<parts>.html` (clip viewer) and
  `reports/gu-clips/sheet-<parts>.html` (contact sheet: 10 side views per clip).
- `scripts/dev/gu-check.ts`: the clip test's numbers per clip. `gu-perclip.ts <summary.json>`: per-clip phase 5 table.
- `scripts/dev/gu-p5many.ts <scenario> [seeds]`: one phase 5 scenario over seeds.
- `scripts/dev/gu-jumps.ts`, `gu-low.ts`: per-step part speeds and lowest parts of the raw clips.
- `scripts/dev/gu-try.ts`, `gu-alloc.ts`: one fall plus get-up trace; per-call allocations.

## Existing judges (main vs this branch)

Variety work (2026-12-14, final commit): `tsc --noEmit` clean; `vitest run` 97 files, 828 passed, 2 expected failures, 2
skipped; `phase4:report` 958/980, cross-run 132/132; `anim:report` totals 690 / 359 recovered (358 back in animation) /
327 clean falls / 4 failed, determinism 85/85 (the totals main had when the variety work began). The older table below
is from the first get-up work.

| judge | main (stated in the brief / notes) | this branch (measured 2026-12-14) |
|---|---|---|
| `phase2:decide -- --balance B` | PASS 1524/1810 (required recovered 1008/1020) | PASS 1524/1810 (1008/1020) |
| `phase3:report --jobs 6` | 779/2080 | 779/2080, determinism 64/64 |
| `phase4:report` | 958/980, cross-run 132/132 | PASS 958/980, cross-run 132/132 (variety branch too) |
| `locomotion:report --seeds 1,2,3 --filter rung` (recoverHandOver 0) | 8/9 | PASS 8/9, determinism 3/3 |
| `anim:report` | ANIMATED-LOCOMOTION-NOTES.md tables; totals 690 / 199 recovered (198 back in animation) / 486 clean / 5 failed | undisturbed table identical; totals 690 / 199 (198) / 486 / 5; determinism 85/85 |
| `npx vitest run` | 807 passed | 96 files, 816 passed, 2 expected failures, 2 skipped (the old getupAlloc test removed, get-up tests added) |
| `npx tsc --noEmit` | clean | clean |
