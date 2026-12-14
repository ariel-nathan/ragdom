# Get-up after a fall (phase 5): animation-driven

The module is `src/behaviours/library/getup/`. The harness is `src/harness/scenarios/phase5/`, run with
`npm run -s phase5:report -- --name <x> --jobs 6` (`SINEW_SPINE=4` for the 21-part body).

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
import { AnimatedGetUp } from 'sinew/behaviours/library/getup';
const gu = new AnimatedGetUp(world, character, {
  anim: myAnimatedLocomotion,         // optional: end in its animated idle (else a private one, ending on bodyBalanceB)
  clips: [myProneClip, mySupineClip], // optional: GetUpPoseSource[]; default the built-in procedural clips
  mirror: true,                       // each clip also as its mirror image (default)
  condition: () => ({ consciousness, strength, capLegL, capLegR, capArmL, capArmR, dying, bleeding }),
  handleFalls: true,                  // without `anim`: start bodyFall on balanceLost after standing
});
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

Six procedural clips (`clips.ts`), each with its mirror image: prone (4.4 s), supine (5.07 s: roll to the side, hands,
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

25 scenarios x 10 seeds per body: pushes of 150 N s in 8 directions, standing collapse, 15 deg slopes (down-forward,
up-backward), knockout then wake, injured left leg (cap 0.45), injured right arm (0.3), refusals (unconscious, leg
disabled 0.3, dying, bleeding), shoves of 150 N s at three moments (0.4 s into the blend, 2 s in, 0.2 s after the clip
stands), blocked space (a wall 8 cm beyond the body on the side the best clip rolls to; a slab 0.8 m over it), and the
get-up under a host AnimatedLocomotion (walking at 1 m/s, pushed). Shoves go through `applyTrunkImpulse` (same impulse on
both bodies). A get-up run passes when the body stands and holds for 3 s including a 30 N s push 1.5 s after the
hand-over, with: blend first-step jump <= 2 cm, kinematic part speed <= 4.5 m/s, clip-phase penetration <= 1 cm, all-run
penetration <= 3 cm, planted slip <= 5 mm, hand-over velocity change <= 1.5 m/s, joint limits <= 5 deg from the get-up
on (the fall before it is phase 3's), seed-1 determinism.

### Results (`reports/phase5-gu19`, `reports/phase5-gu21`; 250 runs each, about 45 s wall with 6 jobs)

| | 19 parts | 21 parts |
|---|---|---|
| all runs passed | 250/250 | 250/250 |
| get-up runs stood and held (incl. 30 N s push) | 160/160 | 160/160 |
| determinism (seed-1 reruns) | 25/25 | 25/25 |
| time to stand (from getUpStart): prone / side / supine | 4.7 / 4.7 / 5.4 s | 4.7 / 4.7 / 5.4 s |
| rest -> start | 1.1 s (knockout: 4.8 s, waits to wake) | 1.1-1.5 s (knockout 5.7 s) |
| blend-in first-step jump (max) | 1 mm | 5 mm (knockout) |
| kinematic part speed (max, blend and play) | 3.8 m/s | 3.8 m/s |
| hand-over velocity change (max) | 0.04 m/s | 0.04 m/s |
| part below ground during the clip (max) | 0.1 mm | 0.1 mm |
| part below ground, whole run (max; the resting ragdoll) | 23 mm | 22 mm |
| planted hand/foot slip (max) | 1.0 mm flat, 2.5 mm slopes | 1.5 mm flat, 3.6 mm slopes |
| joint limit from the get-up on (max) | 4.8 deg (after the late shove) | 3.8 deg |

Per scenario: pushes 0 deg -> prone clip; 45 / 315 -> prone, side or supine; 90-270 and the collapse -> supine (or its
mirror). Slopes: stand in 10/10, slip 2.4-3.6 mm. Injured left leg: the mirrored prone clip (steps with the right) in
10/10. Injured right arm: the guard-held arm, supine clip, 10/10. Refusals: 10/10 each with the right reason. Shove early
and mid: 10/10 interrupted, fall restarted, peak part speed after the shove under 15 m/s, and the next get-up later
stands. Shove late: the balancer takes it (velocity change 14.2 m/s is the shove itself), 10/10 stay up. Wall beside:
the best clip is swept as blocked and its mirror image plays (10/10). Slab over: `getUpBlocked` and stays down (10/10).
Host animation: stands and returns to the animated idle (10/10 each).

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

- Seen in the playground by eye: no (see the report). The playground has a "Get up after falls" switch (`?getup=1`).
- Allocation: about 2.6-2.7 kB per step during playback (V8 boxing in the IK solvers), bound 4 kB in the test; not
  allocation-free.
- Clips step with one leg; a credible clip for one disabled leg with no kneel on it is not built.
- The playground passes consciousness, strength and the injury stage, not limb capabilities.
- Only flat ground and plane slopes; stairs and uneven ground under the body are not judged (the ground plane comes from
  one ray under the pelvis).

## Dev tools

- `scripts/dev/gu-p5.ts <scenario> [seed]`: one phase 5 run, events, analysis and failed checks (`GU_DEBUG=1`: lift and
  speed traces).
- `scripts/dev/gu-clips.ts`: bake report and `reports/gu-clips/clips-19.html` (clip viewer).
- `scripts/dev/gu-jumps.ts`, `gu-low.ts`: per-step part speeds and lowest parts of the raw clips.
- `scripts/dev/gu-try.ts`, `gu-alloc.ts`: one fall plus get-up trace; per-call allocations.

## Existing judges (main vs this branch)

| judge | main (stated in the brief / notes) | this branch (measured 2026-12-14) |
|---|---|---|
| `phase2:decide -- --balance B` | PASS 1524/1810 (required recovered 1008/1020) | PASS 1524/1810 (1008/1020) |
| `phase3:report --jobs 6` | 779/2080 | 779/2080, determinism 64/64 |
| `phase4:report` | 958/980, cross-run 132/132 | PASS 958/980, cross-run 132/132 |
| `locomotion:report --seeds 1,2,3 --filter rung` (recoverHandOver 0) | 8/9 | PASS 8/9, determinism 3/3 |
| `anim:report` | ANIMATED-LOCOMOTION-NOTES.md tables; totals 690 / 199 recovered (198 back in animation) / 486 clean / 5 failed | undisturbed table identical; totals 690 / 199 (198) / 486 / 5; determinism 85/85 |
| `npx vitest run` | 807 passed | 96 files, 816 passed, 2 expected failures, 2 skipped (the old getupAlloc test removed, get-up tests added) |
| `npx tsc --noEmit` | clean | clean |
