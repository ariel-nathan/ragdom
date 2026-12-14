# Voluntary descent: what works, what does not, and why

Notes from the Phase 3 descent work (bodyFall `start: 'descend'`, `startDescent`). The goal was a voluntary descent from
standing with head peak speed ≤ 1.8 m/s, the phase 3 judge at 10/10 and the pelvis at about 1 m/s. That goal has not been
reached. These notes say where it stands so the work can be picked up without the history.

All numbers are from `p3-collapse-descend@protective` (from standing) or `p3-descend-sink@protective` (from the balance's
half squat, the injury director's path), 10 seeds, strength 1 unless stated.

## Today's default

The open-loop descent (`descendFeedback: 0`) blends a collapse pose in under tone. It passes the judge at every strength
from 1 down to 0.5, but it is a controlled collapse: pelvis 2.8 m/s and head 3.9 m/s from standing, and pelvis 2.4 m/s and
head 3.5 m/s from the sink.

## What the body cannot do

1. **Ankle dorsiflexion is limited to 25°.** With the heels down, the deepest squat leaves the knees about 0.39 m above
   the floor. To kneel, the heels must lift and the weight must go forward over the toes.
2. **The centre of mass cannot get forward over the feet or onto the hands.** The balance feedback acts through hip and
   ankle, as a PI loop on the capture point. It saturates at +30° and the centre of mass stays over or behind the heels.
   - Tried without success: heel lift, hip extension, a forward hip helper force of 0.05 and 0.1 of body weight, and
     slippery feet (`frictionScale` 0.2 and 0.4).
   - The kneel route therefore stalls at the hands stage. With the knee stage forced on, it falls back: pelvis 2.5 m/s,
     head 3.8 m/s.
3. **Below a pelvis height of about 0.5 m the body drifts backward.** The hip reaches its 122° flexion limit and the
   pelvis tilts back, so the centre of mass goes back, usually back and to the right.
   - A hand planted beside the foot unloads and cannot catch this. The upright trunk topples: the head goes from 1.05 m
     to 0.25 m in about 0.5 s and peaks at about 3.5 m/s.
   - What actually catches the body is the other hand, planted behind and to the right. It carries up to 500 N.
4. **A loaded straight arm acts as a strut.** The arm IK holds the hand on its target with the elbow nearly straight, so a
   loaded arm pushes the body away from the hand. Every attempt to lower the trunk over the planted arm pushed the body the
   other way:
   - a forearm-lean pose;
   - moving the balance target toward the hand;
   - planting the hand behind and outside the pelvis, directly or by sliding it there from beside the foot;
   - moving the hand target toward the floor under the shoulder.
   - A yielding arm (lower tone, damping ratio above 1) was tried next and did not work: see "Yielding planted arm" below.
     The strut is real while the hand carries load, but it is not what makes the head fast at the end.

## What works: the braked side-sit (f88f07a)

Params: `descendFeedback: 1, descendLead: 0, descendTolerance: 0.1, descendRoute: 'sit', descendSide: 'left' | 'right'`.

1. The body crouches under balance feedback.
2. The descendSide hand goes to the floor outside that foot (`descendSitSideReach` 0.25 m), and the balance target leans
   toward the hand.
3. Once the hand carries 200 N, the squat deepens only while the pelvis sinks slower than 0.5 m/s. The rate scales with
   the hand load (since 4758fcf).
4. When seated, the body lies toward the side rest pose.

Results:
- From pelvis 0.90 m down to 0.45 m the descent is controlled: pelvis ≤ 0.5 m/s, head ≤ 0.9 m/s.
- Below 0.45 m comes the topple from point 3. Overall: pelvis about 1.0 m/s, head 3.1–3.65 m/s, head impact ≤ 0.4 m/s.
- Judge passes on collapse-descend, by strength:

  | strength | 1.0 | 0.9 | 0.8 | 0.7 | 0.6 |
  |---|---|---|---|---|---|
  | judge passes | 10/10 | 8/10 | 4/10 | 0/10 | 0/10 |

  Below 1.0 the main failure is "elbow not locked": the body props on a straight arm.
- From the sink it is not reliable: 8/10 with side left, 1/10 with side auto (mostly ending supine with a head impulse).
- So `descendPreset: 'auto'`, which picks this route at strength ≥ `descendSideSitStrength` (1), is committed but off
  by default.

## Forearm lowering (experimental, `descendForearm`, off)

Below `descendForearmY` the trunk bends down over the planted arm, limited by a rate and by head sink speed
(`descendHeadSpeed`).
- The lie goes onto whichever arm carries the load. That lie is controlled: the head is held at about 0.75 m.
- The settle is also limited by head sink speed while this option is on.
- Results: head 1.6–3.0 m/s and judge 5/10, failing mostly on head impulse. This is a regression against the braked
  side-sit, so the option stays off.

## Yielding planted arm (experimental, `descendArmYield`, off): negative

Tried for one round, then stopped as agreed.
- What it does: on the side-sit route, the planted arm's shoulder and elbow tone goes from `braceTone` (1.5) toward
  `descendArmYieldTone` (0.4), and their damping ratio from 1.5 toward `descendArmYieldDamping` (3). The amount is
  `descendArmYield` × the arm's load share (hand plus forearm load, low-passed over 0.2 s, divided by
  `descendHandWeightN`).
- `descendArmYieldSet` (0..1) also pulls the two joints' targets toward their measured pose, so the arm does not spring back.
- The planted arm is the descendSide arm. During a forearm lie it is the arm the lie goes onto.

Measured with the side-sit params given explicitly (`descendFeedback 1, descendLead 0, descendTolerance 0.1, descendRoute
sit, descendSide auto`), 10 seeds each. Command:
`P3_FALL='{...}' npx tsx scripts/dev/p3dsc.ts 'collapse-descend@protective$' 10` (or `'descend-sink@protective$'`).

| strength 1 | collapse-descend: judge / head max / head median / pelvis max | descend-sink: judge / head max / head median / pelvis max |
|---|---|---|
| side-sit | 10/10 / 3.59 / 3.56 / 1.07 | 1/10 / 3.21 / 3.15 / 1.11 |
| + forearm | 5/10 / 3.11 / 2.22 / 1.05 | 2/10 / 2.16 / 2.08 / 1.09 |
| + forearm + yield 1 | 7/10 / 3.03 / 2.31 / 1.15 | 2/10 / 3.43 / 2.59 / 1.20 |
| + forearm + yield 1, set 1 | 7/10 / 3.19 / 2.97 / 1.24 | 3/10 / 3.37 / 3.23 / 1.13 |
| + forearm + yield 1, set 0.5 | 5/10 / 3.04 / 2.58 / 1.19 | 1/10 / 3.43 / 3.34 / 1.19 |
| + forearm + yield 1, tone 0.2, damping 5 | 3/10 / 3.07 / 2.42 / 1.21 | 0/10 / 3.51 / 3.29 / 1.18 |
| + forearm + yield 1, `reachMinElbow` 40 | 0/10 / 2.87 / 2.56 / 1.23 | 8/10 / 3.41 / 3.05 / 1.11 (one run stalls on all fours) |
| + forearm + yield 1, set 1, `reachMinElbow` 40 | 0/10 / 3.21 / 2.55 / 1.25 | 9/10 / 3.32 / 3.27 / 1.23 (the same run stalls) |

| collapse-descend judge passes | 0.9 | 0.8 | 0.7 |
|---|---|---|---|
| side-sit | 6/10 | 3/10 | 0/10 |
| + forearm | 3/10 | 2/10 | 0/10 |
| + forearm + yield 1 | 7/10 | 2/10 | 0/10 |
| + forearm + yield 1, set 1 | 9/10 | 2/10 | 0/10 |

| descend-sink judge passes | 0.9 | 0.8 | 0.7 |
|---|---|---|---|
| + forearm | 2/10 | 1/10 | 1/10 |
| + forearm + yield 1 | 6/10 | 1/10 | 1/10 |
| + forearm + yield 1, set 1 | 2/10 | 2/10 | 2/10 |

- Below strength 1 the failures stay "elbow not locked" (7 to 10 of 10 at 0.8 and 0.7) and head impulse.
- The head peak is above 1.8 m/s in every configuration. Across the 18 configuration and scenario cells, only 0 to 2 seeds
  in each are at or below 1.8 m/s.
- The side-sit at 0.9 measured 6/10 here. The table above, from the previous owner, says 8/10. That table's exact params
  are not recorded, so the difference is not explained.

What the traces show (`scripts/dev/p3arm.ts`, collapse-descend seed 5, planted arm right):
1. **The elbow is not loaded into flexion, so low tone does not fold it.**
   - With the yield at 1 and tone 0.4, the elbow stays at 19–20° (the IK minimum) while the hand carries 100–390 N.
   - With set 1 (target follows the measured pose) the elbow straightens to 0° and locks. The load pushes it toward
     extension.
   - With a 40° bend from `reachMinElbow` and set 1, it holds 40–41° under 140–280 N.
   - Lowering tone cannot fold an arm whose load has no flexion moment. Folding it needs a bend target, which is a pose
     target. That is what this round was meant to avoid.
2. **The planted hand has unloaded before the topple.**
   - While the pelvis sinks from 0.9 m to 0.25 m, the planted hand carries 150–390 N and that shoulder stays at
     0.55–0.60 m.
   - The other hand, behind, takes over: 500–790 N.
   - By the seated stage the planted hand carries under 100 N.
3. **The fast head comes from the trunk toppling at seated, toward the planted side and past the hand.**
   - The trunk is upright when the body sits. During the lowering the head rises from 0.81 m to 1.0 m: the trunk
     straightens as the squat deepens, in every variant.
   - Then, during the seated hold and before the lie starts (lie progress still 0), the planted-side shoulder drops from
     0.44 m to 0.05 m in 0.3 s. The elbow does not change.
   - The upper arm lands with a 1.8–4.4 kN contact spike, and the head goes from 0.8 m to 0.17 m at up to 2–2.4 m/s
     vertically.
   - The arm strut is not acting at that moment: the arm is nearly unloaded and is swept aside.

Conclusion and next lever (not started):
- What has to be controlled is the trunk at the seated stage: upright, head 1 m up, weight on the rear hand and the pelvis.
  An arm that yields under load does not address that.
- Two candidates:
  - keep the head low through the lowering, so that the trunk does not straighten as the squat deepens;
  - hold the trunk against the sideways tip at seated, for example the lie started at once with its head-speed gate,
    instead of a passive `descendHold`.

## Known biases

- The physics drifts right: a character with no behaviours drifts 2.7 mm to the right in 0.5 s. A separate agent is
  working on it. Do not compensate for it in falls.
- Because of that drift, `descendSide: 'auto'` resolves to right on every collapse seed.

## Tools

These scripts take a `P3_FALL` JSON environment variable to override fall params, and `DUR` to override the scenario
duration.
- `scripts/dev/p3dsc.ts`: gate metrics over N seeds (pelvis and head peak speed, head impact speed, posture, failed
  judge checks).
- `scripts/dev/p3pk.ts`: pelvis and head speed per 0.25 s window for one run.
- `scripts/dev/p3dtr.ts`: per-step trace of the descent stages, feedback, loads and positions.
- `scripts/dev/p3arm.ts`: planted-arm trace (the shoulder, head and pelvis heights, both elbows measured and commanded with
  tone and damping, hand and upper-arm loads, stage progress, arm-yield level). Takes `T0` / `T1` to set a time window.
