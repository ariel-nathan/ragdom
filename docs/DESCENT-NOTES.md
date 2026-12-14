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
   - The lever not yet tried is an arm that yields: lower tone or torque scale on that elbow and shoulder with a damping
     ratio above 1, so the arm folds at a bounded rate as weight comes onto it.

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
