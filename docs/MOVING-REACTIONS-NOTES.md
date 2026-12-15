# Reactions while moving

What a walking or running character does when it is hit, wounded or bleeding while AnimatedLocomotion drives it in
the animated mode. Code:

- `src/behaviours/library/locomotion/animated/moveReact.ts`: the reaction channels (`MoveReactions`, `MOVE_REACT_PARAMS`).
- `animatedLocomotion.ts`: grading of hits, the arms following armReach, the limp and the speed cap.
- `animPose.ts`: the solver's `rootOffset` and `extraDrop` inputs.
- `injury/director.ts`: leg capability passed through an optional `setLegs(left, right)` on the locomotion handle.

Judge: `npm run -s movehit:report -- --name <x> --jobs 3`. Calibration: `npm run -s movehit:calibrate`.

## Design

### Grades

A hit on an animated walker (`applyImpulse`, also through `InjuryDirector.applyHit`) is graded by its impulse J
against two thresholds per body region (trunk, head/neck, arm, leg):

| grade | impulse | response |
|---|---|---|
| light | J < gradeLight | Additive upper-body flinch on the walk. The legs stay on the animation, the walk keeps its speed, there is no take-over. |
| medium | gradeLight ≤ J < gradeHeavy | Flinch plus a stagger layered on the animation (see below). The walk then comes back to the commanded speed. |
| heavy | J ≥ gradeHeavy | The existing take-over: the body goes physical with the impulse and balances or falls as before. |

A `partImpulse` override (the existing per-part take-over impulse) still wins. Blending and clip modes keep the old
take-over thresholds. The grade of the last hit is exposed as `anim.lastHit` (`{grade, part, impulse, time}`), and a
medium hit emits a `stagger` event.

### Stagger (medium)

Every quantity is seeded (± `variation`, xorshift32 on the `seed` option), so two equal hits do not react the same.

- **Root.** The hit's momentum moves the root. The velocity offset is Δv = J / M in the heading frame, spread over a
  stumble (`staggerCarry`, `staggerRise`) and capped at `staggerMaxVel`. The animation's next steps land under the
  displaced body; planted feet stay planted.
- **Trunk.** It bends toward the push (`bendGain`, `bendMax`, `bendTime`) and twists by the hit's moment about the
  vertical spine axis (`twistGain`, `twistMax`). A shoulder hit therefore turns the chest.
- **Head.** A head hit snaps the neck and head (`headGain`, `headMax`, `headTime`) and slows the walk (`dipHead`).
- **Leg.** A leg hit buckles that leg at its next single stance, or after at most 0.8 s. The pelvis drops by
  `buckleBase + buckleGrade × grade` over the planted foot, the knee flexes by IK, and the drop peaks at `buckleTime`.
- **Speed dip.** The walk slows by `dipBase + dipGrade × grade` (plus `dipHead` for a head hit), by at most
  `dipMaxAbs` m/s, then returns to the commanded speed.

Each channel is a cascade of first-order lags fed an impulse, so overlapping hits add up and nothing steps:

- Velocities (root offset, dip) use two stages. They rise from 0 to a peak at τ and then decay.
- Displacements (bend, twist, head, pelvis drop) use three stages. Both the displacement and its rate start at 0.
  Two stages would start the displacement with a finite rate. For a 5 cm buckle that was a 1 m/s step in one frame,
  measured.

### Hand on the wound while walking

The InjuryDirector starts its armReach layer as before. In the animated mode the arm that armReach drives follows
armReach's joint pose kinematically: the arm joints of the animation pose are slerped toward `character.control.pose`
over `armReturn`, and each joint is clamped to its limits.

- **Which arm.** The hand armReach uses is read from 'reached' events. For 'auto' it is predicted by armReach's own rule
  until then.
- **Why kinematic.** A muscle-driven arm lags a wound that the walking body carries at up to 3 m/s. The earlier dynamic
  arm stayed 4-10 cm off.
- **Other arm.** It keeps the animation's swing. For a wound on an arm, the wounded arm also follows armReach's pose,
  because armReach presents it to the hand. Left on its swing at 2 m/s, the wounded arm moved 5.7 cm into the holding
  hand.
- **Press.** While following, armReach's `press` is set to 0. A kinematic hand has no contact to stop it at the skin,
  so the default press would put it 1.5 cm inside the body. The press is restored when the body goes physical.
- **Hand-back.** When the body goes physical, the arm is muscle-driven again and the director's reach carries on.

### Limp

The InjuryDirector now passes leg capability once per step through the optional handle method `setLegs(left, right)`
(`model.limb[2..3]`, 1 when the leg rules are off). Favour is
max(director favour, min(0.6, 1.5 × (1 − legCap))). Then:

- **Shorter stance.** The animation clock runs faster while the wounded foot supports and slower while the other foot
  does: rate = 1 + `limpGain` × f × cos(stance phase). The root motion is scaled with it, so planted feet stay planted.
- **Pelvis dip.** The pelvis dips over the wounded leg by `limpDrop` × f.
- **Speed cap.** The cap is (1 − w)·maxSpeed + w·(`limpSpeed` − `limpSpeedDrop`·f), with w = min(1, 3f). A severe leg
  wound cannot run.
- **Leg gone.** A leg below `legGoneCap` (0.15) cannot carry the walk. The body goes physical (reason 'wound'), and the
  director's leg-gone stagger and descent follow.
- **When it applies.** The limp follows the favour at `limpRate` and fades in only once the gait is a walk: the gait
  must be at the cap and have had no flight phase for 0.5 s. An uneven clock on a run slowing through the clip's
  run-to-walk switch moved the pelvis by up to 2.4 m/s in one step, measured.

### Bleed-out

No new collapse code. The existing strength-based speed cap and take-over stay as they were (reason 'weak' below
stopStrength, then the director's slow collapse). As the condition strength falls below `bleedStart`, seeded staggers
come at a rate rising to `bleedRate` per second. Each is a small root offset plus a pelvis drop.

## Grade boundaries: how they were measured

`scripts/movehit-calibrate.ts` uses the physical body standing on bodyBalanceB with default params. For every judge zone
plus pelvis, neck, forearm, hand and foot, it hits from 4 directions (front, back, left, right) with seeds 1-3,
bisecting 7 times. It reports:

- the smallest impulse that makes the balance take a recovery step (step threshold);
- the smallest that makes it take two or more steps;
- the smallest that makes it fall.

Reasoning: a hit the standing body absorbs without stepping is absorbed by a walker in its current stance (light). A hit
that needs one step to catch is a stagger (medium). A hit that needs two or more steps is beyond what a walker absorbs
by placing its next step (heavy).

- gradeLight per region = smallest step threshold over the region's parts, directions and seeds.
- gradeHeavy per region = smallest two-step threshold.

| region | parts | gradeLight (N·s) | gradeHeavy (N·s) | standing fall (min, N·s) |
|---|---|---|---|---|
| trunk | chest, abdomen, pelvis | 15.0 (chest, front) | 17.3 (chest, front) | 67.7 (abdomen) |
| head / neck | head, neck | 13.1 (head, front) | 16.6 (head, side) | 43.5 (head) |
| arm | clavicles, upper arm, forearm, hand | 14.1 (right shoulder, front) | 18.9 (right shoulder, side) | 38.8 (hand) |
| leg | thighs, shin, foot | 16.9 (all, front) | 22.3 (right thigh, side) | 47.3 (foot) |

Full tables: `reports/movehit-cal2.log`, not committed. The calibration was run before and after merging main 233fc0f
(runOutAssist 100 N); the tables are identical. The existing pelvis 30 N·s take-over test stays a take-over
(30 ≥ 17.3), and the 8 N·s chest flinch test stays light (8 < 15.0).

## Parameters (MOVE_REACT_PARAMS)

| param | value | why |
|---|---|---|
| staggerCarry / staggerRise / staggerMaxVel | 0.5 s / 0.22 s / 0.6 m/s | Δv = J/M is the real momentum change; the cap keeps planted feet from sliding. |
| dipBase / dipGrade / dipTime / dipHead | 0.12 / 0.2 / 0.35 s / 0.3 | A medium hit slows the walk by 12-32 %; a head hit slows it more. |
| dipMaxAbs | 0.3 m/s | At 3 m/s, 0.6 pushed the clip toward its run-to-walk switch (feet slipping 0.17-0.25 m/s) and moved the pelvis 0.65 m/s (procedural) / 1.8 m/s (clip) in one step. 0.3 gave neither. |
| bendGain / bendMax / bendTime | 0.012 rad/N·s / 0.4 rad / 0.12 s | |
| twistGain / twistMax | 0.09 rad/N·m·s / 0.35 rad | |
| headGain / headMax / headTime | 0.025 rad/N·s / 0.6 rad / 0.08 s | |
| buckleBase / buckleGrade / buckleTime | 0.03 m / 0.04 m / 0.3 s | Peak acceleration of the 3-stage drop ≈ 3.5·d/τ², 11 m/s² for 0.07 m: a knee giving way at about g. At 0.13 s it was ~58 m/s², a measured 0.49 m/s step in one frame. |
| variation | 0.2 | Seeded spread. |
| limpGain / limpDrop / limpRate | 0.5 / 0.035 m / 1 /s | |
| limpSpeed / limpSpeedDrop | 1.7 / 1.2 m/s | Thigh medium → cap 0.98 m/s, thigh light → 1.09 m/s. |
| bleedStart / bleedRate / bleedVel / bleedDrop | 0.8 / 0.5 /s / 0.25 m/s / 0.035 m | |

Additions to ANIM_PARAMS:

- gradeLight [15.0, 13.1, 14.1, 16.9];
- gradeHeavy [17.3, 16.6, 18.9, 22.3];
- legGoneCap 0.15 (the director's own leg-gone cap);
- armReturn 0.3 s.

No balancer parameter was changed, and runOutAssist was not touched.

## Judge (scripts/movehit-report.ts) and thresholds

### Coverage

- Speeds 1.0, 1.4, 2.0, 3.0.
- Zones: head, left/right shoulder (clavicle), chest, abdomen, left/right thigh, shin, arm (upper arm).
- Grades light, medium and heavy, 10 seeds, on both `clip` and `procedural`: 2160 hit runs.
- Hits are bullets from the front, at 0.6 × gradeLight (light), (gradeLight + gradeHeavy)/2 (medium) and
  1.2 × gradeHeavy (heavy). The hit lands 3-3.7 s into the walk at a seeded phase, with the speed ±3 % seeded.
- Extra runs:
  - no-hit controls, all seeds;
  - for speeds above 1.3, controls that slow to 1 m/s at the hit time;
  - a standing physical reference for the hold (phase 4 setup);
  - bleed runs: femoral artery, 12 N·s, walking a circle at 1.4 and 2 m/s for 60 s, director reach off;
  - determinism reruns.

### Checks, per run

| check | threshold | justification |
|---|---|---|
| grade | must match the intended grade | |
| clean | penetration ≤ 5 cm, no NaN, joint limit ≤ 10° | Same as the take-over judge. |
| light | no take-over, never leaves the animation, no fall | |
| medium | no take-over or fall, unless the leg is gone (counted apart) | |
| medium recovery | 1 s mean pelvis speed ≥ 0.95 × min(command, cap) within 3 s, in ≥ 90 % of seeds per cell | |
| heavy | takes over | |
| slip | supporting-foot slip in the 3 s after the hit ≤ max(0.05 m/s, 1.25 × worst control) | |
| speed jump | per-step pelvis velocity change after the hit ≤ max(the run's own pre-hit walking, worst control) + g·dt | A body part pulled down no faster than falling. |
| limp | post-hit mean stance ratio (wounded / other), relative to an unwounded walk's ratio at the post-hit speed, ≤ 0.95 | |
| determinism | seed-1 reruns reproduce their hash | |

For the slip and jump checks, the controls are no-hit controls of the same source and speed over all seeds. When a leg
wound's cap slows the run to about 1 m/s, the slowed controls are included too.

The hold is measured against the phase 4 criteria: hand within 7 cm of the wound by 1.8 s (3.0 s for the shin), then
≥ 80 % of the frames after. The wound point is computed from current states. The director's `woundWorldPoint` uses the
previous step, so it is stale by v·dt and added 0.017·v m of distance.

### Results (final commit, seeds 1-10)

| source | light pass | medium pass | medium recovered ≤ 3 s | heavy pass | hold while walking |
|---|---|---|---|---|---|
| procedural | 360/360 | 360/360 (31 leg gone) | 329/329 | 360/360 | 499/689 |
| clip | 360/360 | 360/360 (32 leg gone) | 328/328 | 360/360 | 507/688 |

- Determinism: 116/116 reruns reproduce their hash.
- Every cell has a medium recovery rate ≥ 90 %: 66/66 cells.
- Medium recovery time: median 1.0-2.65 s per cell, worst run 2.9 s.
- Dip (lowest speed over target speed):
  - medium head hits: 0.61 at 1 m/s, 0.83 at 3 m/s;
  - trunk: 0.72 to 0.86;
  - thigh: 0.58 to 0.85.
- Limp: relative stance ratio 0.71-0.79 (procedural) and 0.77-0.87 (clip), against the 0.95 limit.
- Heavy: every run takes over and ends clean. Trunk and arm hits mostly recover on the balancer; head and leg hits fall
  (as the take-over judge).

Hold while walking, per zone (light + medium, 20 per cell):

| zone | procedural 1 / 1.4 / 2 / 3 | clip 1 / 1.4 / 2 / 3 | standing reference |
|---|---|---|---|
| head | 20 / 20 / 20 / 20 | 20 / 19 / 20 / 16 | 20/20 |
| shoulder L, R | 20 / 20 / 20 / 20 each | 20 / 20 / 20 / 20 each | 0/20 each |
| chest | 20 / 20 / 20 / 20 | 20 / 20 / 20 / 20 | 20/20 |
| abdomen | 20 / 7 / 5 / 20 | 20 / 20 / 20 / 8 | 20/20 |
| thigh L | 14 / 20 / 0 / 12 | 16 / 0 / 0 / 20 | 20/20 |
| thigh R | 0 / 0 / 20 / 0 | 0 / 16 / 0 / 0 | 20/20 |
| shin | 0 (of 10 to 19) at all speeds | 0 at all speeds | 0/20 |
| arm | 17 / 20 / 4 / 20 | 20 / 12 / 20 / 20 | 10/20 |

Hand depth (p95 along the wound normal, + = inside) while walking is −4.1 to +1.9 cm. In the standing physical
reference it is −3.2 to −4.0 cm.

Bleed-out, 40 runs:

- Every run keeps walking at the limp cap of the thigh wound (0.85-1.02 m/s) for the first 30-35 s.
- Then the seeded staggers come: 0-5 per run, showing as dips to 0.64-0.85 m/s in the 5 s samples.
- The weak take-over comes at 37.5 s and the director's collapse (downed) at 45.7 s, in all 40 runs, all clean.
- The strength speed cap (pre-existing, square root of strength above stopStrength) slows the walk only in those last
  seconds. There is no gradual slow-down over the first 30 s.
- With the director's hand allowed to press the wound, the bleed is cut by 60 %. In an earlier run of the judge with the
  hand on, 18 of 40 walkers were still walking at 60 s.

## Regressions

See the commit report: take-over judge per source, phase 4, phase 2 decide, locomotion rung, phase 5, vitest, tsc and
the sandbox build, all on the final commit.

## Limitations and open points

- **Thigh and shin holds while walking.**
  - armReach reports the mid-thigh front point 'unreachable' in most walking cells. The leg swings under the hand, and
    armReach's trunk assistance and leg cooperation are off for a loaded leg.
  - The shin is never held while walking. Bending to a shin cannot be done in a walk.
  - The standing reference holds the thighs 20/20; walking holds them in 0-20 of 20 depending on speed and side.
  - Following armReach's trunk lean kinematically was tried and did not change the result (reverted).
- **Abdomen at procedural 1.4 / 2 and clip 3, arm at procedural 2 and clip 1.4.** The hand arrives at 1.7-2.6 s, past
  the 1.8 s deadline, and then holds 98-100 % of the frames. The deadline is phase 4's and was not loosened.
- **Shoulders.** Held 20/20 while walking but 0/20 in the standing physical reference (armReach's clavicle front point;
  pre-existing).
- **Hand depth.** The kinematic hand can sit up to 1.9 cm inside a thigh (procedural 1 m/s). Nothing stops it at the
  skin, and the press is already 0.
- **Clip running.** Its own per-step pelvis changes are large (1.44 m/s in a steady run, up to about 1.9 m/s when
  slowing through the run-to-walk switch, with no hit). The speed-jump check compares against these controls, so it
  cannot see changes below that level at 3 m/s.
