# Get-up after a fall (phase 5, in development)

These are notes from the phase 5 get-up work. The module is `src/behaviours/library/getup/`. The harness is
`src/harness/scenarios/phase5/`, run with `npm run -s phase5:report -- --name <x> --jobs 8`.

**Status in one line:** the body does not stand up from a real fall yet (0 of 120 get-up runs). What does work:
- the resting pose is classified;
- the body refuses to get up when it should;
- a knocked-out body tries again once it wakes;
- a shove interrupts the get-up and bodyFall takes over;
- from prone, the body gets onto hands and knees, sits back, and sometimes reaches an upright kneel and a half-kneel.

All numbers below were measured, unless they are marked *inferred*.

## What is there

**Off by default.**
- `bodyGetUp` is not in `LIBRARY`, and nothing in the existing code starts it.
- No existing source file changed. The only edits outside the new files are `package.json` (the `phase5:report` script) and new tests.
- With the get-up not requested, the simulation is therefore unchanged by construction. The phase 3, phase 4 and phase 2 B judges were re-run to confirm this (see the end of this file).

**API (`src/behaviours/library/getup/index.ts`).**
- `startGetUp(character, params)` starts the layer at priority 46, just above the fall layer. It is idempotent.
- The layer stays transparent while it waits. It stops the fall layer only when it starts acting (its `hostRelease`).
- `GetUpHost` moves the body between the layers; call `host.update()` after every `world.step()`:
  - on bodyFall's `atRest` it starts a get-up (option `auto`, default true);
  - on `getUpHandover` it starts `bodyBalanceB {warmStart: true}`;
  - on `getUpInterrupted` / `getUpFailed` it runs `startFall(c, {start: 'direct'})`, which leads to a new rest and a new attempt;
  - on `balanceLost` after standing, it runs `startFall`.
- The host's `condition()` callback passes consciousness, strength, limb capabilities and the dying flag to the get-up live (for example from the InjuryDirector).

**Events.**
- `getUpStart {pose, plan, side, attempt}`
- `getUp {stage, index, plan, attempt}`
- `getUpStageFailed {stage, reason: timeout|down|planEnd}`
- `getUpRefused {reason: dying|unconscious|weak|legDisabled|armDisabled}`
- `getUpInterrupted {stage, accel}`
- `getUpFailed {stage}`
- `getUpHandover {time}`

**Sequence (`getup.ts`).**
1. **Settle and capability check.** All parts must stay slower than 0.2 m/s for 0.6 s, followed by a 0.5 s delay. The body stays down if it is dying, consciousness < 0.6, strength < 0.5, or either leg or arm has capability < 0.6. While it is unable, the layer keeps waiting and re-checking, so a knocked-out body gets up once it wakes.
2. **Classification (`classify.ts`)** of the measured body: prone, supine, side_l, side_r, seated, kneeling, allFours, standing or other. It uses:
   - the upper spine's axes (relative to the part's rest rotation);
   - the pelvis and chest heights;
   - the per-part contact forces.
3. **Plan by class (`plans.ts`)**, written for one side and mirrored for the other (`mirrorSpec`; LEFT = +X):
   - prone → PRONE plan;
   - supine → ROLL plan (twisted sit-up, turn, lie onto the left side, over onto the front), then PRONE;
   - side → over onto the front, then PRONE;
   - seated → turn, lie onto the side, over onto the front;
   - allFours and kneeling start the PRONE plan at a later stage.
4. **Each stage** has:
   - a target pose, blended minimum-jerk from the measured pose;
   - tone per region;
   - optional planted-hand IK: the hands are held where they are on the floor, and let go after `plantTime`;
   - optional COM feedback: the COM error against the mean of reference parts, along the heading and to the left, adds gain × error to the listed joint DOFs, clamped to ±40°;
   - a completion test on the measured body, which must hold for 0.1 s and is checked from `minTime` on;
   - a timeout (`maxTime`);
   - a "went down" test: the chest below `fallY` for 0.3 s.

   When a stage fails, the body relaxes (low tone, holding the measured pose), settles, is classified again and starts over (`retries`, default 1). After that it reports `getUpFailed`.
5. **Hand-over** when the `standing` test holds: feet carry > 0.9 mg, pelvis > 0.8 m, trunk upright, COM inside the support with margin > 2 cm, horizontal COM speed < 0.3 m/s, no knee or hand load.
6. **Interruption.** The horizontal COM velocity change over 0.1 s, divided by 0.1 s, above 15 m/s² ends the get-up. The get-up's own motion reached at most 11.4 m/s² on flat ground (8 seeds of push150/0). A 150 N·s shove gives about 20.

**PRONE plan stages.**
1. hands
2. push (hands and knees, or feet)
3. sitBack (planted hands)
4. sitUp (hands let go after 1 s; lateral COM feedback)
5. settle
6. kneelUp (upright kneel, fore-aft and lateral COM feedback over the shins)
7. kneel
8. shift (weight onto the right knee)
9. footUp
10. kneeUp
11. place (left foot forward)
12. halfKneel
13. rise
14. stand

Stages 9–12 have COM feedback on the stance shin.

**No allocation.** `tests/behaviours/getupAlloc.test.ts` replays the update during sitBack (planted hands, tests). It measured about 19 B per call:
- a boxed double now and then, from non-inlined helpers;
- for comparison, the library layers together allocate about 130 B per step.

Two earlier allocations were removed: a closure in `measureFeatures` (about 400 B per call) and the variadic `Math.hypot` (about 2 kB per call).

## Phase 5 judge

**Runs.** Every run is a real fall followed by a get-up. There are no staged poses. Scenarios:
- push150 from 8 directions on flat ground;
- collapse;
- 15° slope (downhill forward, uphill backward);
- knockout with wake at 10 s;
- two refusal cases: unconscious for good, left leg at capability 0.3;
- one interruption case: a 150 N·s shove 1 s into the first attempt.

Each scenario runs 10 seeds, for 60 s or until the judgement is complete.

**A get-up run passes only if** the body is handed over to bodyBalanceB, and the balancer then holds for 3 s without `balanceLost`, including a 30 N·s push from the front 1.5 s after the hand-over.

**Every run is also checked for:**
- no part origin below the ground;
- joint-limit violation ≤ 5°.

**Also reported:**
- the pose class at the first get-up;
- the furthest PRONE-plan stage reached;
- the attempts;
- the time from the first get-up action to standing;
- the peak head speed while acting;
- an FNV-1a hash of the final state (determinism, the first seed re-run).

### Results (final run `reports/phase5-final`, 150 runs, 43 s wall with 8 jobs)

See the table in that report. In summary:

| family | result |
|---|---|
| push150, all 8 directions (80 runs) | stood 0/80 |
| collapse, slope, knockout/wake (40 runs) | stood 0/40 |
| refuse/unconscious | 10/10 stayed down (refused: unconscious) |
| refuse/legDisabled | 10/10 stayed down (refused: legDisabled) |
| interrupt/shove | 10/10 interrupted, bodyFall running again |
| determinism | 15/15 first-seed reruns identical |
| ground penetration | none in any run |
| joint limits | ≤ 5° except 3 slope/down-forward runs (seeds 2, 4, 9: 10.6°, 6.4°, 6.5°) |

**Pose classes at rest** (consistent with the fall direction):
- push150/0, slope down-forward: prone 10/10;
- push150/90–270, collapse, knockout, slope up-backward: supine 10/10 each;
- 45 and 315: mixed prone / side / supine.

**Furthest PRONE-plan stage** (push150/0, 10 seeds):
- push ×3 (seeds 4, 6, 9), sitBack ×2 (3, 10), sitUp ×4 (1, 2, 5, 7), halfKneel ×1 (8).
- push150/45 (3 prone starts): sitUp ×2, settle ×1. push150/315 (2 prone starts): sitUp ×2.
- slope down-forward: push ×4, sitBack ×6.
- No run reached the `rise` or `stand` stages, so there is no time-to-stand number. Peak head speed while acting is at most 3.8 m/s.

**Supine starts.** No supine start reached the PRONE plan.

## What works physically (with evidence)

- **Prone → hands and knees.** Hands under the shoulders, then hips and knees flexed while the arms extend (`push`), lifts the pelvis to 0.45–0.5 m with the knees or toes loaded (all seeds of push150/0 got there at least once).
- **Sit back and sit up to an upright kneel.** This is reached in some attempts:
  - pelvis 0.41 m, chest up 1.0, knees and feet loaded, hands free;
  - then `kneelUp` holds an upright high kneel with the COM feedback: pelvis 0.50 m, chest up 0.87, fore-aft error 0.075 m, held indefinitely (the dev prototype and push150/0 seed 8).
  - Without the feedback, the same pose (hips at −5°) fell forward.
- **Lateral weight shift in the kneel.** Spine lateral bend to the right plus asymmetric hip abduction puts 84% of the weight on the right knee (507 N / 98 N). The `shift` stage does this in the module (seed 8: right knee 527 N, left 0).
- **Supine → seated.**
  - An arm-overhead preparation followed by a twisted curl (spine flexion 25°/20° with 45° rotation, right knee up, right arm across) sits the body up: chest up 0.71–0.96, stable.
  - It then lies down onto its left side, past the overhead left arm, which is then not trapped under the body.
- **Refusal, wake, interruption, determinism:** see the table.

## What does not work, and why

**1. Side-lying → prone (blocks every supine, side and seated start: about 70% of the falls).**
- From the left side, the chest is turned onto its side but the pelvis stays supine (the spine is twisted 90°).
- Four variants of crossing the right leg over did not roll the pelvis:
  - straight or bent knee;
  - low damping;
  - more spine rotation.
- The body rolled back to supine or stayed on its side.
- A straight supine-to-prone roll (dev prototype: knee push, cross-over, dynamic swing) reached a chest roll of about 35° and rolled back.
- Hook lying with both knees dropped to the left: the knees did not fall; the chest turned about 37° and the pelvis did not follow.
- *Inferred:* the pelvis and its flat back contact need a larger roll torque than the leg's weight gives with the hip at its adduction limit (−38°). A human uses the floor-side arm and shoulder to push or pull. These plans have no hand on the floor on that side.

**2. Reliability of the PRONE plan.**
- The outcome is chaotic; seeds differ only in sensor noise.
- Failures (push150/0):
  - push: the knees or feet never take the weight;
  - sitBack: the body ends in a toe-squat with the knees off the ground. The knees cannot flex past 140°, so the pelvis cannot sit on the heels;
  - sitUp: the trunk rises past the knees and falls forward, or tips sideways onto one knee (1182 N on one knee).
- After a failure, the retry often starts from a supine or side rest, and plan 1 then blocks it.

**3. Half-kneel → stand (never reached in a module run, so not tested; the dev prototype failed too).**
- In the single-knee stance on the right knee, lifting the left knee pitches the trunk forward. The COM moved 0.65 m ahead of the stance shin within 0.5 s (seed 8, `place` stage), and the body fell onto its hands.
- In the dev prototype the swing foot landed under the pelvis (0.02–0.1 m behind it), because the hip joint is only about 0.47 m high in the kneel. The body then moved onto that foot, the stance knee lifted, and it fell forward and to the right.
- Over-shifting the weight (90% on the stance knee) made it fall to the right, even with lateral feedback.
- The `rise` and `stand` stages (a lunge with the COM fed back over the feet) were never reached, so they are unmeasured.

**4. Not built.**
- **A dedicated "free a trapped arm" stage.** REST-NOTES lists about 79 jammed joints at rest, mostly wrists and elbows. The only measure is the arm-overhead preparation before rolling over that side.
- **A one-legged or one-armed plan.** With a disabled limb (capability < 0.6) the body stays down.
- **Sitting / propped classes from the phase 3 rest set.** They are classified (seated), and the seated plan reuses plan 1, which does not work.

## Changes needed in files I may not edit

None so far. The hand-over uses only `bodyBalanceB`'s existing `warmStart` and default parameters.

*Inferred, unverified because no run reached it:* a hand-over from the low, crouched end of the rise may need the balancer to start at a lower `sink` and rise from it (`balance2/params.ts sink`). Its rate limit (0.5/s) already allows that through `setParams`, without a code change.

## Dev tools

- `scripts/dev/gu-run.ts <dir> <seed> <seconds> [paramsJson]` runs a push, a fall, the GetUpHost and a get-up, and prints events.
  - `TRACE=1` prints the body every 0.5 s: heights, chest axes, loads, feedback errors.
  - `GEOM=<t>` prints part positions relative to the pelvis from time t.
  - `GU_PATCH='{"stage":{...}}'` merges stage overrides.
- `P5_PATCH` (same format) is honoured by the phase 5 harness workers, for sweeps.

## Existing judges (main 410d25d vs this branch)

| judge | main | branch |
|---|---|---|
| `phase3:report` | 779/2080 pass (protective 552/640), determinism 64/64 | 779/2080, all 2080 per-run hashes identical to main |
| `phase4:report` | PASS 958/980 runs, cross-run 132/132 | PASS 958/980, cross-run 132/132 |
| `phase2:decide -- --balance B` | PASS 1524/1810 (RECOVERED 1008/1020) | PASS 1524/1810 (RECOVERED 1008/1020) |

`npx vitest run`: 92 files, 787 passed, 2 expected failures, 2 skipped. `npx tsc --noEmit` is clean.
