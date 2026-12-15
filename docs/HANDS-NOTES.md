# Hands: finger poses, grab, grip budget, brace, ledge catch

Code lives in `src/hands/` (entry `src/hands/index.ts`). The judge is `npm run grab:report` (`scripts/grab-report.ts`,
scenarios in `src/harness/scenarios/hands/`). Unit tests are in `tests/hands/`. Everything is **off by default**:
- a character changes only after a host creates a `Hands` object and uses it;
- no existing behaviour, balancer, falls or locomotion file was edited;
- the existing judges never import `src/hands`.

## Design

**Host object.** `Hands` is one per character and follows the `InjuryDirector` / `CharacterController` pattern: call
`world.step(); hands.update();`. It owns:

- **Finger pose layer** (`fingers.ts`, `FingerPose`). This is a per-hand state machine. It has no rigid bodies and only
  produces numbers for renderers:
  - curl ×5 (thumb..little), spread, thumb opposition;
  - states: relaxed, splayed, fist, grip(radius), pressing, limp.
  - Each channel is a critically damped spring toward the state target, plus:
    - a seeded per-hand offset (±0.04);
    - a per-finger stagger of the time constant: on a clench the index leads, on an opening the little finger leads;
    - slow value noise (0.3–0.8 s period), except in limp.
  - Drivers, by priority:
    1. limp: the arm's tone is below 0.08, e.g. the limp layer or dead;
    2. grip: holding; curl from the object radius, a ledge hooks;
    3. pressing: a foreign `armReach` layer reported `reached`, e.g. a wound hold;
    4. splayed: bracing, reaching, or a `bodyFall` between fallStart and settling/atRest/lowered;
    5. fist: the `flinch` layer weight is above 0.05;
    6. relaxed.
- **Grip budget** (`grip.ts`, `GripBudget`). The judged load is the constraint force the physics applied, read with
  `readJointReactions` (|linear impulse|/dt, validated against a 10 kg box: 98.06 N vs 98.1 N) and low-passed 50 ms.
  - capacity = strength·(1−fatigue)·condition
  - fatigue grows at (load/strength)/endurance and recovers with time constant `recovery`
  - The grip breaks in the step where load > capacity, so by construction a surviving step never carries more than its
    capacity.
  - Closed-form release under a constant load: t* = T(1−F0−u/c)/u, with u = L/S (`predictReleaseTime`).
- **Grab** (`Hands.grab`). A hand goes to a point, a point on a dynamic body, or an edge:
  - points via `armReach` (balance-aware, trunk assist); edges via the direct arm IK (fast, used for catches).
  - It attaches when the palm or the finger pads come within 4 cm of the object surface. A ledge also requires the finger
    pads above the top face (a hook).
  - The attachment is a breakable point constraint created with `backend.createJoint`, from the hand body to the static
    world (parent −1) or to the dynamic body. Edges anchor on the edge axis; `edgeJoint:'hinge'` is optional.
  - All load goes through the solver. Nothing is teleported, and there are no added forces.
  - While holding, the arm keeps its attach-time joint shape as springs at `holdTone`. Ledges draw the wrist halfway to
    neutral; the wrist tone floor is 3.
  - Catches start at `reachTone` and ease to `holdTone` over 1.5 s (an eccentric catch).
- **Brace** (`armBrace`, a public behaviour, `PRIORITY.upperBodyHigh`):
  - Trigger: capture point outside the support while moving faster than 0.3 m/s, or the live `armed` param.
  - From each shoulder, rays go along the horizontal fall direction, level and 20° down, up to arm length + 0.25 m. A hit
    counts when the surface faces the ray and is not floor, and is at least 0.4 × arm length away.
  - `auto` leaves out the hand whose shoulder trails the fall direction by more than 30°.
  - Before contact, the IK target travels to the wall at most 2.5 m/s. The palm faces the wall, tilted 35°, with the
    fingers following the arm's direction along the wall (wrist limits).
  - After contact the brace absorbs: the target follows the hand, pushed in only in proportion to the COM speed toward the
    wall. It releases when the body moves away faster than 0.25 m/s, after 0.35 s calm, or when the body goes down.
  - Arm tone 0.7 (yielding), wrist tone 2.
- **Stagger hook** (`braceOnStagger`, default false). Hands listens for `bodyBalanceB` `step` / `balanceLost` events and
  sets the brace layer's live `armed` param for 1 s. No balancer file is touched. With the option off, nothing listens.
- **Ledge / rail catch** (`tryCatch`, `autoCatch`, default false):
  - The host registers edges (`EdgeRegistry`: bars with a radius, ledges with up/out).
  - `tryCatch()` sends every free hand within arm length + `catchSlack` (0.9 m) of the nearest edge at it.
  - `autoCatch` calls it while falling: no support and vy < −0.2, or margin < −0.15 and vy < −0.4.
  - Cooldown is 0.3 s after a miss and 1 s after a break.

## API (src/hands/index.ts)

```ts
const hands = new Hands(world, character, {
  seed, grip: { strength, endurance, recovery, filter } | { left, right }, edges,
  brace: true | params, braceOnStagger: false, braceArmTime: 1,
  autoCatch: false, catchSlack: 0.9, attachDistance: 0.04, reachTimeout: 3,
  reachSpeed: 1.5, reachTone: 2.5, holdTone: 0.9, edgeJoint: 'point',
});
world.step(); hands.update();          // every fixed step
hands.grab('left', { point, body?, radius?, via? } | { edge });
hands.release('left' | 'right' | undefined);
hands.tryCatch();                      // also: tryCatch(character), handsOf(character)
hands.enableBrace(params?); hands.disableBrace();
hands.setGripCondition(left, right?);  // 0..1 from wounds / bleeding
hands.phase(side); hands.grip(side); hands.jointOf(side); hands.state(side); hands.telemetry(side);
hands.fingers.left / .right            // FingerPose: curl[5], spread, thumb, state
hands.events                           // reach, catchAttempt, grabbed, caught, gripBroken{reason overload|limp|broken},
                                       // released, grabFailed, catchMissed
hands.edges.add({ a, b, kind: 'bar' | 'ledge', radius?, up?, out?, body? });
hands.dispose();
```

Also exported: `armBrace` (start it yourself on any stack); `FingerPose`, `createHandPoses`, `gripCurlForRadius`;
`GripBudget`, `predictReleaseTime`, `GRIP_DEFAULTS`.

**For the free-fall agent.** Call `tryCatch(character)` from a fall at any time. It returns false when the character has
no Hands or no edge is in reach. Results arrive in `handsOf(character).events` (`caught` / `catchMissed` / `gripBroken`).
`falls/` was not edited.

## Parameters (defaults)

| | value | why |
|---|---|---|
| grip strength / endurance / recovery / filter | 600 N / 40 s / 20 s / 50 ms | 0.8 W fresh; a single solver spike does not open the hand |
| holdTone / reachTone / catch ease | 0.9 / 2.5 / 1.5 s | compliant hang; stiff fast catch easing to compliant |
| edge joint | point on the axis | a two-hand hinge closed loop squeezed ±300 N sideways and loaded shoulders 2.3° into limits; point: 26 N, 0.1° |
| holdRelax | 0 | a leaky hold (0.8 s) let the shoulders drift 5.7° past limits |
| hold wrist tone floor / neutral | 3 / 0.5 ledges, 0 bars | neutral wrist on a bar pulled the grip past strength in 0.7 s |
| brace tone / wrist / damping / push | 0.7 / 2 / 1.6 / 0.08 m | yielding arm, stiff flat hand |
| brace approach speed / palm tilt / minReach | 2.5 m/s / 35° / 0.4 arm | without them the hand hit the wall at 6 m/s and the wrist went 6–14° past its limits |
| catchSlack | 0.9 m | at 0.2 and 0.6 the trigger came too late in a 1.5 m crumble |

## Measured results (grab:report, 10 seeds, 1330 runs per body, --jobs 3)

Determinism: 133 seed-1 reruns per body, 0 hash mismatches on both bodies. No NaN. No grip step over capacity: the largest
judged load/capacity on a surviving step is 1.000.

| | 19 parts | 21 parts (RAGDOM_SPINE=4) |
|---|---|---|
| all checks | 1324/1330 | 1325/1330 |
| grab grid (18 knob positions × 2 hands + 1 kg prop per hand = 38 scenarios) | 380/380 attached, mean 0.53 s, all standing | 380/380, 0.53 s |
| hang strong (1.2 W/hand, T 40 s) | 10/10 held 6 s under full load | 10/10 |
| hang endure (0.8 W, T 5 s): release vs prediction | 10/10, mean abs err 0.024 s | 10/10, 0.018 s |
| hang weak (0.4 W) | 10/10 released while lowering | 10/10 |
| hang wounded (condition 0.55) | 10/10, err 0.089 s | 10/10, 0.086 s |
| brace recovered off / on / on+hook | 144 / 163 / 165 of 270 (53 / 60 / 61 %) | 151 / 163 / 166 (56 / 60 / 61 %) |
| — 40 N·s | 80 / 91 / 92 % | 77 / 89 / 91 % |
| — 60 N·s | 51 / 49 / 51 % | 60 / 50 / 50 % |
| — 75 N·s | 29 / 41 / 40 % | 31 / 42 / 43 % |
| ledge stumble off a dry 1.5 m edge (back/side, 30/45 N·s), catch on | 0/80 caught | 0/80 |
| ledge crumble (floor gives way 0.45 m before a lip), catch on | 10/10 caught, held 1.5 s mean, peak pelvis fall speed 3.8 vs 5.1 m/s off | 10/10, 2.2 s, 3.7 vs ~5 |
| shoulder / elbow load (50 ms low-pass) | 1.96 W / 1.90 W (bound 3 W) | 1.98 / 1.86 |
| grip drift | 6 mm | 7 mm |
| joint limit, standing families | 4.96° | 5.11° (one brace seed, wrist) |
| joint limit while holding a ledge | 7.6° (6 of 10 runs > 5°) | 8.3° (3 of 10) |

## Honest limits

- **Brace.** It helps at 40 and 75 N·s. At 60 N·s it is neutral to slightly worse.
  - The remaining losses are mostly `bodyBalanceB` itself declaring `balanceLost` (chest or head contact with a 0.4 m wall,
    foot roll).
  - The balancer has no notion of a hand support. No balancer parameter was changed.
  - One brace seed on the 21-part body violates the wrist limit by 0.11° (5.11°).
- **Ledge from a stumble.** The 0/80 is physics, not a missed trigger: pushed off a dry edge, the body topples away. When
  the shoulders pass the lip they are more than 1.1 m from it (arm 0.69 m).
- **Crumble catch.** It catches every time and slows the fall (peak pelvis speed −25 %). It does not hang for long:
  - one hand usually breaks within 0.5 s;
  - the single hand then carries about 1.5 W, above its 1.5 W capacity once fatigue counts.
  - The wrist goes 6–8° past its limits under the catch load: the rigid hand capsule lies flat on the ledge top, and the
    deviation and flexion limits are both reached.
  - These are the judge's failing checks, reported as failures. The threshold was not loosened.
- **Bar visuals.** The hand capsule sits next to the bar, not wrapped around it (the IK's wrist range does not give the
  requested palm). The load path is right; the drawn fingers are approximate.
- **Prediction scope.** The hang-release prediction is checked only for loads applied after the support is gone, using the
  mean measured load. The release instants include the 50 ms filter.

## Playground

The panel row has a **Hands** select (off / brace on walls / grab-catch) and a **Prop** select (none / wall 0.55 m / bar at
2 m), both live and remembered (`sandbox/src/handsPanel.ts`, 8 lines in `main.ts`).
- Finger segments are drawn as five two-segment lines per hand in the shapes style. The skins have no finger bones.
- A world reset releases the grips first.
- Verified with `npm run build:sandbox` and headless renders of the same `HandsPlay` code. No dev server was started.
  - Brace: both hands flat on the wall at chest height, fingers splayed.
  - Bar: the body hanging, both hands at the bar with curled fingers.
