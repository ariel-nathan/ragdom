# External skeleton pose and contacts between characters: notes

Two integration gaps of animated locomotion ([ANIMATED-LOCOMOTION-NOTES.md](ANIMATED-LOCOMOTION-NOTES.md)):

1. A host that animates its own skeleton had to write its own `GaitPoseSource` (frames, rest orientations, prediction,
   pauses, teleports, foot planting fighting the host's legs). `createExternalPoseSource` does that.
2. Two animated characters touching each other ended with both on the floor, or one shoved away at several m/s.
   `shadowContacts` (default `'pair'`), `AnimatedLocomotion.ignoreContacts` and the opt-in `bumpSpeed` control it.

Everything here is off unless a host constructs an `AnimatedLocomotion`. No existing judge or harness scenario has two
characters or a dynamic prop near an animated one, so the new default policy changes no judged run (the regression runs
below confirm it).

Code: `src/behaviours/library/locomotion/animated/externalPose.ts` (new), `gaitSource.ts` (contract docs, optional
`anchor`, `plantFeet`, `takeDiscontinuity`), `animPose.ts` (absolute anchor, follow mode, `shift`),
`animatedLocomotion.ts` (policy, pair filter, discontinuities), `params.ts` (`bumpSpeed`, `shadowBumpSpeed`). Tests:
`tests/behaviours/externalPose.test.ts`, `tests/integration/world/externalPose.real.test.ts`,
`tests/integration/world/shadowContacts.real.test.ts`. Dev probes: `scripts/dev/external-pose-table.ts`,
`scripts/dev/shadow-contacts.ts`.

## The GaitPoseSource / GaitSample contract (summary)

The full field-by-field contract is the doc comment of `src/behaviours/library/locomotion/gaitSource.ts`. In short:

- **Heading frame**: x = character's left, y = up, z = forward; heading 0 faces world +Z, positive turns toward +X;
  world = R_y(heading) · local. Metres, radians, seconds, m/s, rad/s; quaternions (x, y, z, w).
- **pose** (4 per joint): the joint rotation D_j in ragdom's convention R_child = R_parent · R0_parent⁻¹ · D_j · R0_child
  (R0 = rest part rotation; equivalently, with rest-relative world rotations W = R · R0⁻¹, D_j = W_parent⁻¹ · W_child).
  Identity = the rest pose. **weight** per joint: 0 = the solver uses identity for that joint.
- **pelvisRotation**: the pelvis' absolute rotation (R0 included) in the heading frame.
- **pelvisPosition** (optional): pelvis centre of mass in the heading frame relative to the root on the ground; y is
  the height above the ground point the solver probes (or above `anchor`'s y when given). NaN = not given.
- **anchor** (optional, new): world x, ground y, world z, heading. When x is a number the root is SET there every step
  (no integration of rootVelocity); NaN = not given (the root integrates rootVelocity / yawRate as before).
- **rootVelocity** (heading frame) and **yawRate**: what the root moves by when there is no anchor; also the velocity
  the body has when it is handed to physics.
- **contact** [left, right]: 1 = the foot is meant to be down. With planting (the default for ragdom's own gaits) a foot
  is planted when its flag is 1 and the clip's lowest sole corner is within 8 mm of the ground; a released foot is not
  re-planted until its flag drops to 0 and rises again.
- **plantFeet** (source property, new): `false` = the animated mode does no planting and no leg IK; the body is the
  source's pose (the external source's default). **takeDiscontinuity()** (new): true once after a jump; the animated mode
  then places the body (no velocity across the jump).

## External pose source

```ts
const src = createExternalPoseSource(character.rig, {
  clock: world,                   // required: the step being prepared ends at world.time + FIXED_DT
  boneRest?: quat | 'rig' | { [part]: quat },   // the host bone's world rotation in ragdom's rest pose at heading 0
  pelvisAnchor?: 'hips' | 'com' | offset,       // what setPelvisPosition gives (default the hip joints' midpoint)
  derive?: { [part]: { between: [a, b], t } | { copy: part } | 'parent' },
  plantFeet?: false, maxPredict?: 0.1, maxGap?: 0.25, minSpan?: 0.012, teleportSpeed?: 25, contactHeight?: 0.03,
});
const anim = new AnimatedLocomotion(world, character, { source: src });
anim.enable();
// per rendered frame, after the host animated its skeleton for the time it will draw:
src.setRotation('thigh_l', boneWorldQuat);   // for each bone that stands for a ragdom part (name or index)
src.setPelvisPosition(x, y, z);              // host coordinates
src.setHeading(h); src.setFootContact(l, r); // optional
src.commit(renderTime);                      // world.time's clock
// floating origin / respawn:
src.rebase(dx, dy, dz);                      // the host's origin moved: a point is now given at p − d
src.teleport();                              // the next frame is a jump
// per physics step: world.step(); anim.update();
```

Exported from `src/behaviours/library/locomotion/animated/index.ts` (`createExternalPoseSource`, `ExternalPoseSource`,
`ExternalPoseOptions`, `DeriveRule`). Not added to `src/index.ts` (the package bundle is owned elsewhere; a one-line
export there makes it public in the bundle).

**Rest mapping.** The host's bone rotation Q is mapped to the rest-relative W = Q · boneRest⁻¹. `boneRest` is what the
host's bone reports when the character stands in ragdom's rest pose (upright, arms hanging, facing +Z): one quaternion
for all bones (a skeleton whose bones rest turned 180° about Y passes that one rotation), per part, or `'rig'` (the host
passes ragdom's own part rotations, e.g. read back from `readStates`). Tested: the same pose given with a global and a
per-part 180° rest gives the same shadow to 1e-5 rad.

**Derived parts** (when the host does not set them in a frame; `derive` overrides per part):
trunk-chain parts between two given chain parts are slerped between the nearest given ones at the chain fraction (19
parts with pelvis, spine_upper, head given: spine_lower at 1/2, neck at 1/2; 21 parts: lumbar / lower / thoracic at
1/4, 2/4, 3/4); everything else takes its parent's rest-relative rotation (joint at identity: clavicles move with the
chest, a missing hand is straight). The rules are recomputed only when the set of given parts changes. Only the pelvis
rotation and (once) the pelvis position are required.

**Prediction.** The step being prepared ends at clock.time + FIXED_DT. Each part's W is extrapolated by slerp from the
newest frame and the newest frame at least `minSpan` older (constant angular velocity about a fixed world axis: exact
for that motion, tested to 1e-4 rad at 30, 60 and 144 Hz), the pelvis linearly, at most `maxPredict` ahead; a host
ahead of physics is interpolated back. A pause (frames more than `maxGap` apart, or a step more than `maxGap` after the
newest frame) holds the newest frame. Heading: the host's, extrapolated with its rate, or the predicted pelvis' yaw.
rootVelocity / yawRate are differentiated from the same two frames.

**Teleport / rebase.** `rebase(d)` shifts the host's coordinates; the history is kept in physics coordinates, so
nothing moves (tested: 1000 m re-centre, no velocity change). `teleport()` or a pelvis jump faster than `teleportSpeed`
starts a new epoch: frames before it are not differentiated against, the animated mode places the body at the new
pose (`takeDiscontinuity`, `AnimPoseSolver.shift`), and until the second frame after the jump the pelvis velocity from
before the jump carries on (measured: without it the step after the jump moved the shadow 5 cm at once, 3 m/s for one
step; with it the shadow's pelvis never exceeds 1.6 m/s while walking at 1.0 m/s through a rebase and a 6 m teleport).

**plantFeet: false** (default): the solver's follow mode: root at the anchor, every joint from the sample, no planting,
no IK, no stagger offset. `true`: ragdom plants the feet and solves the legs (the legs then leave the host pose; see the
table).

**Allocation.** No array per part or per frame; the history is a 16-frame ring. A few tens of bytes per frame remain
(doubles V8 boxes at call boundaries): measured 25-60 B per commit + sample, test bound 160 B (one array per part would be
over 700 B). The animated-locomotion step allocation test (< 2 kB per step) still passes.

### Measured: shadow vs host part positions

Synthetic host (`tests/behaviours/externalHost.ts`): ragdom's clip gait played by a "host" that integrates its own root,
recorded at 1440 Hz, rendered at 30 / 60 / 144 Hz, pushed with `boneRest: 'rig'`, `pelvisAnchor: 'com'`. Error = the
largest distance of any part's centre of mass from the host's at the end of every 60 Hz step in animated mode (cm;
mean / p95 / max over the window). Standing 1.0-2.4 s, walking 1.4 m/s 4.5-7 s, walking while turning 0.4 rad/s 7.5-10 s.
"step, then push": the usual game loop (physics stepped up to the frame's time, then the skeleton animated and pushed),
so a step is predicted from a frame up to two host frames old; "push, then step": the host pushes the frame before
stepping. `npx tsx scripts/dev/external-pose-table.ts`.

| body | host Hz | loop order | plantFeet | standing | walking | walking + turning |
|---|---|---|---|---|---|---|
| 19 | 30 | step, then push | false | 0.09 / 0.16 / 0.18 | 4.92 / 9.11 / 10.60 | 5.00 / 9.54 / 10.72 |
| 19 | 30 | step, then push | true | 2.46 / 2.46 / 2.46 | 4.68 / 9.11 / 10.60 | 4.99 / 9.93 / 10.72 |
| 19 | 30 | push, then step | false | 0.02 / 0.04 / 0.05 | 0.69 / 2.06 / 2.61 | 0.72 / 2.23 / 2.61 |
| 19 | 60 | step, then push | false | 0.05 / 0.08 / 0.10 | 2.79 / 4.73 / 5.75 | 2.86 / 4.81 / 5.92 |
| 19 | 60 | step, then push | true | 2.46 / 2.46 / 2.46 | 3.22 / 5.55 / 9.03 | 3.41 / 5.47 / 8.49 |
| 19 | 60 | push, then step | false | 0.03 / 0.04 / 0.05 | 1.00 / 1.91 / 3.04 | 1.03 / 1.92 / 3.23 |
| 19 | 144 | step, then push | false | 0.03 / 0.04 / 0.05 | 1.27 / 2.29 / 2.91 | 1.31 / 2.47 / 3.78 |
| 19 | 144 | step, then push | true | 2.46 / 2.46 / 2.46 | 7.34 / 8.62 / 9.11 | 5.88 / 8.69 / 10.54 |
| 19 | 144 | push, then step | false | 0.02 / 0.04 / 0.05 | 0.77 / 1.71 / 3.11 | 0.77 / 1.60 / 2.64 |
| 21 | 30 | step, then push | false | 0.09 / 0.15 / 0.18 | 4.92 / 9.11 / 10.60 | 5.00 / 9.54 / 10.72 |
| 21 | 60 | step, then push | false | 0.05 / 0.08 / 0.10 | 2.79 / 4.73 / 5.75 | 2.86 / 4.81 / 5.92 |
| 21 | 144 | step, then push | false | 0.02 / 0.04 / 0.05 | 1.27 / 2.29 / 2.91 | 1.31 / 2.47 / 3.78 |

Reading it: the walking error is the feet and hands (the clip's feet reach 5.4 m/s and 3000 m/s² at heel strike);
it is prediction lag, not a frame or convention error (standing is exact to a millimetre, the identity round trip to
1e-5 rad / 1e-5 m). Pushing the frame before stepping cuts it 3-5x at 30 and 60 Hz. With `plantFeet: true` the planted feet and IK
legs leave the host pose by design; the constant 2.46 cm while standing is where the planted pose puts the body
relative to the host's absolute pelvis height (not investigated further: `plantFeet: false` is the default).
With the procedural gait as host (feet up to 8.9 m/s) the 60 Hz "step, then push" error is 3.0 / 7.9 / 14.7 cm.

Unit-level prediction (`externalPose.test.ts`, a thigh swinging ±0.5 rad at 1 Hz on a turning pelvis, the game-loop
order): largest angle error 2.3° / 0.94° / 0.50° at 30 / 60 / 144 Hz (first-order bound 0.5·A·ω²·h·(h + span) = 0.94°
at 60 Hz).

Integration (`externalPose.real.test.ts`): a 30 N·s pelvis hit at 1.4 m/s hands the shadow to physics, it recovers,
blends back and follows the host again (p95 < 9 cm two seconds later); a 6 m teleport places the pelvis within 10 cm
of the host's on the first step.

## Contacts between characters

### Reproduction (before the change: the old behaviour is `shadowContacts: 'wall'`)

`scripts/dev/shadow-contacts.ts`, seed 1, flat ground, default params unless noted. A walks +Z from z = 0, B starts at
z = 4 facing A (lateral offset 0.1 m unless noted). "max v" = largest pelvis speed of a body while physical.

| case | what happened (`'wall'`, the old behaviour) |
|---|---|
| walk 1.4 into walk 1.4, head-on | first touch 2.07 s (hand, limb closing 0.98 m/s); A 'wall' take-over at once, falls 2.13 s; B stays kinematic, shoves A, B 'contact' 2.22 s, falls 2.28 s; max v A 2.64, B 2.47 m/s |
| walk 1.4 past walk 1.4, 0.5 m apart | forearms brush at 3.47 m/s; A 'wall', B 'contact'; both fall |
| run 3.5 into run 3.5 | both take over at 1.80 s (A 'wall', B 'contact'), both fall |
| walk 1.4 into standing animated | B 'wall' (foot) 3.18 s, falls (footRoll); A 'contact' 3.20 s, recovers |
| run 3.5 into standing animated | A 'wall' 2.35 s, B 'contact' 2.42 s, both fall |
| walk 1.4 into standing physical | A 'contact' 3.18 s, recovers, again 6.20 s, falls 7.63 s; B knocked down |
| host-tuned (contactImpulse 45, wallDepth 0.08), walk into walk | A 'wall' 2.20 s; B stays kinematic until 2.53 s and shoves A: **A's pelvis 4.92 m/s** ("goes flying") |
| host-tuned, walk into physical | A never takes over and bulldozes B: **B's pelvis 4.94 m/s**, B falls |

**Why.** A shadow is kinematic: infinite mass in the solver. The backend gives every character its own collision group
and pair filtering exists only inside a group (`setPairCollision`), so two characters always collide. Kinematic bodies
never get contact forces (`setKinematicContacts` only *reports* kinematic-vs-kinematic and kinematic-vs-static
contacts), so two shadows overlapping is reported to both as a wall (a kinematic other body). The first to see it goes
physical ('wall'); the other is still kinematic and, with infinite mass, pushes the now-dynamic body at its own animated
speed until its own trigger fires — immediately with the default contactImpulse (both fall), several steps later with a
higher contactImpulse / wallDepth (the dynamic one is launched at ~5 m/s). A shadow touching a *physical* character sees
a dynamic body and takes over on the contact impulse (mass × closing speed > contactImpulse); raising contactImpulse to
stop slow bumps makes it bulldoze the physical one.

### The controls

- **`shadowContacts`** (constructor option and live property): what a touch from *another animated character's shadow*
  does.
  - `'pair'` (**new default**): a touch never takes over unless the two pelvises close at ≥ `shadowBumpSpeed`
    (default 3 m/s; horizontal, along the line between them; limb speeds are a poor measure: a forearm swinging past
    closes at 3.5 m/s while the bodies pass at 0). When they do, BOTH go physical in the same step (reason
    `'shadow'`), so neither shoves the other with an infinite mass.
  - `'wall'`: the old behaviour (a shadow is a wall).
  - `'ignore'`: shadows never take over because of each other (they still overlap visually).
- **`AnimatedLocomotion.ignoreContacts(world, a, b, ignore = true)`**: per character pair, contacts between `a` and `b`
  never cause a take-over (either is a Character or its id). A world-level registry; no backend change.
  Physical bodies still collide in the solver (the frozen backend has no cross-character pair filter).
- **`bumpSpeed`** (AnimParams, default 0 = off): a contact with a DYNAMIC body (a physical character, a prop) closing
  slower than this never takes over.

Pelvis closing speeds measured: two walkers head-on 2.8 m/s, a runner (3.5) into a standing character 3.5 m/s, two
runners 7 m/s. `shadowBumpSpeed` 3 is between walking and running.

### With `'pair'` (measured, same cases)

| case | `'pair'` |
|---|---|
| walk into walk, walk past, walk into standing animated, host-tuned walk into walk | they touch, no take-over, both stay animated |
| run into run | both 'shadow' at 1.80 s in the same step; both fall; max v 3.14 / 2.61 m/s (no faster than their own run) |
| run into standing animated | both 'shadow' at 2.37 s; both fall; max v 3.53 / 3.14 m/s |
| walk into standing physical (any policy) | unchanged: A 'contact' 3.18 s, recovers, 'contact' 6.20 s, falls 7.63 s |

`'ignore'` and `ignoreContacts`: no take-over in any of the shadow-shadow cases, running included.

### bumpSpeed: why opt-in (default 0)

Against a 40 kg, 0.8 × 1.4 × 0.4 m crate (walking 1.4 m/s): bumpSpeed 0 takes over at the first touch (1.68 s, hand,
1.41 m/s); the walker later falls (tooMuchLean; the crate tips), crate max 2.84 m/s. bumpSpeed 2: the first touch is
ignored, the shadow keeps walking into the crate, takes over at 2.03 s (foot), falls; crate max **4.01 m/s**. A 10 kg
box at foot height is kicked at the swing foot's 6.2 m/s before any take-over can happen (crate 4.85 m/s, either
setting): a kinematic foot's first contact is solved before the take-over decision. Ignoring slow bumps means a shadow
keeps pushing with infinite mass, so it is opt-in; existing judges never touch a dynamic body, so either default would
leave them unchanged.

### Proposal for the frozen backend

A cross-character pair filter (`setGroupPairCollision(groupA, groupB, enabled)` or a per-body "ignore character"
mask) would let a host stop two shadows interpenetrating *visually* too, and let two physical characters be separated
by gameplay. Not done (backend contract frozen).

### Tests

`tests/integration/world/shadowContacts.real.test.ts`: the default is `'pair'`; the `'wall'` reproduction (both take
over and fall); `'pair'` never takes over walking into, past and into a standing character; runners both go physical
in the same step and are not shoved; `'ignore'` and `ignoreContacts` never take over; walking into a physical character
is identical under all three policies; bumpSpeed 2 skips the first crate touch.

## Fixed on the way

- The set of kinematic body ids used to tell a shadow from a dynamic body was module-global: ids from disposed
  instances and other worlds leaked into it (a physical character in a later world could count as a shadow). Now per
  world, per instance.

## Not verified

- A real host engine (only the synthetic host); irregular frame times (tested: fixed 30 / 60 / 144 Hz, pause, restart).
- The host's heading flag (`setHeading`) and foot contact flags in a full-body run (unit-tested only).
- Terrain other than flat for the external source (with `plantFeet: false` the root's y is the host's; there is no
  ground probe, by design).
- Two animated characters on slopes / stairs; more than two characters in one pile-up.
