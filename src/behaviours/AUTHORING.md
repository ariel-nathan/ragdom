# Writing behaviours

A character runs a **stack of layers**. Each layer is one running behaviour
(balance, arms-out reflex, writhe...). Every fixed step the stack updates the
layers bottom-to-top; each writes a `ControlFrame` (`ctx.out`), which is blended
over everything below it. The final frame drives the muscles. Contract:
`src/behaviours/types.ts`; templates: `library/holdPose.ts` (smallest),
`library/relax.ts` (timed, modifies what is below) and `library/limp.ts`.

## The model in one paragraph

Per joint a frame holds a target pose `D_j` (delta quaternion from rest, in the
character's **anatomical axes**: X = its left, Y = up, Z = forward), a
`poseWeight`, a `tone` (stiffness multiple, 0..`TONE_MAX`, 1 = nominal) with
`toneWeight`, a `dampingRatio` (blends with toneWeight), and two multiplicative
scales `toneScale` / `torqueScale`. Blending with `w = layerWeight · weight[j]`:
pose = slerp(below, yours, w), tone = lerp(below, yours, w), scales multiply
(`below · lerp(1, yours, layerWeight)`). `ctx.out` starts every step as "no
influence" (weights 0, scales 1), so **any joint you do not write is left to the
layers below**.

## Poses: use the anatomical form

Write joint targets with **anatomical angles**. The same numbers mean the same
motion on either side, and the signs follow anatomy, not axes:

```ts
// in update (radians); allocation-free with a reused angles object and a joint index:
setJointAngles(rig, out.pose, hipR, KICK);          // const KICK = { flexion: 1.0, abduction: 0.1 }
getJointAngles(rig, ctx.below.pose, hipR, angles);  // read back (radians)
// at creation (degrees); symmetric keys set both sides with the same angles:
const guard = definePose(rig, { shoulder: { flexion: 60, abduction: 20 }, elbow: { flexion: 110 } });
```

| joint | DOFs (positive direction) |
|---|---|
| hip, shoulder | `flexion` (limb forward), `abduction` (out to the side), `rotation` (internal) |
| knee, elbow | `flexion` |
| ankle | `dorsiflexion` (toes up), `inversion` (sole turns in), `rotation` (toes in) |
| wrist | `flexion` (toward the palm), `radialDeviation` (toward the thumb), `pronation` |
| clavicle | `elevation` (shrug), `protraction` (shoulder forward), `rotation` |
| lumbar, thoracic, neck, head | `flexion` (forward bend), `lateralBend` and `rotation` toward the **character's left** (+X); negative = right |

- Omitted DOFs are 0: `setJointAngles` sets the whole joint.
- Misspelt or foreign DOFs are compile errors for literal joint names, for
  example `{ flexon: 1 }` or a knee `abduction`. Otherwise they throw at runtime.
- `setJointAngles` clamps into the **physics** limits by default and returns the
  correction, as does `clampPoseToLimits`. These limits are the same model the
  Jolt constraints enforce, so a clamped pose shows ~0 limit violation.
- The reachable set is smaller than the definition's per-axis ranges, because
  the swing ranges are centred first. For example, the shoulder reaches only
  about 107° of pure flexion. Going overhead needs internal rotation, as in
  `POSE_SPECS.armsOverhead`. Use `clampJointToLimits`, or the return value, to
  check.
- The mapping from DOF to definition axis and sign is derived from the rig with
  forward kinematics, and left/right mirror consistency is validated when the
  stack is created. `describeAnatomy(rig)` prints the mapping.
- Hot paths: resolve joint indices in `create`, and reuse one angles object per
  call site. If a call site sees many differently-shaped objects, V8 property
  access becomes megamorphic and boxes the numbers, about 70 B per call.

The raw functions `setSwingTwist`, `getSwingTwist`, `setHingeAngle`,
`setAxisAngle` and `setQuat` are **low-level**. Their angles are signed about
the definition's axes, and the right side's are mirrored, so the right hip's
flexion is `swing1 > 0` while the left's is `swing1 < 0`. Use them only for rigs
without anatomical joint names, or for directions computed in joint axes.

## The context

| field | meaning |
|---|---|
| `ctx.rig` | `RigInfo`: joint/part names, regions, rest data, `jointIndex('knee_l')` |
| `ctx.sensors` | `SensorFrame` (COM, capture point, contacts, posture, part states...) |
| `ctx.world` | `raycast` / `sphereCast` |
| `ctx.rng` | your layer's private deterministic stream (never use `Math.random`) |
| `ctx.time`, `ctx.dt` | sim time and fixed step (s) |
| `ctx.elapsed` | time since your layer started, at the END of this step: 0 in `onStart`, `dt` in the first `update` |
| `ctx.below` | everything under you, already blended this step (read only, valid only during the call) |
| `ctx.out` | what you write |
| `ctx.emit(type, data?)` | report something (`'grabbed'`, `'gaveUp'`...) |

Lifecycle: `create(params, rig)` runs inside `stack.start()` (allocate here).
`onStart(ctx)` runs on the first update, then `update(ctx)` every step and must
return `'running' | 'succeeded' | 'failed'`. On success/failure your last output
is held while the layer fades out (you are not updated again) and then removed.
`onStop(ctx)` runs exactly once if `onStart` ran. If you throw, your layer is
failed and removed (an `error` event carries the message); others carry on.

## Rules

1. **Deterministic.** Same inputs → same outputs. Randomness only from `ctx.rng`
   (fork it, `ctx.rng.fork(1)`, for separate noise channels in `onStart`). No
   wall-clock time, no global mutable state shared between instances.
2. **Allocation-free `update`.** Allocate arrays, smoothers and poses in
   `create`/`onStart`; reuse them. No `new`, no array/object literals, no
   closures, no `[...]`, `map`, string building in `update`. Use constant data
   objects for `emit`. Hidden allocations to avoid in `update`:
   - `arr.subarray(a, b)` creates a new view on every call. Make the views once, in `create`.
   - A `let x = 0` captured by your closure and written every step is re-boxed on
     each write. Keep per-step scalars in a `Float64Array` (`S[0] = S[0]! + dt`).
   - `setJointAngles` (object form) reads keys dynamically. Several angle-object
     shapes through it go megamorphic and box every number (kilobytes per step).
     On hot paths use `setJointDofs(rig, pose, j, dofs)` with a `Float64Array` in
     `jointDofs` order.
   - V8 boxes a double (16 B) that is returned from, or computed and passed to, a
     helper it does not inline. Hot helpers therefore come in void `...Into` forms
     that leave results in arrays: `writeJointDofs` (clamp correction left in
     `CLAMP_OUT[0]`), `solveArmIKInto` (residual in `result.residual`),
     `clampJointInto`. Smoothers take their input through a field
     (`smoother.target = x; smoother.advance(dt)`; `noise.step(dt); noise.value`).
     The wrappers that return numbers (`setJointDofs`, `solveArmIK`, `update(x, dt)`)
     remain for use off the hot path.
   - Initialise numeric class fields with a double (`value = 0.5`, then reset them),
     keep per-instance numeric constants at module scope or in a typed array, and
     prefer branch-free `Math.min/max` clamps to rarely taken branches. Closures
     created per instance share optimised code once a second character exists and
     lose constant folding, and a cold branch that deoptimises boxes every double
     until re-optimised. A class with methods (see `headLook`) avoids the first problem.
     A behaviour started after an earlier instance ran can also run a per-instance
     helper closure unoptimised for a long time: the first instance's compiled code
     is tied to its own context, and a helper that runs little bytecode per call
     re-tiers only after tens of thousands of updates, boxing every number until
     then (armReach's trunk target: ~0.6 kB per update). Put such helpers at module
     scope, passing objects and integers (see `trunkTargetInto` in `armReach`).
     Measure it with a second instance after the first has run a few thousand
     updates. Check that `update` still inlines what it did before: each small
     helper inlined into a large `update` uses TurboFan's inlining budget and can
     push out another one that then boxes its double arguments. Better still, give
     shared helpers no double arguments at all: `rateLimitJoint` takes its step in a
     `Float64Array` slot, so it costs nothing whether it is inlined or not.
   - Do not read imported numeric constants in hot code: under module runners that
     wrap imports in getters (vitest) each read is a call whose result is boxed.
     Copy them to a module-local `const`.
   - Budget: < 16 B per update per behaviour in steady state, framework included.
     `tests/behaviours/upperBody.test.ts` measures it with the sampling heap profiler,
     on a second instance with freshly loaded modules.
3. **Only touch the joints you are about.** Write weights only for your joints;
   leave the rest at weight 0. The caller can further restrict you with
   `regions`; outside them your writes are discarded.
4. **Modify, don't replace, when you can.** Reading `ctx.below` and writing a
   variation (e.g. `relax` scales the tone below; a flinch adds a rotation on top
   of `below.pose[j]`) composes with whatever else is running. Writing absolute
   targets with weight 1 overrides everything under you.
5. **Weights and priorities.** Higher `priority` layers blend later and win.
   Use per-joint weights < 1 for partial influence and `toneWeight` separately
   from `poseWeight` (e.g. stiffen without moving). The stack fades your whole
   layer in/out (smoothstep, defaults 0.15 s / 0.25 s): don't fade yourself.
   That fade blends your last frame into the frame below at the caller's rate: an
   arm held far from where the layers below put it swings there at up to 6.5 m/s
   (hand) in a 0.3 s fade. A behaviour that holds a limb away from rest should end
   itself by easing its commands into `ctx.below` before it succeeds: see
   `armReach's` release (`release` / `finishOnReach`): lift off the body, minimum-jerk
   ease bounded by hand speed, tone first, short leashes; over a limp layer only the
   tone ramps out.
   Its limit is on what the release adds: a hand at most 0.5 m/s (relative to the
   chest) when the release starts stays ≤ 2.5 m/s; a hand already moving faster
   (the reach still under way) must not be sped up, peak ≤ start speed + 0.5 m/s,
   the start being when the release's own commands begin to act
   (`tests/integration/behaviours/reachTable.real.test.ts`, checkRelease).
6. **Assists sparingly.** `ctx.out.assists.addForce(part, f, point?)` /
   `addTorque` are recorded, non-physical help (scaled by layer weight). Use
   them only where muscles cannot do the job (e.g. a fading lift during a
   get-up) and fade them out. Capacity is limited (default 32 per layer);
   overflow is dropped and reported as `assistOverflow`.
7. **Units & signs.** Pose helpers take radians, and `definePose` specs take
   degrees. Use anatomical angles, which are side-safe (see above). The raw
   swing/twist angles flip sign on the right side.

## Live parameters

`stack.start()` returns a handle with `setParams(partial)`. It is validated and
clamped exactly like `start`: unknown keys throw, and out-of-range numbers are
clamped (with a `paramClamped` event, or a throw with `strictParams`).

- The `params` object your `create` receives is **live**. It is the same object for
  the layer's whole life, and the stack writes new values into it. Code that reads
  `params.x` in `update` sees changes with no extra work.
- If you derive state from params (resolved indices, smoother times, a re-trigger),
  implement `onParams(params)`. It is called once, before the next `update` after
  one or more `setParams` calls. A throw there fails the layer like any other hook.
- Do not keep copies of param values in closure variables unless you refresh them in
  `onParams`.
- Do not replan expensive work on every `setParams`. A UI slider or a moving target
  may call it every frame. For example, `armReach` replans only when *what* is
  reached changes; a moved point just moves the end of the current path.

## Layer conventions: priority bands and condition layers

Use the exported `PRIORITY` bands for `LayerOptions.priority` (higher blends later and wins):

| band | value | examples |
| --- | --- | --- |
| `condition` | -100 | persistent state of the body: injuries, fatigue, drunkenness. Usually modifiers (tone/torque scales, `toneWeight` only) that everything above inherits |
| `locomotion` / `balance` | 0 | `bodyBalance`, gaits |
| `idle` | 5 | `breathe` (additive) |
| `upperBody`, `upperBodyHigh` | 10-20 | `armsCounterbalance` (10-12), `headLook` (15), `armReach` (15-20) |
| `reaction`, `reactionHigh` | 30-40 | `flinch`, hit reactions |
| `override` | 100 | `limp`, death |

**Condition layers** sit at the bottom so that every behaviour inherits them. They
should modify rather than replace. Scale tone or torque, or add a small additive
offset to `below.pose`, with `poseWeight` 0 or an additive write. That way the
behaviours above can still pose the joints, and a wounded arm is weaker and
droops a little whatever drives it. Run one condition layer per condition, so
they can be removed independently.

**Events carry their layer.** Every `BehaviourEvent` has `layer` (the
`LayerHandle.id` of the emitting layer), so two instances of the same behaviour
can be told apart.

## Toolbox (all exported from `src/behaviours/index.ts`)

- Params: `defineBehaviour` (full type inference from the `params` block),
  `describeBehaviour`. Unknown params throw; out-of-range numbers are clamped
  with a `paramClamped` event (or throw with `strictParams`).
- Poses:
  - anatomical: `setJointAngles`, `getJointAngles`, `jointDofs`, `describeAnatomy`;
  - `definePose` + `POSE_SPECS`;
  - `aimSegment`, which points a limb along a direction with minimal twist;
  - `clampJointToLimits`, `clampPoseToLimits`;
  - `blendPoses`, `mirrorPose`, `poseDistance`;
  - `forwardKinematics`, `jointWorldPosition`;
  - low-level: `setSwingTwist`, `setHingeAngle`, `setAxisAngle`, `setQuat`;
  - `setJointDofs`: positional, allocation-free form of `setJointAngles`. Anatomy
    classes come from the rig's `jointAnatomy` metadata when present, otherwise
    from joint names.
- Body frames (`bodyFrame.ts`): `partPointToWorld` (a point given in a part's rest
  axes: X left, Y up, Z forward), `worldToPartRest` / `partRestToWorld`, and
  direction versions. Use them to plan in the chest's frame so plans ride along
  with body sway.
- Arm IK (`ik/arm.ts`):
  - `solveArmIK(rig, side, states, target, pose, options, result)` solves the
    clavicle, shoulder, elbow and wrist so the palm point reaches a world point;
  - options: palm normal and fingers, elbow `swivel`, clavicle share, joint-limit
    clamping, and keeping the arm out of the trunk (swivel search);
  - the result holds the residual, inRange, clamp correction, swivel, penetration,
    and the hand, elbow and shoulder positions;
  - also `solveArmIKInto` (void, allocation-free), `canReach`, `handPoint`,
    `palmNormal`, `armChain`.
- Joint limits: one source of truth, `src/rig/limits.ts`. The physics joints and
  every clamp here use it; `tests/behaviours/limitAgreement.test.ts` and
  `tests/integration/behaviours/limitBoundary.real.test.ts` check the agreement.
- Body surface (`bodySurface.ts`): `BODY_SITES` / `BODY_SITE_NAMES` are named points
  on the body (head_front, face, chest_l, lower_back, kidney_r, forearm_l,
  thigh_inner_r, shin_l, foot_r, ...). `projectToSurface` projects a direction from a
  part's COM onto its collision shape and gives the outward normal; `surfaceDistance`
  is the signed distance of a world point to a part's surface.
- Library:
  - `holdPose`, `createHoldPose`;
  - `relax`, which removes a fraction of the tone and fades back;
  - `limp`, which takes tone to 0 on the layer's `regions`, at once or over
    `rampTime`, and persists. Start it with `{ fadeIn: 0 }` for an instant switch.
  - upper body. Each file's header documents its params, events, regions and
    recommended priority:
    - `headLook`: gaze at a point or direction, live. The yaw is split over the
      thoracic spine, neck and head, up to ±113° (cervical 80° + thoracic 33°,
      `HEAD_LOOK_LIMITS`);
    - `armReach`: hand to a world point, a named `site` or a point on a part. It
      routes round the trunk (and the head, neck and a drawn-up leg), approaches
      along the surface normal, then presses with the palm or the finger pads
      (`contact`; sites may choose). The whole arm (clavicle to wrist) comes from a
      numerical solver that keeps it inside the joint limits and out of the body
      (`ik/armSolver.ts`), with trunk assistance (`trunk`) and closed-loop
      correction on the measured hand. When the target is on the other arm, that
      arm comes forward to meet the hand. Leg targets: with `cooperate` (default)
      an unloaded leg is drawn toward the hand first (hip, knee, ankle, pose weight
      `legWeight`); a loaded leg (foot sensor contact and load) moves only with
      `legs: true`, and below the knee it is declined at once (`assistNeeded`).
      Standing on a balance layer, the trunk lean is scaled down as the stability
      margin shrinks, so the reach does not push the balancer into a step. `hand: 'auto'`
      picks the sensible hand and falls back to the other when the first is
      blocked. Events: `reached`, `unreachable`, `lost`, and `assistNeeded`
      {hand, residual, leg, hipFlexion, kneeFlexion} when the legs are needed but
      may not move;
    - `flinch`: protective reaction, with per-joint latencies (neck first, arms
      later) and minimum-jerk profiles at human peak speeds (sources in the file
      header);
    - `armsCounterbalance`: arms windmill against a fall, with capped joint speeds
      and accelerations and a 0.1 s reaction latency;
    - `breathe`: idle breathing.
  - `LIBRARY`: an array of every library definition, for tools such as the sandbox panel.
- Signals: `SpringSmoother(3)`, `LowPass`, `Envelope` (attack-hold-release),
  `Timer`, `Hysteresis`, `SmoothNoise` (seeded sway/tremor).
- Events: built-ins are `started`, `finished` {status}, `removed`, `error`
  {message}, `paramClamped`, `assistOverflow`; add your own with `ctx.emit`.

## Complete example: a startle flinch

```ts
import { defineBehaviour, Envelope, setJointAngles, TONE_MAX } from '../index.js';

const FLINCHED = Object.freeze({ startled: true });
const TUCK = Object.freeze({ flexion: 0.35 }); // chin down (rad)
const SHRUG = Object.freeze({ elevation: 0.2 }); // the same numbers on both sides

export const flinch = defineBehaviour({
  id: 'flinch',
  doc: 'Hunch the shoulders and stiffen the trunk briefly, then succeed.',
  params: {
    strength: { default: 1, min: 0, max: 1, doc: 'Overall magnitude.' },
    duration: { default: 0.6, min: 0.1, max: 3, unit: 's', doc: 'Total time.' },
  },
  create(params, rig) {
    const neck = rig.jointIndex('neck');
    const clavL = rig.jointIndex('clavicle_l'), clavR = rig.jointIndex('clavicle_r');
    const spine = Int32Array.of(rig.jointIndex('lumbar'), rig.jointIndex('thoracic'));
    const env = new Envelope(0.08, params.duration * 0.3, params.duration * 0.6);
    return {
      onStart(ctx) {
        env.trigger(params.strength);
        ctx.emit('flinch', FLINCHED);
      },
      update(ctx) {
        const a = env.update(ctx.dt);
        const out = ctx.out;
        // neck: tuck the chin; the envelope is also the weight, so it eases in and out
        setJointAngles(rig, out.pose, neck, TUCK);
        out.poseWeight[neck] = a;
        // shoulders: shrug (side-safe: no sign flip for the right)
        setJointAngles(rig, out.pose, clavL, SHRUG);
        setJointAngles(rig, out.pose, clavR, SHRUG);
        out.poseWeight[clavL] = a;
        out.poseWeight[clavR] = a;
        // stiffen the spine RELATIVE to what is below (modify, don't replace)
        for (let i = 0; i < spine.length; i++) {
          const j = spine[i]!;
          out.tone[j] = Math.min(TONE_MAX, ctx.below.tone[j]! * (1 + a));
          out.toneWeight[j] = 1;
        }
        return env.active ? 'running' : 'succeeded';
      },
    };
  },
});
// stack.start(flinch, { strength: 0.8 }, { priority: 5, regions: ['spine', 'neck', 'arm_l', 'arm_r'] });
```

## Testing your behaviour

Unit tests:
1. Use `tests/behaviours/fixtures.ts`: `buildRig()` (the real humanoid
   RigInfo), `neutralSensors(rig)` and `noWorld`.
2. Create a stack with `createBehaviourStack(rig, createRng(1))`, `start` the
   behaviour, then call `update` N times.
3. Assert on the returned frame and `stack.events`.

On real physics, follow `tests/integration/behaviours/*.real.test.ts`:
1. Create a world with `createWorld`.
2. Call `spawnCharacter` and `character.behaviours.start(...)`.
3. Call `world.step()`.
4. Compare the result with `forwardKinematics` or `diagnostics()`.
