# Architecture

How ragdom is put together, as it is in the code at this commit. This is the map; the per-feature notes
(`docs/*-NOTES.md`) hold the design reasoning and the measurements, and [API.md](API.md) the public surface.

## The idea in one paragraph

A character is a tree of rigid bodies (a ragdoll) connected by motorised joints. Every fixed step the character
**senses** its own state, a stack of **behaviours** decides what every joint should do, the **muscles** turn that into
joint targets and drive gains, and the **physics backend** (Jolt) integrates. There is no animation playing the body
unless a behaviour asks for it; even then (animated walking, get-up) it is a target the muscles chase, or a kinematic
override that physics can take back at any step.

## Conventions

Defined in `src/core/types.ts` and relied on everywhere.

- SI units: metres, kilograms, seconds, radians, newtons, N·m, N·s. Right-handed, **Y up**, gravity `(0, -9.81, 0)`.
- A character at heading 0 stands on y = 0 and **faces +Z with its LEFT side toward +X**. These are the character's
  "anatomical axes".
- Quaternions are `(x, y, z, w)`, unit length.
- Fixed step: `FIXED_DT = 1/60` s. Simulation time is `stepCount * FIXED_DT`; wall-clock time is never read by the
  simulation.
- Hot paths do not allocate: per-step data lives in preallocated typed arrays.

## The step

`World.step()` in `src/world/createWorld.ts`. For every character, in spawn order:

```
1. sensors     backend.readStates + this step's contacts -> sensorSystem.update      -> SensorFrame
2. behaviours  behaviours.update(sensorFrame, ...)                                    -> ControlFrame
3. muscles     muscles.apply(controlFrame, ...): joint targets, drives, assists       -> backend
then, once for the world: the quality policy may raise the substep count; backend.step(dt)
```

- **Sensors are one step behind.** They run on the states read before the physics step, so after `world.step()` a
  character's `SensorFrame` describes the state at `world.time - dt`.
- **Host objects run around the step.** Things that are not layers of the stack (the injury director, animated
  locomotion, animated get-up, hands) are objects the host calls: `world.step(); director.update(); anim.update()`. The
  Three.js binding's `RagdomSim.update(dt)` does this for you: pre-step hooks (sustained forces, walking commands),
  `world.step()`, post-step hooks (injury director, walking, get-up, events, falls).
- **Substeps.** Each step is `max(base, the largest ControlFrame.minSubsteps of any character, the quality policy's
  boost)` physics substeps. The policy (`QualityPolicyOptions`) boosts the count for a few steps around impulses, fast
  parts and imminent impacts. Behaviours may also ask for more velocity iterations (`minVelocityIterations`).
- `world.timings` reports milliseconds per phase (sensors, behaviours, muscles, physics) and the substeps used.

## Modules

| Path | Role |
|---|---|
| `src/core` | Frozen primitives: vector and quaternion maths (`math.ts`), the seeded RNG (`rng.ts`, `Rng.fork(salt)`), shared types and constants (`types.ts`). |
| `src/rig` | The body: `HUMANOID` (21 parts, 20 joints: `splitSpine` in `variants.ts` applied to the two-segment table in `humanoidBase.ts`, which is internal), the trunk helpers of the split spine (`variants.ts`), `buildRig`, `RigInfo` (index-based tables the hot code uses), joint limits (`limits.ts`, the single source of truth for the physics joints and every clamp), inertia. |
| `src/backend` | `PhysicsBackend` (`types.ts`): the minimum a motor-driven articulated character needs. Handles are small integers; methods take `out` arrays. `src/backend/jolt` is the only implementation (WebAssembly, loaded lazily by `loader.ts`). Everything above it is engine-agnostic. |
| `src/sensors` | `createSensorSystem`: states + contacts + ground probes to a `SensorFrame` (centre of mass, capture point, support polygon, stability margin, per-foot contact and load, posture class, part states). Pure maths, no physics-engine access; thresholds in `config.ts`. |
| `src/behaviours` | The behaviour stack (`stack.ts`), the `ControlFrame` and behaviour contract (`types.ts`), pose helpers (anatomical joint angles, forward kinematics, IK in `ik/`), signal helpers (`signals.ts`), and `library/` with every shipped behaviour (below). Authoring guide: [`src/behaviours/AUTHORING.md`](../src/behaviours/AUTHORING.md). |
| `src/muscles` | `createMuscleSystem`: turns the blended `ControlFrame` into backend joint targets, drive gains (PD, `tone`), passive friction and damping, end-range tissue torque, gravity compensation, inertia-scaled gains, and applies assists. |
| `src/world` | `createWorld` and the `World` / `Character` runtime: spawning, props and statics, impulses, ray queries, the quality policy, the step above. |
| `src/hands` | Finger poses, grip budget, grab, hang, wall brace, ledge catch. A host object; off unless a host creates `Hands`. |
| `src/skeleton` | Fitting an arbitrary visual skeleton to the rig (bone-name tables, T-pose fit, the built-in mannequin). Engine-agnostic. |
| `src/three` | The Three.js binding: `RagdomSim` (world + fixed-step accumulator), `RagdomCharacter` (the standard stack, typed events, render-interpolated poses), `RagdomSkin`, `RagdomDebugView`, input, static colliders from meshes. Only the skin, debug view, input and static-world files import `three`. |
| `src/harness` | Scenario harness and judges: scripted, headless, seeded runs judged by metrics over a recording (below). |
| `src/spike`, `src/contract` | The first, standalone physics spike (still used by `npm run spike:report` and a few tests) and its contract. Not part of the public API. |
| `sandbox/` | The playground (a Vite app) and `sandbox/examples/` (small pages that use only the public Three.js API). A development tool, not part of the library. |
| `scripts/` | Command-line reports (the judges), benchmarks and the clip bake. `scripts/dev/` holds probes used while developing; they are not maintained as a public tool set. |
| `tests/` | vitest. Mirrors `src/`; `tests/integration/**` and `*.real.test.ts` run against real Jolt. |

## Data layout

Everything per step is a flat typed array; indices, not objects.

- **Body state**: `STATE_STRIDE = 13` floats per body (position 3, rotation 4, linear velocity 3, angular velocity 3);
  **pose frame**: `POSE_STRIDE = 7` floats (position, rotation). `backend.readStates(bodies, out)` and
  `readPoses` fill caller-owned arrays. Part `i` of a character is at offset `i * STRIDE`.
- **Rig**: parts and joints are indexed by their child part. Joint `j` connects part `jointChild[j]` to
  `partParent[jointChild[j]]`; `RigInfo` carries the tables (names, parents, rest data, `jointIndex('knee_l')`).
- **Pose**: `J` quaternions of **joint deltas** `D_j`, identity = rest pose. The desired child orientation is
  `R_child = R_parent · Rp0⁻¹ · D_j · Rc0` (`src/rig/types.ts`, "POSE CONVENTION"). Behaviours write anatomical angles
  (flexion, abduction, ...) through `setJointAngles`, not raw quaternions.
- **ControlFrame** (`src/behaviours/types.ts`), per joint `j` of `J`:

  | field | meaning |
  |---|---|
  | `pose[4j..4j+3]`, `poseWeight[j]` | target delta and how strongly this layer overrides the layers below (0..1) |
  | `tone[j]`, `toneWeight[j]` | stiffness multiple (0 = limp, 1 = nominal, up to `TONE_MAX` = 4) and its override weight |
  | `toneScale[j]`, `torqueScale[j]` | multipliers on the blended tone (looseness) and on peak torque (strength) |
  | `dampingRatio[j]` | damping ratio of the drive (default 1, critically damped) |
  | `assists` | a small buffer of recorded forces and torques on parts (non-physical help; capacity limited) |
  | `minSubsteps`, `minVelocityIterations` | requests for solver accuracy in the next step |

- **SensorFrame** (`src/sensors/types.ts`): preallocated, overwritten in place every step; copy what you keep.
- **Events** from the stack are pooled objects overwritten by the next update; copy what you keep.

## How behaviours compose

A character runs a **stack of layers**. Each layer is one running behaviour (balance, an arm reach, a flinch, a fall).
`behaviours.update` (`src/behaviours/stack.ts`) goes bottom to top, in ascending `priority` (equal priorities keep
start order):

1. advance the layer's fade; 2. clear `ctx.out` to "no influence" (weights 0, scales 1); 3. call `onStart` on the first
update; 4. call `update(ctx)`; 5. force joints outside the layer's `regions` to weight 0 and drop assists on parts
outside them; 6. blend the layer's frame into the running result with the layer weight.

With `w = layerWeight · weight[j]`:

```
pose          = slerp(below, layer, w)
tone          = lerp(below, layer, w)         (damping ratio blends like tone, with toneWeight)
toneScale     = below · lerp(1, layer, layerWeight)      (likewise torqueScale)
```

So **any joint a layer does not write is left to the layers below**, and a layer can modify instead of replace by
reading `ctx.below` (the blend of everything under it, valid during the call) and writing a variation. Priority bands
(`PRIORITY` in `types.ts`): `condition` -100 (persistent body state such as injuries, which modify tone and torque and
let everything above inherit them), `locomotion` / `balance` 0, `idle` 5, `upperBody` 10-20, `reaction` 30-40,
`override` 100 (limp, death).

Layers end by returning `'succeeded'` or `'failed'` from `update` (their last output is held while they fade out) or by
`stop()`. A layer that throws is failed and removed; the others carry on. Parameters are declared with
`defineBehaviour`, validated and clamped on `start` and `setParams`, and the `params` object a layer receives is live.

**Arbitration between big behaviours** is by priority and by explicit hand-over, not by a central planner. Examples in
the library:

- `startFall` stops every body-owning layer below the fall's priority with a short fade and the fall layer owns every
  joint (`falls/index.ts`). The fall layer contains the airborne stage, impact, roll, settle and rest, and hands over to
  get-up from its `atRest` state.
- `AnimatedLocomotion` (a host object) switches the whole body between modes: `off`, `animated` (every part kinematic,
  moved to the pose solver's targets), `physical` (every part dynamic, `bodyBalanceB` started warm), `blending`,
  `fallen`, and `clip` (get-up). Take-over triggers (an impulse above a threshold, a wall, a ledge, a fall layer started
  elsewhere) move it from `animated` to `physical` in one step with per-part velocities carried across.
- `InjuryDirector` (a host object) owns the injury model (zones, wounds, bleed, stages) and starts and stops the
  condition, reaction, reach-for-wound and fall layers as the stage changes.

**Library** (`src/behaviours/library`): `holdPose`, `relax`, `limp`, `breathe`; balance (`bodyBalance`, the older
controller kept for comparison, and `bodyBalanceB` in `balance2/`, the one the binding uses); `falls/` (`bodyFall`,
`startFall`, the airborne stage, rest poses); `injury/`; `getup/` (procedural key-pose clips, selection by posture,
`AnimatedGetUp`); `locomotion/` (the physical walker, the tracked gait, `AnimatedLocomotion` with the clip and
procedural gait sources and graded reactions while moving); upper body (`headLook`, `armReach`, `flinch`,
`armsCounterbalance`).

## Determinism

Same seed and same inputs per step give the same simulation, whatever the frame rate. The rules that keep it so
(seeded `ctx.rng` only, no wall-clock, no shared mutable state between instances, fixed `dt`, no allocation in per-step
code) are in [DEVELOPMENT.md](DEVELOPMENT.md#determinism-rules). The judges re-run seed 1 of every scenario and compare
a hash of the poses.

## The harness and the judges

`src/harness` defines a `Scenario` (`name`, `tags`, `duration`, `setup(world)`, `onStep(ctx)`, `evaluate(recording)`
returning named `Check`s with a measured value and its limit), a runner that records poses and tracks every step, and
metrics and check helpers. Scenario families live in `src/harness/scenarios/*`; each judge script in `scripts/` runs a
family over many seeds on worker threads, prints a table and writes a summary under `reports/` (git-ignored).
[DEVELOPMENT.md](DEVELOPMENT.md) lists them.

## The Three.js binding

`RagdomSim` owns a `World` and a `FixedStepper` (accumulator with render interpolation): `update(frameSeconds)` runs 0..n
fixed steps then gives each `RagdomCharacter` its interpolated pose, so the render rate does not change the simulation.
A `RagdomCharacter` wraps a core `Character` with the standard stack (`bodyBalanceB`, natural arms, the injury director
with protective falls), typed events (`wound`, `balanceLost`, `fallSettled`, `getUp`, `death`, ...) and pose buffers for
interpolation. `RagdomSkin` bakes a model's meshes to flat rigid bones driven by the bodies (`src/skeleton` fits the
model's skeleton to the rig); `enableWalking` and `enableGetUp` are opt-in and kept apart so unused ones are tree-shaken.

## Where the decisions are written down

- Why PD muscles, tone, passive friction and damping: comments in `src/muscles/types.ts`.
- Joint limits and anatomy: `src/rig/limits.ts`, `src/behaviours/anatomy.ts`.
- Balance, falls, injury, get-up, walking, hands, free fall, reactions while moving: the `docs/*-NOTES.md` files, each
  with the measurements and what was tried and dropped.
- Writing a behaviour: [`src/behaviours/AUTHORING.md`](../src/behaviours/AUTHORING.md).
