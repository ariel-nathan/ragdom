# API

Public API of the core and of the Three.js binding, as it exists in the code at this commit. Names in `code` are
exported from `src/index.ts` (core) or `src/three/index.ts` (binding, `ragdom/three`). Conventions (units, axes) are in
[INTEGRATION.md](INTEGRATION.md). Behaviour-level details live in the notes next to each feature (`docs/*-NOTES.md`,
`src/behaviours/library/injury/INJURY.md`); this file does not repeat them.

Present now, with their notes: free-fall (`startFall` / `bodyFall` with the airborne stage, `recoverFromAir`,
`AirborneStage`; `docs/FREEFALL-NOTES.md`), hands and grabbing (`Hands`, `handsOf`, `tryCatch`, `armBrace`, `EdgeRegistry`,
`FingerPose`, `GripBudget`; `docs/HANDS-NOTES.md`; off unless a host creates `Hands`), and reactions while moving (graded
hits on an `AnimatedLocomotion` walker, `MoveReactions`; `docs/MOVING-REACTIONS-NOTES.md`). Everything a host needs is
exported from `src/index.ts` (guarded by `tests/public-api.test.ts`); the list of names is the file itself. Hosts without
Three.js: [HOSTS.md](HOSTS.md). In development and not described here: an external pose source, rig fitting, injury
kill and serialise.

## Core

### World

```ts
const world = await createWorld({ seed: 1 });   // Jolt is loaded on first use
```

`WorldOptions`: `seed` (default 1), `substeps` (base physics substeps per step, default 2), `backend`, `allowSleep`,
`quality` (automatic extra substeps around impacts), `muscles`, `groundProbeRange`. `createWorldWith(deps)` builds a
world factory with other parts (tests, other backends).

`World`:

| member | meaning |
|---|---|
| `step()` | advance one fixed step (`FIXED_DT` = 1/60 s) |
| `time`, `stepCount` | simulation time (s) and steps taken |
| `spawnCharacter({ definition?, position?, heading? })` | a standing character; `position` is the point between the feet, `heading` about +Y (0 faces +Z) |
| `removeCharacter(c)`, `characters` | |
| `addStatic({ shape, position?, rotation?, friction?, name? })` | a fixed collider, returns a body id |
| `addProp({ ..., mass, kinematic? })`, `moveProp(body, position, rotation)`, `removeBody(body)` | dynamic or kinematic bodies |
| `raycast(origin, direction, maxDistance, out, filter?)` | `out` is a reused `QueryHit`; returns whether it hit |
| `partOf(body)` | `{ character, part }` of a character body, or null |
| `bodyViews`, `bodiesVersion`, `readPoses(out?)` | every body with its shape; `POSE_STRIDE` floats each |
| `backend.readPoses(ids, out)` | poses of chosen bodies (what the binding uses) |
| `timings` | milliseconds of the last step by phase |

Shapes (`ShapeDesc`): capsule, box, sphere, convex hull, triangle mesh, height field (see `src/core/types.ts`).

### Character

`Character` (from `spawnCharacter`): `id`, `rig` (`RigInfo`), `bodies` (backend body id per part), `joints`,
`sensors` (latest `SensorFrame`), `behaviours` (the behaviour stack), `control`, `applyImpulse(part, impulse, point?)`
(N s, world vector; `part` by name or index), `setPinned`, `reset(position?, heading?)`, `diagnostics()`.

### Rig

`HUMANOID` is the stock body: 21 parts and 20 joints (pelvis, spine_lumbar, spine_lower, spine_thoracic, spine_upper,
neck, head, and clavicle, upperarm, forearm, hand, thigh, shin, foot on each side, names suffixed `_l` / `_r`). The
spine has four segments: the lumbar and thoracic joints are each split into a leader and a follower (`lumbar` /
`lumbar_upper`, `thoracic` / `thoracic_upper`) that bend together. `spineSplitOf(def)` describes the split,
`trunkPartNames(def)` lists the trunk bodies, and `applyTrunkImpulse(character, 'spine_upper', J)` pushes a trunk region
spread over its bodies by mass. `RigDefinition` lists `PartDef`s (shape, rest position and
rotation of the centre of mass, mass, joint) and `RigInfo` gives index-based tables. Read dimensions from these at
runtime (`def.stature`, part positions); do not hard-code.

### Behaviours (library)

Behaviours are layers on the character's stack (`character.behaviours.start(...)`). The ones the binding starts for you:
`bodyBalanceB` (standing balance, steps to recover), `armsCounterbalance`, `InjuryDirector` (hits, wounds, bleeding,
consciousness, collapse, falls; guide: `src/behaviours/library/injury/INJURY.md`). Other exports: `holdPose`, `relax`,
`limp`, `armReach`, `headLook`, `flinch`, `breathe`, `bodyBalance` (older balance), `bodyFall`, `startFall`,
`AnimatedLocomotion` (animated walking, `docs/ANIMATED-LOCOMOTION-NOTES.md`), `AnimatedGetUp` (`docs/GETUP-NOTES.md`),
`createClipGait` (baked clips, `docs/CLIPS-NOTES.md`). Use the binding's wrappers unless you need to compose layers
yourself. All of these are exported from `src/index.ts`.

Injury host API (`InjuryDirector`, all opt-in; details and measurements in INJURY.md): the severity scale (severity =
`damage`, else impulse / kind refImpulse: an 18 N·s bullet is 0.6), `kill({ woundId?, reaction?, delay? })`,
`scheduleDeath(seconds)`, `stabilise()`, `deathIn`; `applyHit` fields `weapon`, `mortal`, `knockout`, `knockoutDelay`,
`stagger`; `createWeaponProfile({ kind, refImpulse?, severity?, lethalZones?, mortalZones?, knockout?, knockoutDelay?,
arterial?, stagger? })`; per-director `zones` / `kinds` tables (deep-merged over the frozen `ZONE_SPECS` /
`KIND_SPECS`); `describeHit(part, localPoint, options)` (dry run: zone, severity, kill / knockout / mortal, bleed);
`serialize()` / `InjuryDirector.restore(character, state, options?)` (versioned JSON-safe state; the physiology continues
exactly, the body does not); `staggerImpulse(character, { direction, strength? })` with the measured `PUSH_BUDGET`.

### Skeleton retargeting (engine-free)

`SkeletonFit`, `autoDrives`, `normalizeBoneName`, `buildMannequin` (`src/skeleton/`). Given a bind skeleton
(`names`, `parents`, `bindWorld`), `SkeletonFit` fits it to a rig, bakes the stretch into the mesh (`bake`) and per frame
turns part poses into bone world matrices (`update(frame, bodyOfPart)` fills `boneWorld` and `skin`). The binding's
`RagdomSkin` is the Three.js side of it.

## Three.js binding (`ragdom/three`)

`three` is a peer dependency (0.187 tested). Modules without a Three.js import: sim, character, events, interpolate,
boneMap, walking. Everything is exported by name, so unused parts are tree-shaken (walking and get-up pull in the clip
pack only if you import `enableWalking` / `enableGetUp`).

### `RagdomSim`

Owns the world and the fixed-step clock.

```ts
const sim = await RagdomSim.create({ seed: 1, world: { substeps: 2 }, step: 1/60, maxSteps: 5, maxFrame: 0.25 });
const sim2 = new RagdomSim(existingWorld);        // wrap a world you made; it is not disposed with the sim
```

- `spawn(options?) -> RagdomCharacter`
- `update(frameDt) -> number`: run the fixed steps that fit in `frameDt`, then pose every character's views at the
  interpolated state. Returns the steps run (0 on a frame shorter than a step). A stall is capped (`maxFrame` seconds,
  `maxSteps` steps per call) so a hidden tab does not cause a spiral.
- `step()`: one fixed step by hand (tests, replays).
- `world`, `characters`, `driver`, `alpha` (0..1 between the last two steps), `steps`, `time`.
- `characterOf(coreCharacter)`, `on/once/off(type, listener)` (events of every character), `dispose()` (disposes the
  world only if the sim created it).

### `RagdomCharacter`

From `sim.spawn`. `SpawnCharacterOptions`:

| option | default | meaning |
|---|---|---|
| `position`, `heading` | origin, 0 | standing point and heading about +Y |
| `definition` | `HUMANOID` | any `RigDefinition` (a fitted body, or your own) |
| `balance` | true | start the standing balance and arm behaviours; false starts none (add your own layers to `character.core.behaviours`) |
| `arms` | `'natural'` | arm style while balancing: `'natural'`, `'classic'`, `'off'` |
| `tire` | false | legs tire during staggering |
| `injury` | true | `false` disables hits, wounds and falls; or `{ timeScale, config, director }` |
| `falls` | `'protective'` | `'old'` selects the previous fall style |

Members:

- `update(frameDt)`: if this is the sim's driver (the first character spawned and still alive) it calls
  `sim.update(frameDt)`; any other character only refreshes its views. With several characters call `sim.update` once
  per frame yourself.
- `frame`: interpolated pose to draw, `POSE_STRIDE` (7) floats per part (position, quaternion xyzw). `posePrev` and
  `poseCurr`: the last two stepped poses. `core`, `rig`, `world`, `sim`, `director`, `id`, `partCount`.
- `partIndex(name)`, `partPosition(part, out)`.
- `hit({ part, direction, impulse, point?, kind?, damage?, lethal? }) -> Wound` (needs `injury`); `push(part, impulse,
  point?)`; `setSustainedForce(part, force | null)`.
- `wounds`, `stage`, `isDead`, `bloodShare`, `bandage()`, `heal()`, `setTire(on)`.
- `reset(position?, heading?)`: standing again; wounds, falls and plugins start over; the pose is not smeared (the
  interpolation snaps after a jump of more than 1 m).
- `use(plugin) -> remove`, `addView(view)`, `removeView(view)`, `on/once/off(type, listener)`, `emit`, `dispose()`.
- `RagdomPlugin`: `beforeStep`, `afterStep`, `beforeReset`, `reset`, `dispose`. `RagdomView`: `update(frame, character)`,
  `dispose()` (skins and the debug view are views).

### Events

`character.on(type, listener)` returns an unsubscribe function; `sim.on` listens to every character. Payloads always
carry `character` and `time` (s). Listeners run inside `sim.update`, right after the step that produced the event; do
not step the sim from a listener. Payloads are created when something happens, not per frame.

| type | extra payload |
|---|---|
| `balanceLost`, `balanceRecovered` | |
| `footstep` | `foot` ('l'/'r'), `x`, `z`, `kind` ('step' or 'footDown') |
| `fallStart` | `owner` ('injury' or 'binding') |
| `fallSettled` | |
| `getUp` | `phase` (getUpStart, getUp, getUpBlocked, getUpRefused, getUpInterrupted, getUpHandover, getUpFailed), `detail` |
| `hit` | `woundId`, `part`, `zone`, `kind`, `impulse`, `severity` |
| `wound` | `wound` (the record, see INJURY.md) |
| `bleedStart` / `bleedStop` | `woundId`, `part`, `rate` / `reason` |
| `stage` | `from`, `to`, `bloodLoss` |
| `unconscious` / `conscious` | `cause` ('knockout' or 'bloodLoss') / |
| `death` | `cause` ('instant', 'bloodLoss', 'host' (a host kill) or 'mortal' (a mortal wound / scheduled death)), `woundId` |
| `walkTakeover` | `reason`, `part` |
| `walkResumed` | |

### Walking and get-up (opt-in)

```ts
const walker = enableWalking(hero, { gait: 'clip' | 'procedural', startDelay: 0.5, resumeAfter: 1.5 });
walker.walk(1.3);               // m/s along the walk heading; walk(speed, heading) sets it (rad, 0 = +Z, positive toward +X)
walker.turn(0.3);  walker.stop();
walker.mode;                    // 'off' | 'animated' | 'blending' | 'physical' | 'fallen'
enableGetUp(hero, { walker });  // after a fall settles, animated get-up; without `walker` it ends on the balance
```

Enable walking first when you want both. `RagdomWalker.loco` and `RagdomGetUp.getUp` expose the core controllers (replaced
on `reset`, do not keep references). Walking starts after `startDelay` seconds of standing.

### Skins

```ts
const skin = RagdomSkin.create(hero, model?, { parent: scene });  // model: any Object3D with SkinnedMeshes; omitted = mannequin
// or, to share one baked model between characters:
const source = RagdomSkinSource.fromModel(gltf.scene, hero.rig.def, { boneMap: { table: 'mixamo' }, proportions: 'stretch' });
const a = source.instantiate(heroA, { parent: scene }), b = source.instantiate(heroB, { parent: scene });
```

- `RagdomSkinSource.fromModel(root, rig, { boneMap?, proportions? })`: fits the model's skeleton to the rig and bakes the
  stretch into a copy of the geometry. Throws if there is no SkinnedMesh or the bone map misses the pelvis or a thigh.
  `proportions: 'stretch'` (default) puts the joints on the physics joints; `'none'` only aligns and scales by hip height.
- `RagdomSkinSource.mannequin(rig, { style: 'ivory' | 'tint' })`: the built-in figure, one bone per part.
- `source.instantiate(character, { parent?, castShadow?, receiveShadow? })`, `source.dispose()`, `source.report`
  (what was mapped), `source.boneMap`, `source.boneNames`. A source is built for one rig object: instantiating it on a
  character with another `RigDefinition` throws.
- `RagdomSkin`: `object` (a Group in world space, add it to the scene root), `meshes`, `bones`, `fit`, `visible`,
  `update(frame)` (called for you), `measure` (set true to time updates into `updateMs`), `dispose()`.

### Bone maps

`buildBoneMap(boneNames, parents, rig, { table, overrides, spine })` returns `{ drives, partBones, missingParts,
blended }`.

- `table`: `'auto'` (default, recognises common names), `'mixamo'`, `'vrm'`, `'unreal'` (`BONE_TABLES`), or your own
  `{ parts: { partName: boneName }, spine?: [...] }`. Matching ignores namespaces (`mixamorig:`), case and separators.
- `overrides`: `{ partName: boneName }` applied last; unknown part or bone names throw.
- `spine`: bone names of the spine chain from pelvis up. The chain is spread over the trunk parts: the ends take the
  first and last parts, bones in between blend two parts (`distributeSpine`). This is how a 3-bone spine works on the
  four trunk parts of the stock body, or on a custom rig with another number of trunk parts.
- Throws without a pelvis or a thigh. `missingParts` lists parts with no bone; their bodies still simulate but nothing
  visible follows them.

### Debug view

`new RagdomDebugView(hero, { parent, shapes, joints, wounds, wireframe, axisLength })`: one mesh per body (capsule, box,
sphere), joint axes (hinge yellow; swing-twist: twist blue, swing red and green) and a dot per wound (bleeding,
stopped, bandaged). Needs no model. Toggle with `showShapes`, `showJoints`, `showWounds`; `object` is the Group.

### Input

```ts
const picker = new CharacterPicker(sim, { maxDistance: 100 });
const hit = picker.pickPointer(camera, canvas, clientX, clientY);   // or pickNdc(camera, x, y), pickRay(origin, dir)
if (hit) shoot(hit, { kind: 'bullet', impulse?, damage?, direction? });  // wound + reaction, returns the Wound
if (hit) push(hit, 120, direction?);                                 // plain push, no wound
```

- `CharacterHit`: `character`, `part`, `partName`, `point` (world), `direction` (unit), `distance`. The returned object
  is reused by the next pick: copy what you keep.
- Picking casts through the physics bodies (`world.raycast` + `partOf`), as the playground does, so it ignores the
  drawn mesh. `pickSkin(raycaster, skins)` maps a Three.js raycast on the drawn skin to the nearest part;
  `resolvePoint(point, direction, maxDistance = 0.15)` does the same for any world point.
- `DragAim`: the playground's aim gesture (`begin`, `drag`, `end`; slop `AIM_SLOP_PX` = 6 px, strength by drag length).
- Helpers: `dragImpulse(strength)`, `hitImpulse(kind, strength?)`, `distanceToShape`, `CLICK_PUSH_IMPULSE` (40 N s),
  `MAX_DRAG_PUSH_IMPULSE` (300 N s). Hit kinds: `'bullet' | 'blunt' | 'blade' | 'blast'`.

### Static world

All take a Three.js mesh (its `matrixWorld` is used; call `updateMatrixWorld(true)` first if you moved it) and add a
fixed collider through `world.addStatic`, returning the body id.

- `addBoxCollider(world, mesh, { friction, name })`: an oriented box from the geometry's bounding box and the world
  scale (any geometry; a `BoxGeometry` is exact).
- `addPlaneCollider(world, mesh, { thickness })`: a `PlaneGeometry` becomes a slab whose top face is the plane.
- `addTrimeshCollider(world, mesh)`: the triangles, baked to world space (mirrored meshes are handled).
- `addStaticMeshes(world, root, { mode?, filter? })`: walks a scene graph; `BoxGeometry` becomes a box,
  `PlaneGeometry` a plane, anything else a triangle mesh; `userData.ragdom = 'box' | 'plane' | 'trimesh' | 'ignore'`
  overrides (as does the `mode` callback); invisible and skinned meshes are skipped (`filter` changes the first rule).
  Returns the ids.
- `addGround(world, { y, halfSize, friction, thickness })`: a flat floor without a mesh.

Static colliders do not move after creation. For moving platforms use `world.addProp({ kinematic: true })` and
`world.moveProp`.

### Time helpers

`FixedStepper` (`advance(frameDt) -> steps`, `alpha`, `dropped`, `reset()`) and `lerpPoseFrame(a, b, alpha, out, count)`
(positions lerp, orientations nlerp along the shorter arc; `out` may alias an input) are usable without Three.js.
