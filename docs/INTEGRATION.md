# Integration guide

How to put sinew characters into a game. Written for the Three.js binding; the conventions and the timestep rules
apply to any engine. API reference: [API.md](API.md). A host with its own renderer and no Three.js: [HOSTS.md](HOSTS.md).

## Without a bundler

`npm run build:lib` writes `dist/sinew-three.js` (core plus this binding, Jolt inlined, `three` as the only import) and
`dist/sinew.js` (core only). A page loads it with an import map for `three`:

```html
<script type="importmap">{ "imports": { "three": "./node_modules/three/build/three.module.js" } }</script>
<script type="module">
  import * as THREE from 'three';
  import { SinewSim, SinewSkin, addGround } from './dist/sinew-three.js';
</script>
```

The prebuilt file always contains the baked clips (about 150 kB of 4.9 MB); the note under "Assets and licensing" about
leaving them out applies to builds from source. Use one of the two files per page, not both. Sizes and what is verified:
README, "Status".

## Conventions

- Units are SI: metres, kilograms, seconds, newtons, N s for impulses. A standing character is about 1.8 m tall
  (`rig.def.stature`).
- Y is up. The character faces +Z at heading 0. **Left is +X** (the character's left hand is at +X when it faces +Z),
  so a `_l` part is on the +X side. Headings are radians about +Y; positive turns from +Z toward +X.
- Quaternions are `[x, y, z, w]`. Poses are flat `Float32Array`s with `POSE_STRIDE` = 7 floats per body:
  `px py pz qx qy qz qw`.
- The physics step is `FIXED_DT` = 1/60 s. Do not change it; behaviours are tuned for it.
- Three.js is also Y up and right-handed, so poses go into Three.js unchanged. A model is placed by its skeleton, not
  by its node transforms: the fit turns a model that faces -Z (its left leg at -X) by 180 degrees about Y
  (`SkeletonFit.turned`), so either facing lands the right way round. Only the +Z facing is covered by the binding's
  tests.

## Fixed timestep and interpolation

The simulation advances in fixed 1/60 s steps; rendering runs at the display rate. `SinewSim.update(frameDt)` does the
bridge:

1. it adds the frame time to an accumulator and runs as many fixed steps as fit (0 on a 144 Hz frame, 1 on 60 Hz, 2 on
   30 Hz); a tolerance of 1e-6 s keeps a 60 Hz display at exactly one step per frame;
2. it keeps the poses of the last two steps and draws every character at `alpha` (the leftover share of a step)
   between them, so motion is smooth at any display rate; the drawn pose lags the simulation by up to one step;
3. a stall (a hidden tab, a debugger) is capped at `maxFrame` (0.25 s) and `maxSteps` (5) per call, the rest of the time
   is dropped (`sim.stepper.dropped`), so the game does not try to catch up;
4. a pelvis jump of more than 1 m between two steps (a reset or teleport) is not interpolated.

Call `sim.update` (or the driver character's `update`) exactly once per rendered frame with the real frame time.
Never call `world.step()` yourself on a world a `SinewSim` drives, except through `sim.step()` in tests.

Game logic that should line up with the physics (a hit, a command) runs between updates; effects of a hit appear on
the next step. Event listeners run inside `update`, right after the step that produced the event.

## Determinism and seeds

`createWorld({ seed })` seeds all randomness (get-up clip choice, variation, injury rolls). Same seed plus the same
inputs at the same steps gives the same simulation; `SinewSim.create({ seed })` passes it on. In this repository that is
checked through the binding: a scripted scene (two characters, a shot, a push) hashed after 2.5 s gives the same
result on repeated runs and when the frames arrive at 30, 60 and 120 Hz or in a mixed pattern, because only the number
of fixed steps matters (`tests/three/integration.test.ts`).

What this does not promise: bit-identical results across different CPUs, browsers or Jolt builds have not been tested
(JavaScript engines differ in some maths functions). Do not build lock-step networking on it without testing it on your
target browsers. Record inputs with the step number (`sim.steps`), not wall-clock time, if you want replays. Run order
matters: spawning, hits and pushes in a different order give a different result.

## Loading your own model

```ts
const gltf = await new GLTFLoader().loadAsync('hero.glb');      // your asset
scene.add(gltf.scene);                                         // optional: the original is not used for drawing
const source = SinewSkinSource.fromModel(gltf.scene, hero.rig.def, { boneMap: { table: 'mixamo' } });
console.log(source.report);                                    // what was mapped
const skin = source.instantiate(hero, { parent: scene });      // a baked copy, driven by the bodies
gltf.scene.visible = false;                                    // hide the original (or do not add it)
```

What happens: the model's skeleton is read in its bind pose, its bones are matched to the rig's parts by name
(`boneMap`), the skeleton is scaled and stretched so that its joints sit on the physics joints, the mesh vertices are
baked to match, and each frame the bones follow the bodies. Rig dimensions are read from `rig.def` at runtime, so the
19-part body, the 21-part body and custom `RigDefinition`s all work.

- Bone names: Mixamo, VRM and Unreal-style names are recognised automatically (`table: 'auto'`); use `table`,
  `overrides: { hand_l: 'MyHandLeft' }` or `spine: [...]` otherwise. `buildBoneMap` throws if the pelvis or a thigh is
  missing and lists parts without a bone in `missingParts`.
- Spine: any number of spine bones is spread over the trunk parts (2 on the 19-part body, 4 on the 21-part body).
- Fingers, toes, end bones and other extra bones keep their fitted position under their parent bone (a relaxed
  hold). They are not simulated.
- Bind pose of the model file: the fit turns each bone by the shortest arc onto the rig's rest pose (standing, arms
  hanging), so T-pose and A-pose files are both meant to work. The binding's tests use a T-pose skeleton only; check
  `source.report` and look at the result for an A-pose model.
- Not carried over: morph targets, objects attached to bones (sockets, weapons: attach them to `skin.bones[i]`
  yourself), cloth or hair simulation. The skin is a new SkinnedMesh in world space with
  your materials shared; keep it at the scene root (it is not scaled or moved by a parent).
- `proportions: 'none'` keeps the model's own proportions (joints drift away from the physics joints); the default
  stretches the bones.
- Reuse: build one `SinewSkinSource` per model and rig, `instantiate` it for each character. Geometry and materials are
  shared.
- Dispose with `skin.dispose()` and `source.dispose()`. The skin removes itself from its parent.

Without a model, `SinewSkin.create(hero)` draws the built-in mannequin, and `SinewDebugView` draws shapes, joint axes
and wounds with no model at all.

## Colliders

Characters stand on bodies in the physics world, not on Three.js meshes. Make colliders from the meshes you already
have:

```ts
addGround(sim.world);                                 // a flat floor
addStaticMeshes(sim.world, levelRoot);                // boxes and planes exactly, other meshes as triangle meshes
```

Update `matrixWorld` of a mesh before converting it. Colliders are static; use props for things that move.
Triangle meshes are for floors, steps and walls; they are slower and less forgiving than boxes, so prefer boxes where a
level can be built from them. Stairs and slopes work for walking (see ANIMATED-LOCOMOTION-NOTES.md for what was
measured); uneven ground under a get-up was not judged.

## Several characters

```ts
const a = sim.spawn({ position: [-1, 0, 0] });
const b = sim.spawn({ position: [1, 0, 0], spineSegments: 4 });
// per frame: one call
sim.update(frameDt);                                  // steps the world once per fixed step for all, poses all views
```

All characters share one world and one set of fixed steps. `a.update(dt)` and `b.update(dt)` both work, but only the
first spawned (still alive) character steps the sim; calling `update` on every character per frame does not step
twice. Prefer `sim.update`. Each character owns its own skin, debug view, plugins and events; `sim.on(type, ...)`
listens to all of them.

Cost grows about linearly with the character count (see below). Dispose a character you remove (`character.dispose()`)
so its bodies leave the world and its views are released.

## Performance

Measured with `npx tsx scripts/three-bench.ts` (headless in Node 26, no GPU, so rendering cost is not included).
Machine: an 8-core desktop CPU (Ryzen 7 9800X3D class) with other jobs running, one run; treat the numbers as an order
of magnitude, not a guarantee. Characters stand still on a flat ground after a 120-step warm-up; each frame is one fixed step
of `sim.update`, 600 frames. The "step" column is the whole `sim.update`: world step (physics and behaviours),
reading the poses, interpolation.

| characters | `sim.update` mean (ms) | 95th percentile (ms) | share of a 16.7 ms frame |
|---:|---:|---:|---:|
| 1 | 0.50 | 0.71 | 3 % |
| 4 | 1.59 | 1.88 | 10 % |
| 10 | 4.20 | 4.70 | 25 % |

- A mannequin skin on every character adds about 0.003 ms per character per frame (a measured 0.003 ms for one, 0.024 ms
  for ten, in a loop of `skin.update` alone); the debug view about the same. Differences between the "skin" and "step"
  rows of the benchmark are inside the run-to-run noise.
- The binding's own per-frame path (interpolation, pose reads, skin update, debug update) allocates nothing: a test
  (`tests/three/allocation.test.ts`) bounds each at under 6 bytes per call, which is V8 accounting noise. The core
  world step allocates; the benchmark reports about 14 to 77 kB per frame (noisy, from the step of the world and the
  behaviours, not from the binding). Expect minor garbage collections.
- Animated walking steps cost less than physical balance (about 0.08 ms against 0.58 ms per step in the locomotion
  report, `docs/ANIMATED-LOCOMOTION-NOTES.md`); a character being knocked about costs more than one standing, because
  automatic extra physics substeps follow impacts (`quality` option of the world).
- The sandbox build (`npm run build:sandbox`) emits the example page as a 30 kB script plus a shared chunk with Three.js,
  Jolt and the clips (about 5 MB before compression, 1.4 MB gzipped). That chunk also serves the playground; the
  binding alone was not measured separately.

Not measured: frame times in a browser (WebAssembly speed differs from Node, and rendering is extra), memory use,
mobile devices. Measure in your target browser before committing to a character budget.

## Assets and licensing

- No models are included. The built-in mannequin is generated from the rig's shapes.
- Models you load must be licensed for your use. Check the licence of every character asset and of the animation clips
  you ship; some free model sites forbid use in redistributed binaries.
- The baked walking and running clips come from the Quaternius Universal Animation Library (CC0; the get-up clips are authored in code), fitted to the sinew
  body. Source and licence: `docs/CLIPS-NOTES.md` and `src/behaviours/library/locomotion/animated/clips/NOTICE.md`.
  If you do not use walking, import neither `enableWalking` nor `enableGetUp` and the clips stay out of your bundle.
- Jolt Physics (MIT) is loaded through the `jolt-physics` package.

## Checklist

1. Install, make a `SinewSim`, `addGround`, spawn.
2. Draw with `SinewSkin` (mannequin first), then your model.
3. Call `sim.update(frameDt)` once per frame with the real frame time.
4. Hook events (`fallSettled`, `death`, `wound`) to your game.
5. Convert your level to colliders before characters stand in it.
6. Measure in a browser.
