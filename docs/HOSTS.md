# Hosts without Three.js

How to drive ragdom from a game that has its own renderer and its own model format (plain ES modules, WebGPU, a custom
engine). Everything here is checked against the code at this commit; where something was measured or tested the test is
named, and what was not verified is said so. API reference: [API.md](API.md). Three.js hosts: [INTEGRATION.md](INTEGRATION.md).

## 1. Load it

`npm run build:lib` writes `dist/` (not committed; build it in your checkout or in CI):

| file | what | raw / gzip | use when |
|---|---|---|---|
| `dist/ragdom.js` | the whole renderer-free API, minified ES module, the Jolt WASM inlined (base64) | 4,936 / 1,308 kB | default: one file, no other request, no bundler, no import map |
| `dist/ragdom-wasm.js` + `dist/jolt-physics.wasm.wasm` | the same, WASM as a separate file | 2,285 + 1,980 / 512 + 736 kB | you want the browser to compile the WASM while it downloads, or to cache it apart from the code. The `.wasm` must sit next to the `.js` (the module finds it relative to its own URL; the loader takes no option to move it). Serve it as `application/wasm`; with another type the browser falls back to a slower path |
| `dist/ragdom-three.js` | the Three.js binding, plus a re-export of everything in `ragdom.js`. It imports `./ragdom.js` (same folder) and `three` | 31 / 11 kB | Three.js hosts. Load it **together with** `dist/ragdom.js`; `three` comes from an import map or a bundler |
| `dist/types/**/*.d.ts` | declarations (`tsc`, declarations only; entries `dist/types/index.d.ts` and `dist/types/three/index.d.ts`), self-contained (Jolt's own declarations are copied to `dist/types/vendor/jolt-physics`) | | TypeScript hosts |

On npm (package name not final), the same files are the package entries: `.` is `dist/ragdom.js`, `./three` is
`dist/ragdom-three.js`, `./wasm` is `dist/ragdom-wasm.js`. In a checkout, `package.json` `exports` point at the same files, so
`npm run build:lib` first. Nothing in this repository imports itself by package name; tests and the sandbox use relative
paths into `src/`.

```js
import { createWorld, FIXED_DT, POSE_STRIDE } from './ragdom.js';
const world = await createWorld({ seed: 1 });   // instantiates Jolt (once per loaded copy of the module)
```

One copy of the engine per page. `ragdom.js` and `ragdom-three.js` share it (`ragdom-three.js` imports `./ragdom.js`; it holds
no engine code of its own), so a page using both entries has one engine and one Jolt. Do not also load `ragdom-wasm.js` in
the same page: it carries its own copy of the engine, and two copies do not share state (bodies of one are unknown to the other).
`ragdom.js` contains no import specifier at all (tests/lib-bundle.test.ts scans for them and loads the file in node);
`ragdom-three.js` imports only `./ragdom.js` and `three`. In a browser Jolt's loader never runs its node-only branch.

Sizes (this commit, minified): the table above. Jolt is about two thirds of the 4.9 MB (its WASM alone is 2.0 MB
before base64); the clip packs (walk, get-up) are about 150 kB of the roughly 0.9 MB of ragdom's own code, so they are not
worth splitting out.

The exported names are the list in `src/index.ts` (guarded by `tests/public-api.test.ts`). Nothing needs a deep import.
Hosts may also build from source with any bundler that compiles TypeScript: import `src/index.ts`, and let the bundler
resolve `jolt-physics` (its default entry already has the WASM inlined).

## 2. The loop

The physics runs in fixed steps of `FIXED_DT` = 1/60 s. Behaviours are tuned for it: do not change it. Rendering runs at
the display rate, so the host keeps an accumulator.

### Option A: `RagdomSim` (renderer-free, in the same bundle)

```js
import { RagdomSim } from './ragdom.js';
const sim = await RagdomSim.create({ seed: 1 });
sim.world.addStatic({ shape: { kind: 'box', halfExtents: [50, 0.5, 50] }, position: [0, -0.5, 0] });
const hero = sim.spawn({ position: [0, 0, 0], heading: 0 });   // balance, arms, injury director and falls are wired
hero.addView({ update(frame, character) { /* frame: POSE_STRIDE floats per part, interpolated */ }, dispose() {} });

function frame(nowMs) {                       // every rendered frame, once
  sim.update((nowMs - last) / 1000);          // 0..n fixed steps, then each view gets the interpolated pose
  last = nowMs; requestAnimationFrame(frame);
}
```

`RagdomSim.update(frameDt)` adds the frame time to an accumulator (a 60 Hz display with frames of exactly 1/60 s gives
exactly one step: 1e-6 s tolerance), runs the whole steps that fit (cap: `maxFrame` 0.25 s and `maxSteps` 5 per call; the
rest is dropped, so a hidden tab does not spiral), and hands every character's views the pose interpolated by `alpha`
between the last two steps. The drawn pose lags the simulation by up to one step. A pelvis jump of more than 1 m between
two steps (a reset, a teleport) is shown as is, not interpolated. Per fixed step the order is: sustained forces and plugins
(`beforeStep`), `world.step()`, the injury director's `update()`, plugins (`afterStep`), events, falls.
`hero.frame` (interpolated), `hero.poseCurr` and `hero.posePrev` are readable any time after an update. Details:
[INTEGRATION.md](INTEGRATION.md) ("Fixed timestep and interpolation").

### Option B: the world and your own loop

```js
import { createWorld, bodyBalanceB, FixedStepper, POSE_STRIDE, lerpPoseFrame } from './ragdom.js';
const world = await createWorld({ seed: 1 });
world.addStatic({ shape: { kind: 'box', halfExtents: [50, 0.5, 50] }, position: [0, -0.5, 0] });
const c = world.spawnCharacter({ position: [0, 0, 0], heading: 0 });
c.behaviours.start(bodyBalanceB);                       // the standing balance; nothing runs on a character until you start it
const prev = new Float32Array(POSE_STRIDE * c.rig.partCount), curr = prev.slice(), draw = prev.slice();
world.backend.readPoses(c.bodies, curr);
const stepper = new FixedStepper();                     // the accumulator of RagdomSim: 1/60 s, at most 5 steps and 0.25 s per call

function frame(dt) {                                    // seconds of real time since the last frame
  const n = stepper.advance(dt);                        // whole fixed steps that fit; the rest of a long stall is dropped
  for (let i = 0; i < n; i++) {
    prev.set(curr);
    // host commands for this step go here: applyImpulse, anim.setVelocity ...
    world.step();
    // then, in this order, the objects you created: injury.update(); anim.update(); getUp.update(); hands.update();
    world.backend.readPoses(c.bodies, curr);
  }
  lerpPoseFrame(prev, curr, stepper.alpha, draw, c.rig.partCount);   // draw[] is what to render
}
```

The accumulator, if you write your own: add `min(dt, 0.25)`, run `floor(acc / (1/60) + 1e-6)` steps (at most 5), subtract
them, interpolate with `alpha = acc / (1/60)`.

Rules that hold for both: call the step hooks of every object you created (`InjuryDirector.update`,
`AnimatedLocomotion.update`, `AnimatedGetUp.update`, `Hands.update`) once per fixed step, after `world.step()`, never per
rendered frame. Game commands (a hit, a push) go between steps; their effect appears on the next step. Never change the
step length per frame. For replays record the step number, not the time. Determinism: the same seed and the same inputs
at the same steps give the same simulation (`tests/lib-bundle.test.ts` runs a scripted scene from the source and from the
bundle in node and compares every pose bit for bit); it is not tested across CPUs or browsers.

`world.readPoses()` returns every body in the world (characters first, `world.bodyViews` says which is which). For one
character use `world.backend.readPoses(character.bodies, out)`: `POSE_STRIDE` (7) floats per part in rig order.

## 3. Conventions

- Units are SI: metres, kilograms, seconds, newtons, N s for impulses. The standard humanoid is `STATURE` = 1.78 m, 75 kg.
- Y is up, the space is right-handed. A character at heading 0 faces +Z. Its left is +X (facing +Z with Y up, the left
  hand is at +X: `thigh_l` has x > 0). A `_l` part is on the +X side.
- `heading` (spawn option, `sensors.heading`) is radians about +Y, positive turning +Z toward +X: the forward direction is
  `(sin h, 0, cos h)`; the quaternion is `[0, sin(h/2), 0, cos(h/2)]` (`headingQuat`).
- Quaternions are `[x, y, z, w]`, Hamilton product. Poses are `Float32Array`s of `px py pz qx qy qz qw` per body.
- `spawnCharacter({ position })` is the point between the feet (y = ground height). Each body's position is its centre of
  mass.

**A host whose axes differ.** Pick the 3x3 matrix `B` that takes ragdom's axes to yours (columns: where ragdom's +X, +Y, +Z
land), and convert at the boundary only:

```
position:    p_host = B p                       (also for impulses, forces, hit points and directions)
quaternion:  (x, y, z, w) -> (s * B (x, y, z), w)   with s = det(B)  (+1 for a proper rotation, -1 for a mirror)
```

Examples: facing -Z with Y up (a 180 degree turn about Y): `B = diag(-1, 1, -1)`. Z up and the character facing +Y, left
at -X: `B` maps (x, y, z) to (-x, z, y), det +1. A mirror such as `diag(-1, 1, 1)` has det -1, so the rotation's vector part
changes sign again. The headings follow from the forward direction `B (sin h, 0, cos h)`. For inputs going the other way
(a hit from your world into ragdom) apply `B` inverse. tests/hostRetarget.test.ts checks that this rule turns a rotation
the way the rotated vectors say it should.

## 4. The rig data a host reads

`character.rig` is a `RigInfo` (index based, shared by all characters made from the same definition; read-only). P parts,
J = P - 1 joints; the stock humanoid has 21 parts and 20 joints, a fitted or custom rig may have others. Never hard-code the
numbers: read them.

| field | meaning |
|---|---|
| `partCount`, `jointCount` | P and J |
| `partNames[i]`, `partIndex(name)` | part names (`pelvis`, `spine_lumbar`, `spine_lower`, `spine_thoracic`, `spine_upper`, `neck`, `head`, `clavicle_l`, `upperarm_l`, `forearm_l`, `hand_l`, `thigh_l`, `shin_l`, `foot_l`, and `_r`); parents come before children |
| `partParent[i]` | parent part index, -1 for the root (the pelvis) |
| `jointNames[j]`, `jointIndex(name)`, `jointChild[j]` | joint j connects part `jointChild[j]` to `partParent[jointChild[j]]`; joints are indexed by their child part |
| `partJoint[i]` | the joint of part i to its parent, -1 for the root |
| `partRestPosition[3i..]` | rest world position of part i's body origin (its centre of mass), character at the origin, heading 0 |
| `partRestRotation[4i..]` | rest world orientation of part i's body frame (xyzw). Identity for most parts; the clavicles are 90 degrees about Z because their capsule lies along X |
| `partRegion[i]`, `partMass[i]`, `totalMass` | region tag (`pelvis spine neck head arm_l arm_r leg_l leg_r`), kg |
| `pelvis chest head handL handR footL footR` | role part indices |
| `def.parts[i].shape` | the collision shape in the body's frame, centred on the body origin (capsule: axis local Y, `halfHeight` without the caps; box `halfExtents`; sphere) |
| `def.parts[i].joint.anchor` | the joint centre at rest (world, character at origin, heading 0); with `.name`, `.type` ('hinge' or 'swingTwist') and the limits |
| `def.stature`, `def.mass` | standing height and total mass |

A part's world pose is `poses[7i..]` from `readPoses`. Its position is the body origin, not the joint. Its orientation `q`
includes the rest orientation and the spawn heading. The **motion from rest** is

```
M_i = q_i * conj(partRestRotation_i)        (world rotation that takes the rest pose to the current pose, heading included)
```

and it is independent of how the part's own frame is oriented (that is why the clavicles need no special case).

## 5. Retargeting: the host model follows ragdom

You have a mesh with its own skeleton, probably with different proportions. Ragdom's parts are 21 rigid bodies, not bones.
What carries over is **rotation**; positions come from your own bone offsets.

Why not copy part positions onto bones: a part position is where ragdom's own segment (its length, its limb ratio, its
shoulder width) is. If your forearm is longer than ragdom's, bones placed at ragdom's positions stretch or detach limbs at
every joint. Rotating your own bones down your
own hierarchy keeps every segment rigid and every joint exactly where you modelled it, whatever the proportions.

The recipe, per frame, parents first:

1. `M_i` for every part (above).
2. A host bone driven by part i gets the world rotation `M_i * rest_b`, where `rest_b` is the bone's world rotation when your
   model stands in **ragdom's rest pose** (standing, arms hanging by the sides, facing +Z). If your bind pose is a T-pose
   or A-pose, pose the model once into the rest pose (the shortest-arc turn of each limb onto its hanging direction is
   what `SkeletonFit` does) and read the world rotations there. For a model already bound standing, `rest_b` is identity.
3. A bone's world position is its parent's world position plus the parent's world rotation applied to the bone's own
   local offset (the translation in your file, scaled to your units). The only position taken from ragdom is the root's:
   the pelvis part's position plus `M_pelvis` applied to the vector from the pelvis body origin to your root bone in the
   rest pose (for a hip-centred root: the midpoint of the two thigh `joint.anchor`s minus `partRestPosition[pelvis]`,
   times your scale).
4. Bones ragdom has no part for: **blend** (a middle spine bone, a twist bone): the short-arc interpolation of the motions
   of the two parts around it; **follow** (fingers, toes, end bones, props): the parent's motion, so the bone keeps its
   rest pose relative to its parent.

```js
// retarget-example
const qmul = (a, b) => [
  a[3] * b[0] + a[0] * b[3] + a[1] * b[2] - a[2] * b[1],
  a[3] * b[1] - a[0] * b[2] + a[1] * b[3] + a[2] * b[0],
  a[3] * b[2] + a[0] * b[1] - a[1] * b[0] + a[2] * b[3],
  a[3] * b[3] - a[0] * b[0] - a[1] * b[1] - a[2] * b[2]];
const qrot = (q, v) => {                         // unit quaternion q applied to vector v
  const [x, y, z, w] = q;
  const tx = 2 * (y * v[2] - z * v[1]), ty = 2 * (z * v[0] - x * v[2]), tz = 2 * (x * v[1] - y * v[0]);
  return [v[0] + w * tx + (y * tz - z * ty), v[1] + w * ty + (z * tx - x * tz), v[2] + w * tz + (x * ty - y * tx)];
};
const qnlerp = (a, b, t) => {                    // short-arc, normalised: fine for the angles between neighbouring parts
  const s = a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3] < 0 ? -1 : 1;
  const q = a.map((v, i) => v * (1 - t) + s * b[i] * t), l = Math.hypot(...q);
  return q.map((v) => v / l);
};

/**
 * bones: parents first. Each bone: { parent: index in bones or -1, offset: [x, y, z], rest: [x, y, z, w], and one of
 *   part: part index | blend: [partA, partB, t] | follow: true }
 *   offset = this bone's origin minus its parent's origin, in the parent's local frame (your units);
 *   rest   = this bone's world rotation with the model in ragdom's rest pose.
 * rootOffset: from the pelvis body origin to your root bone in the rest pose (your units).
 * poses: Float32Array(7 * partCount) from world.backend.readPoses(character.bodies, poses).
 * out: one { pos, rot, motion } per bone, written in place.
 */
function retarget(rig, poses, bones, rootOffset, out) {
  const R = rig.partRestRotation;
  const motionOf = (i) => {
    const o = 7 * i;
    return qmul([poses[o + 3], poses[o + 4], poses[o + 5], poses[o + 6]], [-R[4 * i], -R[4 * i + 1], -R[4 * i + 2], R[4 * i + 3]]);
  };
  for (let k = 0; k < bones.length; k++) {
    const b = bones[k], p = b.parent < 0 ? null : out[b.parent];
    out[k].motion = b.part !== undefined ? motionOf(b.part)
      : b.blend ? qnlerp(motionOf(b.blend[0]), motionOf(b.blend[1]), b.blend[2])
      : p.motion;                                              // follow
    out[k].rot = qmul(out[k].motion, b.rest);
    if (p === null) {
      const d = qrot(out[k].motion, rootOffset), o = 7 * rig.pelvis;
      out[k].pos = [poses[o] + d[0], poses[o + 1] + d[1], poses[o + 2] + d[2]];
    } else {
      const d = qrot(p.rot, b.offset);
      out[k].pos = [p.pos[0] + d[0], p.pos[1] + d[1], p.pos[2] + d[2]];
    }
  }
}
```

`out[k].pos` and `out[k].rot` are the world transform of host bone k, in ragdom's axes; apply the conversion of section 3
to both before using them. If your bones are skinned with matrices, `bone world * inverse(bone bind world)` as usual.
tests/hostRetarget.test.ts runs this exact function (it is read out of this file): with a host built at ragdom's own
proportions, every driven bone lands on the simulated joint to within the joint separation; at other proportions the
segments keep your lengths.

Notes and limits:

- `SkeletonFit` (exported, no engine dependency) is the other route: it takes your bind skeleton as flat arrays, stretches
  the bones and re-binds the mesh so that your joints coincide with ragdom's, and per frame fills bone matrices
  (`SkeletonFit.update`). That changes your mesh's proportions; the recipe above keeps them. `buildBoneMap` /
  `autoDrives` map bone names (Mixamo, VRM, Unreal tables) to parts.
- Feet and ground: with your own proportions the soles will not sit exactly where ragdom's do. Scaling the root's height
  above the ground by your leg length over ragdom's, or lowering the root until the lower sole touches the ground, is up to
  the host; neither was tried here.
- Not carried over, in any route: morph targets, cloth, hair, anything attached to a bone (attach it to your bone).

## 6. A character driven by your animation: `AnimatedLocomotion`

For a game that keeps animating its characters and wants physics only when something happens (a hit, a fall):
`AnimatedLocomotion` makes the body kinematic and follows a pose source, and hands it to physics on a take-over. It takes
`source` (a `GaitPoseSource`: your own animation sampled per step, see `gaitSource.ts`), or `createClipGait(rig)` for the
baked clips.

**What it does to `applyImpulse`.** While an `AnimatedLocomotion` exists it replaces `character.applyImpulse` on that
character instance (`dispose()` puts the original back). In the modes `off`, `physical`, `fallen` the call goes straight
to the body. In the others it is a decision:

| mode | impulse below the light limit | between light and heavy | at or above the heavy limit |
|---|---|---|---|
| `animated` (walking) | additive flinch only; the body is not pushed | a stagger layered on the animation (the hit's momentum moves the root, the trunk bends, a leg buckles), then back to the commanded speed | take-over: the body goes physical and the impulse is applied to it |
| `blending`, `clip` (a get-up) | flinch only | flinch only | at `takeoverImpulse` (20 N s) times the region factor (head 0.4, arm 0.6, leg 0.7): take-over, then the impulse is applied |

Defaults at this commit, N s per region [trunk, head and neck, arm, leg]: light `[15.0, 13.1, 14.1, 16.9]`, heavy
`[17.3, 16.6, 18.9, 22.3]` (`ANIM_PARAMS`, per-part override `partImpulse`). So a small impulse never moves a character that
is walking; it flinches. A bullet of about 20 N s on the trunk is a take-over. Hits through `InjuryDirector.applyHit` take
the same path (they call `character.applyImpulse` unless you pass `applyImpulse: false`). `anim.lastHit` and the
`flinch`, `stagger`, `takeover` events (`anim.events`, valid after `update()`) tell the host what happened; `anim.takeOver()`
forces it. Source: `animatedLocomotion.ts`, `docs/MOVING-REACTIONS-NOTES.md`.

Per step: `world.step()`, then `anim.update()`. Dispose `AnimatedLocomotion`, `AnimatedGetUp`, `InjuryDirector` and `Hands`
of a character before `world.removeCharacter` (the animated mode keeps the bodies kinematic and keeps them in a module
level set until disposed).

## 7. Large worlds: a floating origin

Jolt works in 32-bit floats. The error grows with the distance from the origin of the physics world. Measured here
(standing balance on a box ground, 300 steps, with and without a push; `tests/floatingOrigin.test.ts` keeps the 0, 1 km
and 20 km rows as limits): the largest distance between the two ends of a joint

| character's distance from the physics origin | joint separation |
|---|---|
| 0 | 0.002 mm |
| 1 km | 0.4 to 0.8 mm |
| 5 km | 4 to 7 mm |
| 20 km | 12 to 17 mm |
| 65 km | 24 to 39 mm |
| 200 km | 130 to 160 mm and the body collapses |

So keep the active characters within about 1 km of the physics origin and rebase before they leave it. The host keeps the
true position in doubles: `origin` (double) and everything it hands to ragdom is `trueWorld - origin`; everything it reads
back gets `origin` added. That applies to every position argument: `spawnCharacter`, `addStatic`, `addProp`, `moveProp`,
`raycast` origins, `applyImpulse` points, `applyHit` points, `Hands` targets and edges, ground queries, and to `poses`.
Rotations, velocities and impulses are unaffected.

There is no call that translates a whole world. What the tests cover:

1. **Rebase by respawn (supported).** When nothing needs continuity (everything is animated or standing): dispose your
   per-character objects, `removeCharacter` every character, `removeBody` every static and prop, set the new `origin`, add
   the statics and props again at `trueWorld - origin`, spawn the characters at their true feet position minus the origin
   with their heading. The state of the body (balance, wounds, falls, the get-up) starts over; the host decides what to carry
   over. The test checks that the character stands again at the same true position
   and that no body is left in the world.
2. **Rebase in place (tested for a standing, balancing character only).** Re-add the statics shifted, and for each part
   `world.backend.setBodyPose(body, position - shift, rotation)` (velocities stay). The test shifts a standing balancing
   character by 900 m and checks that it keeps standing at the shifted position with its joints closed. Anything that keeps
   world positions in its own state (a walk in progress, planned steps, a held grab, a get-up clip, kinematic animated
   bodies) was not tried: use 1 for those. The game that motivated this guide rebases only when no body is dynamic.

Not tested: ranges beyond 200 km, rebasing during a fall, with props in contact, or under `Hands` grips.

## 8. Many characters

Each `spawnCharacter` creates P bodies and J joints in one Jolt world (21 and 20 for the stock humanoid). All characters
share one world and one step, so one `world.step()` serves all.

Measured at this commit in node (a desktop CPU with other work running, so an order of magnitude; the INTEGRATION table has
1, 4 and 10 characters): a standing, balancing character costs about 0.4 ms per fixed step (40 characters: 15.4 ms per
step, 16.4 ms at the 95th percentile: all of a 60 Hz frame; animated walking costs less than the balance, about 0.08 ms
in the locomotion report).
`spawnCharacter` plus starting the balance took 0.4 to 1.1 ms; creating an `InjuryDirector`, `AnimatedLocomotion` and
`AnimatedGetUp` for a character took about 2 ms each time after a one-off 55 ms for the first (it builds the clip library);
`removeCharacter` took 0.14 ms and returned `bodyViews` to its previous count. Memory was not measured. There is no level of
detail and no sleeping scheme for distant characters: a host that wants a crowd keeps most of them as kinematic shadows
of its own animation (section 6) or despawns them out of range, and spawns on demand.

Despawn: dispose your objects for that character, then `world.removeCharacter(c)`. Keep a map from body id to your own
agent if you need one: `world.partOf(bodyId)` gives `{ character, part }` for any body in a contact or a ray hit.

## 9. Features in development

These are being added to the library at the time of writing and are not part of this guide yet. Do not rely on them; watch
the changelog and the README for their documentation.

- an external pose source (a host animation driving a character directly),
- rig fitting (fitting the rig to a host model's proportions),
- injury: killing a character and saving or restoring its injury state.

The features that are present now: free-fall, hands and grabbing, and reactions while moving; see the README for what
they do and their limits.
