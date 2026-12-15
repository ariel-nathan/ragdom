# sinew

Physically simulated humanoid characters for browser games. The body is a ragdoll made of rigid parts and joints
(Jolt Physics, WebAssembly) whose joints are driven by muscles (PD controllers). On top of that sit behaviours that
keep it standing, step to recover, fall, react to hits and wounds, bleed out, get up again and walk. The core is
TypeScript and engine-agnostic; a Three.js binding drives any skinned model from the bodies and gives you hit picking,
colliders from meshes and a debug view.

"sinew" is the working name. The package is still called `active-ragdoll` in `package.json`.

## Status

Unpublished: there is no npm release. The package entry points (`.` and `./three`) point at the TypeScript sources: use
them from a checkout (a git dependency, a workspace, or a copied folder) with a bundler that compiles TypeScript (Vite
does). Physics comes from `jolt-physics` (a dependency); `three` is an optional peer dependency, needed only for the
Three.js binding. The binding is built and tested against `three` 0.187.

**No bundler needed:** `npm run build:lib` writes ES modules to `dist/` (git-ignored) that a page can load as they are:

| file | contents | raw | gzip |
|---|---|---:|---:|
| `dist/sinew.js` | the renderer-free core, Jolt WASM inlined, no imports | 4,933 kB | 1,308 kB |
| `dist/sinew-wasm.js` + `dist/jolt-physics.wasm.wasm` | the same, the WASM as a separate file (keep it next to the `.js`) | 2,285 + 1,980 kB | 512 + 736 kB |
| `dist/sinew-three.js` | core plus the Three.js binding; `three` stays an import | 4,956 kB | 1,315 kB |
| `dist/types/` | `.d.ts` declarations | | |

Measured at this commit. Jolt is about two thirds of the size (its WASM alone is 2.0 MB); sinew's own code is about
0.9 MB minified, of which the baked animation clips (walk, get-up) are about 150 kB, so they are not split out. The
separate-WASM variant saves 14 % raw but only 5 % gzipped (base64 compresses well); its use is streaming compilation and
caching. A smoke test (`tests/lib-bundle.test.ts`) builds the bundles, scans them for import specifiers, loads them in
node and compares a scripted scene bit for bit with the source build. Loading in a real browser is not part of the
automated checks. A host with its own renderer and no Three.js: [docs/HOSTS.md](docs/HOSTS.md).

## Install

```sh
npm install                  # in a checkout: installs jolt-physics, three (dev), vite, vitest, typescript
npm run typecheck            # tsc --noEmit
npm test                     # vitest
npm run build:sandbox        # builds the playground and the Three.js example page
npm run build:lib            # builds dist/sinew.js and the other prebuilt bundles (see Status)
```

In your own project, depend on the checkout and import from `sinew/three` (once the package is named `sinew`; until
then the name is whatever `package.json` says) or straight from `src/three/index`.

## Quick start (Three.js)

```ts
import * as THREE from 'three';
import { SinewSim, SinewSkin, addGround, CharacterPicker, shoot, enableWalking } from 'sinew/three';

const scene = new THREE.Scene();
const camera = new THREE.PerspectiveCamera(40, innerWidth / innerHeight, 0.1, 100);
camera.position.set(2.4, 1.5, 4.2); camera.lookAt(0, 0.9, 0);
const renderer = new THREE.WebGLRenderer({ antialias: true });
document.body.append(renderer.domElement);
scene.add(new THREE.HemisphereLight(0xffffff, 0x303642, 2));

const sim = await SinewSim.create({ seed: 1 });         // loads Jolt, owns the world and the fixed-step clock
addGround(sim.world);                                   // a flat collider at y = 0 (draw your own floor)
const hero = sim.spawn({ position: [0, 0, 0] });        // standing, balancing, injury model on
const skin = SinewSkin.create(hero, undefined, { parent: scene });  // mannequin; pass a loaded model to use yours
const walker = enableWalking(hero);                     // opt-in: animated walking, physics takes over on a hit
hero.on('fallSettled', () => console.log('down'));

const picker = new CharacterPicker(sim);
renderer.domElement.addEventListener('pointerdown', (e) => {
  const hit = picker.pickPointer(camera, renderer.domElement, e.clientX, e.clientY);
  if (hit) shoot(hit, { kind: 'bullet' });              // a wound, a bleed and a reaction
});
addEventListener('keydown', (e) => { if (e.key === 'w') walker.walk(1.3); if (e.key === 's') walker.stop(); });

let last = performance.now();
renderer.setAnimationLoop((now) => {
  hero.update(Math.min((now - last) / 1000, 0.1));      // real frame time: fixed steps + render interpolation
  last = now;
  renderer.render(scene, camera);
});
```

A complete page that does this, with a debug-view toggle, is `sandbox/examples/three-basic.html` and
`three-basic.ts`. See [docs/INTEGRATION.md](docs/INTEGRATION.md) for loading your own model and the conventions, and
[docs/API.md](docs/API.md) for the API.

## Quick start (no Three.js)

```js
import { SinewSim } from './sinew.js';                       // dist/sinew.js, no bundler, no import map

const sim = await SinewSim.create({ seed: 1 });             // loads Jolt, owns the world and the fixed-step clock
sim.world.addStatic({ shape: { kind: 'box', halfExtents: [50, 0.5, 50] }, position: [0, -0.5, 0] });
const hero = sim.spawn({ position: [0, 0, 0] });
hero.addView({ update(frame) { /* frame: 7 floats per part (position, quaternion xyzw), interpolated */ }, dispose() {} });

let last = performance.now();
requestAnimationFrame(function tick(now) {
  sim.update((now - last) / 1000); last = now;              // 0..n fixed 1/60 s steps, then the views are posed
  requestAnimationFrame(tick);
});
```

The guide for such hosts (the fixed-step loop, conventions and axis conversion, the rig data, retargeting onto your own
skeleton, large worlds, many characters, what `AnimatedLocomotion` does to `applyImpulse`) is
[docs/HOSTS.md](docs/HOSTS.md).

## What works today

- Active ragdoll with 19 parts (or 21 with a four-segment spine), joint limits and PD muscles; deterministic for a
  given seed and inputs.
- Standing balance with recovery steps; a second, older balance controller is kept for comparison.
- Falls: a protective fall that settles to a resting pose, with a relaxed rest and variants.
- Hits and wounds: bullets, blunt, blade and blast hits become wounds with a bleed rate, arteries, bandaging, loss of
  consciousness, collapse and death, with typed events.
- Animated get-up from the ground (a set of clips fitted to the body, chosen by how the character lies).
- Animated walking from baked CC0 clips, with a hand-over to physics when pushed, hit or blocked.
- Free-fall: an airborne stage inside the protective fall (arms and legs flail, the body turns toward a survivable
  attitude, braces, lands by impact speed), with a judge (`npm run freefall:report`) and a Drop control in the playground
  (`docs/FREEFALL-NOTES.md`).
- Hands and grabbing: finger pose layer, grip budget (a hold breaks by load and fatigue), grab, hang, wall brace and
  ledge catch. Off unless a host creates a `Hands` object (`docs/HANDS-NOTES.md`).
- Reactions while moving: a hit on a walking or running character is graded by impulse and region: light flinch,
  medium stagger layered on the animation, heavy hand-over to physics; a wound hold with the arm, a limp, and a speed cap
  that falls while bleeding out (`docs/MOVING-REACTIONS-NOTES.md`).
- Three.js binding: fixed-step driver with render interpolation, skeleton retargeting for any SkinnedMesh, a debug
  view, picking and shooting, colliders from meshes, typed events.
- Tests for all of the above (`npm test`).

## Honest limits

- Free-fall: on the 19-part body 216 of 220 protective judge runs pass (platform drops from 0.3 to 5 m, slope drops,
  launched walk-offs, thrown spins; 22 scenarios, 10 seeds); the four failures are a head impact after a 5 m drop and
  after a backward spin, a joint-limit excess and a slow settle. The 21-part body was not tuned for it: 192 of 220. A
  small feet-first landing stands back up only with the `airRecover` fall option and a host that calls `recoverFromAir`
  (off by default). The judge uses synthetic releases, not a walking controller; the Drop control was not looked at in a
  browser.
- Hands: the brace helps against 40 and 75 N s pushes and is neutral at 60. A body pushed off a dry ledge topples
  away and is not caught (0 of 80); when the floor gives way before a lip the catch works every time but one hand usually
  breaks within 0.5 s and the wrist goes 6 to 8 degrees past its limits under the load. The drawn fingers on a bar are
  approximate. Hands are not wired into the Three.js binding or `SinewSim`: create `Hands` yourself.
- Reactions while moving: holding a thigh or shin with the hand while walking works only in part of the cases (the shin
  never; the standing reference holds thighs 20 of 20); a hand can sit up to 2 cm inside the thigh; for some wounds and speeds the hand
  arrives after the injury judge's 1.8 s deadline.
- In development, not documented here yet: an external pose source, rig fitting, and injury kill and serialise.
- Walking is verified on flat ground, slopes up to 10 degrees and stairs in the harness; above about 1.5 m/s a hand-over
  to the balancer usually ends in a fall. See `docs/ANIMATED-LOCOMOTION-NOTES.md`.
- Get-up is verified on flat ground and gentle slopes only (`docs/GETUP-NOTES.md`).
- One character costs about 0.5 ms per 60 Hz step on a desktop CPU (measured, see `docs/INTEGRATION.md`); ten cost
  about 4 ms. There is no level-of-detail or sleeping scheme for distant characters yet.
- The Three.js skin is a baked copy of your model's meshes on flat rigid bones. Morph targets, bone-attached objects
  (sockets) and secondary bones such as fingers or twist bones are not carried over; the rig's 19 or 21 bodies move
  the model, fingers follow their hand.
- The Three.js example page and the binding's rendering were built and tested headlessly. No browser run is part of
  the automated checks. Check your own page in a browser.
- No character models are included (see the licensing note in `docs/INTEGRATION.md`). The default look is a
  built-in mannequin.
- Not tested: other physics backends, Safari or Firefox, mobile devices, `three` versions other than 0.187, the
  prebuilt bundles in any browser.

## Layout

```
src/            the core: world, rig, muscles, behaviours, backend (Jolt), skeleton retargeting
src/three/      the Three.js binding
sandbox/        the playground (a development tool) and sandbox/examples/ (small pages using the public API)
tests/          vitest
docs/           notes per feature, API.md, INTEGRATION.md (Three.js hosts), HOSTS.md (hosts without Three.js)
scripts/        reports and benchmarks (scripts/three-bench.ts), the bundle build (scripts/build-lib.mjs)
dist/           output of npm run build:lib (git-ignored)
```

## Licence and assets

The repository has no licence file yet; decide on one before publishing. The baked walking clips come from the
Quaternius Universal Animation Library (CC0, see `docs/CLIPS-NOTES.md`). Jolt Physics is MIT licensed.
