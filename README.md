# sinew

Physically simulated humanoid characters for browser games. The body is a ragdoll made of rigid parts and joints
(Jolt Physics, WebAssembly) whose joints are driven by muscles (PD controllers). On top of that sit behaviours that
keep it standing, step to recover, fall, react to hits and wounds, bleed out, get up again and walk. The core is
TypeScript and engine-agnostic; a Three.js binding drives any skinned model from the bodies and gives you hit picking,
colliders from meshes and a debug view.

"sinew" is the working name. The package is still called `active-ragdoll` in `package.json`.

## Status

Source-only and unpublished: there is no npm release, and the package entry points (`.` and `./three`) point at the
TypeScript sources. Use it from a checkout (a git dependency, a workspace, or a copied folder) with a bundler that
compiles TypeScript (Vite does). Physics comes from `jolt-physics` (a dependency); `three` is an optional peer
dependency, needed only for the Three.js binding. The binding is built and tested against `three` 0.187.

## Install

```sh
npm install                  # in a checkout: installs jolt-physics, three (dev), vite, vitest, typescript
npm run typecheck            # tsc --noEmit
npm test                     # vitest
npm run build:sandbox        # builds the playground and the Three.js example page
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

## What works today

- Active ragdoll with 19 parts (or 21 with a four-segment spine), joint limits and PD muscles; deterministic for a
  given seed and inputs.
- Standing balance with recovery steps; a second, older balance controller is kept for comparison.
- Falls: a protective fall that settles to a resting pose, with a relaxed rest and variants.
- Hits and wounds: bullets, blunt, blade and blast hits become wounds with a bleed rate, arteries, bandaging, loss of
  consciousness, collapse and death, with typed events.
- Animated get-up from the ground (a set of clips fitted to the body, chosen by how the character lies).
- Animated walking from baked CC0 clips, with a hand-over to physics when pushed, hit or blocked.
- Three.js binding: fixed-step driver with render interpolation, skeleton retargeting for any SkinnedMesh, a debug
  view, picking and shooting, colliders from meshes, typed events.
- Tests for all of the above (`npm test`).

## Honest limits

- In development, not in the API yet: free-fall (controlled behaviour while airborne after a drop or a throw; there is no
  dedicated free-fall behaviour yet), hands that grab (props, ledges, other characters) and reactions while
  moving (a hit while walking hands the body to physics rather than staggering in stride).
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
- Not tested: other physics backends, Safari or Firefox, mobile devices, `three` versions other than 0.187.

## Layout

```
src/            the core: world, rig, muscles, behaviours, backend (Jolt), skeleton retargeting
src/three/      the Three.js binding
sandbox/        the playground (a development tool) and sandbox/examples/ (small pages using the public API)
tests/          vitest
docs/           notes per feature, API.md, INTEGRATION.md
scripts/        reports and benchmarks (scripts/three-bench.ts)
```

## Licence and assets

The repository has no licence file yet; decide on one before publishing. The baked walking clips come from the
Quaternius Universal Animation Library (CC0, see `docs/CLIPS-NOTES.md`). Jolt Physics is MIT licensed.
