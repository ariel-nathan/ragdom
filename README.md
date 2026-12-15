# sinew

Physically simulated humanoid characters for browser games. The body is a ragdoll of rigid parts and joints
([Jolt Physics](https://github.com/jrouwe/JoltPhysics.js), WebAssembly) whose joints are driven by muscles (PD
controllers). On top of that sit behaviours that keep it standing, step to recover, fall, react to hits and wounds, bleed
out, get up again and walk. The core is TypeScript and engine-agnostic; an optional Three.js binding drives any skinned
model from the bodies and adds hit picking, colliders from meshes and a debug view.

**Demo and playground: <https://sinew.arielnathan.com>**

> **Status: pre-1.0, source-first.** The API will change without notice between commits. There is no stable release
> yet, and the package entry points currently point at the TypeScript sources (see [Install](#install)). "sinew" is
> the working name; the package is still called `active-ragdoll` in `package.json`.

## What it does today

- An active ragdoll of 19 parts (or 21 with a four-segment spine) with joint limits and PD muscles. Deterministic for
  a given seed and inputs (fixed 60 Hz step, seeded randomness, no per-step allocation in the behaviour code).
- Standing balance with recovery steps; an older balance controller is kept for comparison.
- Falls: a protective fall that settles to a resting pose, an airborne stage for drops and walk-offs (flail, orient,
  brace, landing by impact speed), and a relaxed rest.
- Hits and wounds: bullets, blunt, blade and blast hits become wounds with a bleed rate, arteries, bandaging, loss of
  consciousness, collapse and death, reported as typed events.
- Animated get-up from the ground (procedural key-pose clips fitted to the body, chosen by how the character lies).
- Animated walking from baked CC0 clips, with a hand-over to physics when pushed, hit or blocked, and graded reactions
  (light, medium, heavy) to hits while moving.
- Hands (finger poses, grab, hang, wall brace, ledge catch). Off unless a host creates them, and **not** wired into the
  Three.js binding or the package entry point yet.
- A Three.js binding: fixed-step driver with render interpolation, skeleton retargeting for any `SkinnedMesh`, a
  debug view, picking and shooting, colliders from meshes, typed events.
- A test suite and a set of scenario "judges" that measure behaviour quality, not just correctness (see
  [docs/DEVELOPMENT.md](docs/DEVELOPMENT.md)).

## Honest limits

- It is a research-grade library under heavy development, not a drop-in character controller. Expect rough edges, and
  expect behaviour to change as the judges are tightened.
- Walking is verified on flat ground, slopes up to 10 degrees and stairs in the harness; above about 1.5 m/s a hand-over
  to the balancer usually ends in a fall ([docs/ANIMATED-LOCOMOTION-NOTES.md](docs/ANIMATED-LOCOMOTION-NOTES.md)).
- Get-up is verified on flat ground and gentle slopes only ([docs/GETUP-NOTES.md](docs/GETUP-NOTES.md)).
- Cost: about 0.5 ms per 60 Hz step for one character on a desktop CPU (measured in Node, see
  [docs/INTEGRATION.md](docs/INTEGRATION.md)); ten cost about 4 ms. There is no level-of-detail or sleeping scheme for
  distant characters yet. Browser timings have not been measured.
- The Three.js skin is a baked copy of your model's meshes on flat rigid bones. Morph targets, bone-attached objects
  (sockets) and secondary bones such as fingers or twist bones are not carried over.
- The Three.js example page and the binding's rendering were built and tested headlessly. No browser run is part of the
  automated checks. Check your own page in a browser.
- No character models are included; the default look is a built-in mannequin. See the licensing note in
  [docs/INTEGRATION.md](docs/INTEGRATION.md).
- Not tested: other physics backends, Safari or Firefox, mobile devices, `three` versions other than 0.187.

## Install

There is no npm release yet. Use it from a checkout (a git dependency, a workspace, or a copied folder) with a bundler
that compiles TypeScript (Vite does). Physics comes from `jolt-physics` (a dependency); `three` is an optional peer
dependency, needed only for the Three.js binding, and is built and tested against 0.187.

```sh
git clone <this repository> sinew && cd sinew
npm ci                     # installs from the lockfile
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

A complete page that does this, with a debug-view toggle, is `sandbox/examples/three-basic.html` and `three-basic.ts`.
Conventions: SI units, Y up, a character faces +Z with its left side on +X.

## Using without a bundler

If you do not use a bundler or TypeScript toolchain (a plain `<script type="module">` page, an engine other than Three.js,
or a host that cannot compile TypeScript), see [docs/HOSTS.md](docs/HOSTS.md) and the prebuilt bundle described there.

## Documentation

| Document | What it covers |
|---|---|
| [docs/INTEGRATION.md](docs/INTEGRATION.md) | Loading your own model, conventions, the frame loop, performance, assets and licensing. |
| [docs/API.md](docs/API.md) | The public API of the core and of the Three.js binding. |
| [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md) | How a step runs (sensors, behaviours, muscles, backend), the modules and how behaviours compose. |
| [docs/DEVELOPMENT.md](docs/DEVELOPMENT.md) | Setting up, running tests and judges, conventions, adding a behaviour or a scenario. |
| [src/behaviours/AUTHORING.md](src/behaviours/AUTHORING.md) | Writing a behaviour: the contract, the rules, a worked example. |
| `docs/*-NOTES.md` | One design-and-measurements note per feature: [walking](docs/WALKING-NOTES.md), [animated locomotion](docs/ANIMATED-LOCOMOTION-NOTES.md), [clips](docs/CLIPS-NOTES.md), [get-up](docs/GETUP-NOTES.md), [rest](docs/REST-NOTES.md), [descent](docs/DESCENT-NOTES.md), [free fall](docs/FREEFALL-NOTES.md), [hands](docs/HANDS-NOTES.md), [reactions while moving](docs/MOVING-REACTIONS-NOTES.md), plus [injury](src/behaviours/library/injury/INJURY.md). |
| [CONTRIBUTING.md](CONTRIBUTING.md) | How to contribute, what a good change looks like. |
| [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md) | Third-party code and data and their licences. |

## Run the playground and the tests

```sh
npm run dev                # the playground (Vite) at http://localhost:5173
npm run build:sandbox      # production build of the playground and the Three.js example page
npm run typecheck          # tsc --noEmit
npm test                   # vitest
```

The behaviour judges (`npm run phase3:report`, `anim:report` and others) measure falls, balance, hit reactions, get-up
and walking over many seeds. They are not part of `npm test`; [docs/DEVELOPMENT.md](docs/DEVELOPMENT.md) says what each
one measures and what "no regression" means.

## Layout

```
src/            the core: world, rig, muscles, sensors, behaviours, backend (Jolt), skeleton retargeting
src/three/      the Three.js binding
sandbox/        the playground (a development tool) and sandbox/examples/ (small pages using the public API)
tests/          vitest
docs/           notes per feature, API, integration, architecture, development
scripts/        judges (reports) and benchmarks
```

## Contributing

Issues and pull requests are welcome; read [CONTRIBUTING.md](CONTRIBUTING.md) first. In short: keep the simulation
deterministic, run the judges that your change can affect, and never loosen a threshold to make a change pass. By taking
part you agree to the [Code of Conduct](CODE_OF_CONDUCT.md). Report security problems privately, as described in
[SECURITY.md](SECURITY.md).

## Licence

[MIT](LICENSE). Third-party code and data, including the CC0 animation clips the walking is baked from, are listed in
[THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md). Jolt Physics and three.js are MIT licensed.
