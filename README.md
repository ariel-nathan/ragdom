# ragdom

Active ragdolls for the browser.

A ragdom character is a physics body with muscles. It balances, falls, reacts to hits, gets up and walks.
The core is TypeScript and does not depend on a render engine. A Three.js binding is included.

**Demo: <https://ragdom.arielnathan.com>**

> **Status:** pre-1.0. The API can change.

## Features

- Balance with recovery steps
- Protective falls and free fall
- Hit reactions, wounds and blood loss
- Get-up from the ground
- Walking, with physics control after a push or a hit
- Three.js binding: your model, hit picking and a debug view
- The same seed and inputs always give the same result

## Install

```sh
npm install ragdom three
```

`three` is necessary only for the Three.js binding.

## Quick start

```ts
import * as THREE from 'three';
import { RagdomSim, RagdomSkin, addGround, CharacterPicker, shoot } from 'ragdom/three';

const scene = new THREE.Scene();
const camera = new THREE.PerspectiveCamera(40, innerWidth / innerHeight, 0.1, 100);
camera.position.set(2.4, 1.5, 4.2);
camera.lookAt(0, 0.9, 0);
const renderer = new THREE.WebGLRenderer({ antialias: true });
renderer.setSize(innerWidth, innerHeight);
document.body.append(renderer.domElement);
scene.add(new THREE.HemisphereLight(0xffffff, 0x303642, 2));

const sim = await RagdomSim.create({ seed: 1 });
addGround(sim.world);
const hero = sim.spawn({ position: [0, 0, 0] });
RagdomSkin.create(hero, undefined, { parent: scene });

// Click the character to shoot it.
const picker = new CharacterPicker(sim);
renderer.domElement.addEventListener('pointerdown', (e) => {
  const hit = picker.pickPointer(camera, renderer.domElement, e.clientX, e.clientY);
  if (hit) shoot(hit, { kind: 'bullet' });
});

let last = performance.now();
renderer.setAnimationLoop((now) => {
  hero.update(Math.min((now - last) / 1000, 0.1));
  last = now;
  renderer.render(scene, camera);
});
```

Units are SI. Y is up. A character faces +Z.

## Documentation

- [Integration guide](docs/INTEGRATION.md): your model, the frame loop, performance
- [API](docs/API.md)
- [Architecture](docs/ARCHITECTURE.md)
- [Development](docs/DEVELOPMENT.md): tests and quality checks
- [Use without a bundler](docs/HOSTS.md)

## Development

```sh
git clone https://github.com/ariel-nathan/ragdom
cd ragdom
npm ci
npm run dev
```

`npm run dev` starts the playground at <http://localhost:5173>. `npm test` runs the tests.

## Limits

- Walking and get-up are tested on flat ground and small slopes only.
- One character costs approximately 0.5 ms for each step on a desktop CPU.
- Safari, Firefox and mobile devices are not tested.
- No character models are included. The default body is a mannequin.

## Contributing

We want your help. Bug reports, ideas, fixes and new behaviours are all welcome, and small changes are a good start.
Read [CONTRIBUTING.md](CONTRIBUTING.md), then open an issue or a pull request.

## Licence

[MIT](LICENSE). See [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md) for third-party code and data.
