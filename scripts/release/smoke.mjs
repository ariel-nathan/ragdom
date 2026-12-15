/**
 * Consumer smoke test, plain Node ESM (also run against the TypeScript sources through tsx, to prove the bundle behaves like them).
 *
 *   node smoke.mjs <core specifier> [<three binding specifier>]
 *
 * Imports the entries, checks that importing them has no side effects (no globals added, no WebAssembly instantiated),
 * creates a world, steps a standing character 120 times, and prints a hash of every body pose as one JSON line.
 * Specifiers are bare package specifiers (`sinew-ragdoll`) or relative file paths (`./src/index.ts`, with tsx).
 */
import { pathToFileURL } from 'node:url';

const [coreSpec, threeSpec] = process.argv.slice(2);
if (!coreSpec) { console.error('usage: smoke.mjs <core> [<three binding>]'); process.exit(2); }
const load = (s) => import(s.startsWith('.') ? pathToFileURL(s).href : s);

let instantiated = 0;
for (const k of ['instantiate', 'instantiateStreaming']) {
  const orig = WebAssembly[k]; WebAssembly[k] = (...a) => { instantiated++; return orig.apply(WebAssembly, a); };
}
const Instance = WebAssembly.Instance;
WebAssembly.Instance = new Proxy(Instance, { construct(t, a) { instantiated++; return Reflect.construct(t, a); } });
const globalsBefore = new Set(Reflect.ownKeys(globalThis));

/** FNV-1a over the bytes of a Float32Array. */
const fnv = (f32) => {
  const b = new Uint8Array(f32.buffer, f32.byteOffset, f32.byteLength);
  let h = 0x811c9dc5;
  for (let i = 0; i < b.length; i++) { h ^= b[i]; h = Math.imul(h, 0x01000193) >>> 0; }
  return h.toString(16).padStart(8, '0');
};

const core = await load(coreSpec);
const three = threeSpec ? await load(threeSpec) : null;
const added = Reflect.ownKeys(globalThis).filter((k) => !globalsBefore.has(k)).map(String);
if (added.length > 0) throw new Error(`importing added globals: ${added.join(', ')}`);
if (instantiated > 0) throw new Error('importing instantiated WebAssembly (the module must load Jolt lazily)');

for (const name of ['createWorld', 'HUMANOID', 'FIXED_DT', 'POSE_STRIDE', 'createJoltBackend']) {
  if (core[name] === undefined) throw new Error(`core entry has no export ${name}`);
}
const world = await core.createWorld({ seed: 1 });
world.addStatic({ name: 'ground', shape: { kind: 'box', halfExtents: [50, 0.5, 50] }, position: [0, -0.5, 0], friction: 0.9 });
const c = world.spawnCharacter({ position: [0, 0, 0] });
for (let i = 0; i < 120; i++) world.step();
const poses = world.readPoses();
const hash = fnv(poses);
const head = c.rig.def.parts?.length ?? c.bodies.length;
const out = { coreExports: Object.keys(core).length, parts: head, steps: world.stepCount, hash };

if (three) {
  for (const name of ['SinewSim', 'SinewSkin', 'addGround', 'CharacterPicker', 'shoot']) {
    if (three[name] === undefined) throw new Error(`three entry has no export ${name}`);
  }
  const sim = await three.SinewSim.create({ seed: 1 });
  three.addGround(sim.world);
  sim.spawn({ position: [0, 0, 0] });
  for (let i = 0; i < 120; i++) sim.update(core.FIXED_DT);
  out.threeExports = Object.keys(three).length;
  out.threeHash = fnv(sim.world.readPoses());
}
if (!/^[0-9a-f]{8}$/.test(hash) || poses.some((x) => !Number.isFinite(x))) throw new Error('bad poses');
console.log(JSON.stringify(out));
