/** Allocation of backend.step pieces (V8 counter, long loops): npx tsx scripts/dev/step-pieces.ts */
import v8 from 'node:v8';
import { createWorld } from '../../src/world/index.js';
import { bodyBalanceB } from '../../src/behaviours/library/index.js';
const heap = (): number => (v8.getHeapStatistics() as unknown as { total_allocated_bytes: number }).total_allocated_bytes;
const w = await createWorld({ seed: 1 });
w.addStatic({ shape: { kind: 'box', halfExtents: [50, 0.5, 50] }, position: [0, -0.5, 0] });
const ch = w.spawnCharacter({ position: [0, 0, 0] });
ch.behaviours.start(bodyBalanceB, {}, { fadeIn: 0 });
for (let k = 0; k < 300; k++) w.step();
// eslint-disable-next-line @typescript-eslint/no-explicit-any
const be: any = w.backend;
const N = 6000;
const measure = (name: string, f: () => void): void => {
  for (let i = 0; i < 1000; i++) f();
  let best = Infinity;
  for (let r = 0; r < 3; r++) { const a = heap(); for (let i = 0; i < N; i++) f(); best = Math.min(best, (heap() - a) / N); }
  console.log(`${name.padEnd(44)} ${best.toFixed(1).padStart(8)} B/call`);
};
measure('empty', () => {});
measure('backend.step(1/60)', () => be.step(1 / 60));
measure('snapshotVelocities', () => be.snapshotVelocities());
measure('collectStepForces', () => be.collectStepForces());
measure('finishContacts', () => be.finishContacts());
measure('clearPendingExternals', () => be.clearPendingExternals());
measure('jolt.Step(dt, 2)', () => be.jolt.Step(1 / 60, 2));
console.log('contacts in front buffer', be.front.count);
const l = be.listener;
const keep = { a: l.OnContactAdded, p: l.OnContactPersisted, v: l.OnContactValidate };
l.OnContactAdded = (): void => {}; l.OnContactPersisted = (): void => {};
measure('jolt.Step with no-op manifold callbacks', () => be.jolt.Step(1 / 60, 2));
l.OnContactAdded = keep.a; l.OnContactPersisted = keep.p;
let calls = 0;
const ca = l.OnContactAdded, cp = l.OnContactPersisted;
l.OnContactAdded = (a: number, b: number, m: number): void => { calls++; ca(a, b, m); };
l.OnContactPersisted = (a: number, b: number, m: number): void => { calls++; cp(a, b, m); };
be.jolt.Step(1 / 60, 2); console.log('manifold callbacks per Step', calls);
l.OnContactAdded = ca; l.OnContactPersisted = cp;
w.dispose();
