/**
 * Allocation per backend call (Jolt WASM bindings). Counts the calls of one world step (bodyBalanceB + armReach),
 * keeps one argument set per method, then replays each method alone 20000 times after warm-up and reads V8's
 * total_allocated_bytes around the loop (the counter itself costs ~100 kB per read, so only long loops are
 * meaningful). Mutating calls replay with the same values; `step` is measured over whole world steps instead.
 * npx tsx scripts/dev/alloc-calls.ts
 */
import v8 from 'node:v8';
import { createWorld } from '../../src/world/index.js';
import { bodyBalanceB } from '../../src/behaviours/library/index.js';
import { armReach } from '../../src/behaviours/index.js';
const heap = (): number => (v8.getHeapStatistics() as unknown as { total_allocated_bytes: number }).total_allocated_bytes;
const w = await createWorld({ seed: 1 });
w.addStatic({ shape: { kind: 'box', halfExtents: [50, 0.5, 50] }, position: [0, -0.5, 0] });
const ch = w.spawnCharacter({ position: [0, 0, 0] });
ch.behaviours.start(bodyBalanceB, {}, { fadeIn: 0 });
ch.behaviours.start(armReach, { site: 'chest_l', hand: 'right' }, { fadeIn: 0.1 });
for (let k = 0; k < 300; k++) w.step();
const be = w.backend as unknown as Record<string, (...a: unknown[]) => unknown>;
const names = new Set<string>();
for (let p: object | null = Object.getPrototypeOf(be); p && p !== Object.prototype; p = Object.getPrototypeOf(p)) for (const k of Object.getOwnPropertyNames(p)) names.add(k);
const calls = new Map<string, number>(), args = new Map<string, unknown[]>(), orig = new Map<string, (...a: unknown[]) => unknown>();
let depth = 0;
for (const k of names) {
  if (k === 'constructor' || typeof be[k] !== 'function') continue;
  const f = be[k]!.bind(be);
  orig.set(k, f);
  be[k] = (...a: unknown[]): unknown => {
    if (depth === 0) { calls.set(k, (calls.get(k) ?? 0) + 1); if (!args.has(k)) args.set(k, a); }
    depth++;
    try { return f(...a); } finally { depth--; }
  };
}
const N = 60;
for (let k = 0; k < N; k++) w.step();
for (const [k, f] of orig) be[k] = f; // unwrap
// whole step
for (let k = 0; k < 200; k++) w.step();
let h0 = heap();
for (let k = 0; k < 2000; k++) w.step();
const stepTotal = (heap() - h0) / 2000;
console.log(`world step total: ${stepTotal.toFixed(0)} B/step`);
const rows: { k: string; perCall: number; perStep: number; cps: number }[] = [];
for (const [k, n] of calls) {
  if (k === 'step') continue;
  const a = args.get(k)!, f = orig.get(k)!;
  const M = 20000;
  for (let i = 0; i < 2000; i++) f(...a);
  h0 = heap();
  for (let i = 0; i < M; i++) f(...a);
  const pc = (heap() - h0) / M;
  rows.push({ k, perCall: pc, cps: n / N, perStep: pc * n / N });
}
rows.sort((x, y) => y.perStep - x.perStep);
let sum = 0;
for (const r of rows) { sum += r.perStep; console.log(`${r.k.padEnd(24)} ${r.perCall.toFixed(1).padStart(8)} B/call  ${r.cps.toFixed(1).padStart(6)} calls/step  ${r.perStep.toFixed(0).padStart(7)} B/step`); }
{ // backend.step alone (the character keeps standing on its last motor targets)
  const st = orig.get('step')!, a = args.get('step') ?? [1 / 60];
  for (let i = 0; i < 200; i++) st(...a);
  const h1 = heap();
  for (let i = 0; i < 3000; i++) st(...a);
  const pc = (heap() - h1) / 3000;
  sum += pc;
  console.log(`${'step (backend)'.padEnd(24)} ${pc.toFixed(1).padStart(8)} B/call     1.0 calls/step  ${pc.toFixed(0).padStart(7)} B/step`);
}
console.log(`sum of replayed calls: ${sum.toFixed(0)} B/step; remainder outside backend calls (behaviours, sensors, world JS): ${(stepTotal - sum).toFixed(0)} B/step`);
w.dispose();
