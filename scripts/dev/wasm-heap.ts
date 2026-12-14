/**
 * WASM and JS heap over a long run: one character standing with bodyBalanceB + armReach (the setup of
 * alloc-calls.ts) on flat ground, sampled once per simulated minute.
 *   WASM: HEAP8.length (linear memory size; only grows) and malloc'd bytes = JoltInterface.sGetTotalMemory()
 *         - sGetFreeMemory() (mallinfo based).
 *   JS:   V8 total_allocated_bytes per step over the minute (each read costs ~100 kB, i.e. < 30 B/step here).
 * npx tsx scripts/dev/wasm-heap.ts [minutes=10]
 */
import v8 from 'node:v8';
import { createWorld } from '../../src/world/index.js';
import { loadJolt } from '../../src/backend/jolt/loader.js';
import { bodyBalanceB } from '../../src/behaviours/library/index.js';
import { armReach } from '../../src/behaviours/index.js';

const minutes = Number(process.argv[2] ?? 10);
const J = (await loadJolt()) as unknown as {
  HEAP8: Int8Array;
  JoltInterface: { prototype: { sGetTotalMemory(): number; sGetFreeMemory(): number } };
};
const used = (): number => J.JoltInterface.prototype.sGetTotalMemory() - J.JoltInterface.prototype.sGetFreeMemory();
const alloc = (): number => (v8.getHeapStatistics() as unknown as { total_allocated_bytes: number }).total_allocated_bytes;

const w = await createWorld({ seed: 1 });
w.addStatic({ shape: { kind: 'box', halfExtents: [50, 0.5, 50] }, position: [0, -0.5, 0] });
const ch = w.spawnCharacter({ position: [0, 0, 0] });
ch.behaviours.start(bodyBalanceB, {}, { fadeIn: 0 });
ch.behaviours.start(armReach, { site: 'chest_l', hand: 'right' }, { fadeIn: 0.1 });
for (let k = 0; k < 60; k++) w.step();

const kb = (b: number): string => (b / 1024).toFixed(1);
console.log('min   HEAP8 kB   malloc used kB   d used kB   JS B/step   pelvis y');
const used0 = used();
let prevUsed = used0;
const stepsPerMin = 3600;
const pose = new Float32Array(7 * ch.bodies.length);
const pelvisY = (): number => { w.backend.readPoses(ch.bodies, pose); return pose[1]!; };
console.log(`${'0'.padStart(3)} ${kb(J.HEAP8.length).padStart(10)} ${kb(used0).padStart(16)} ${'-'.padStart(11)} ${'-'.padStart(11)} ${pelvisY().toFixed(3).padStart(10)}`);
for (let m = 1; m <= minutes; m++) {
  const a0 = alloc();
  for (let k = 0; k < stepsPerMin; k++) w.step();
  const perStep = (alloc() - a0) / stepsPerMin;
  const u = used();
  console.log(`${String(m).padStart(3)} ${kb(J.HEAP8.length).padStart(10)} ${kb(u).padStart(16)} ${kb(u - prevUsed).padStart(11)} ${perStep.toFixed(0).padStart(11)} ${pelvisY().toFixed(3).padStart(10)}`);
  prevUsed = u;
}
console.log(`malloc used growth over ${minutes} min after the first second: ${kb(used() - used0)} kB`);
w.dispose();
