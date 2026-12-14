/** Allocation and cost of the gravity-compensation feed-forward (no-op backend) and of the inertia-scaled gains, alone, after JIT warm-up. */
import v8 from 'node:v8';
import { createWorld } from '../../src/world/index.js';
import { holdPose } from '../../src/behaviours/index.js';
import { createGravityCompensation } from '../../src/muscles/gravityComp.js';
import { createInertiaGains } from '../../src/muscles/inertiaGains.js';
const heap = (): number => (v8.getHeapStatistics() as unknown as { total_allocated_bytes: number }).total_allocated_bytes;
const w = await createWorld({ seed: 1 });
w.addStatic({ shape: { kind: 'box', halfExtents: [50, 0.5, 50] }, position: [0, -0.5, 0] });
// eslint-disable-next-line @typescript-eslint/no-explicit-any
const ch: any = w.spawnCharacter({ position: [0, 0, 0] });
ch.behaviours.start(holdPose, { pose: 'crouch', tone: 1 }, { fadeIn: 0 });
for (let k = 0; k < 120; k++) w.step();
// eslint-disable-next-line @typescript-eslint/no-explicit-any
const fake: any = { addTorque() {} };
const gc = createGravityCompensation(fake, ch.rig, ch.bodies, { scale: 1 });
const drives = new Float32Array(ch.rig.jointCount * 3).fill(100);
const fr = ch.control, st = ch.states, co = ch.contacts;
const run = (n: number): void => { for (let k = 0; k < n; k++) gc.apply(fr, st, co, 1 / 60, drives, 0); };
const idle = (n: number): number => { let s = 0; for (let k = 0; k < n; k++) s += drives[k % 3]!; return s; };
for (let r = 0; r < 6; r++) {
  const a = heap(); const t = performance.now(); run(50000); const us = (performance.now() - t) / 50; const b = heap(); idle(50000); const c = heap();
  console.log(`round ${r}: apply ${((b - a) / 50000).toFixed(3)} B/call, ${us.toFixed(2)} us/call; idle loop ${((c - b) / 50000).toFixed(3)} B/iter`);
}
const ig = createInertiaGains(ch.rig, { reroot: true });
const runI = (n: number): void => { for (let k = 0; k < n; k++) { drives.fill(100); ig.apply(fr, st, co, 1 / 60, drives); } };
const fillOnly = (n: number): void => { for (let k = 0; k < n; k++) drives.fill(100); };
for (let r = 0; r < 8; r++) {
  const a = heap(); const t = performance.now(); runI(50000); const us = (performance.now() - t) / 50; const b = heap(); fillOnly(50000); const c = heap();
  console.log(`inertiaGains round ${r}: ${((b - a) / 50000).toFixed(3)} B/call, ${us.toFixed(2)} us/call; fill-only loop ${((c - b) / 50000).toFixed(3)} B/iter`);
}
w.dispose();
