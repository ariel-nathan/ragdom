/**
 * Step time of six bodyBalanceB characters standing (dev tool): median / p95 ms of world.step over 900 steps after 120
 * warm-up steps. Backend options from RAGDOM_BACKEND (JSON).   npx tsx scripts/dev/step-bench.ts
 */
import { createWorld } from '../../src/world/index.js';
import { bodyBalanceB } from '../../src/behaviours/library/balance2/index.js';

const w = await createWorld({ seed: 1 });
w.addStatic({ name: 'ground', shape: { kind: 'box', halfExtents: [50, 0.5, 50] }, position: [0, -0.5, 0], friction: 0.9 });
for (let i = 0; i < 6; i++) w.spawnCharacter({ position: [i * 1.5 - 3.75, 0, 0] }).behaviours.start(bodyBalanceB, {}, { fadeIn: 0 });
const t: number[] = [];
for (let k = 0; k < 1020; k++) {
  const t0 = performance.now();
  w.step();
  if (k >= 120) t.push(performance.now() - t0);
}
t.sort((a, b) => a - b);
console.log(`${process.env.RAGDOM_BACKEND ?? 'default'}: 6 chars, step median ${t[t.length >> 1]!.toFixed(3)} ms, p95 ${t[Math.floor(t.length * 0.95)]!.toFixed(3)} ms`);
w.dispose();
