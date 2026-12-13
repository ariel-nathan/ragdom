/**
 * Dev tool (not a test): the standing-balanced characters of the reach table WITHOUT any reach,
 * as the control for the per-case margins of the table.
 *
 *   npx tsx tests/integration/behaviours/tools/balanceControl.ts      (48 characters, one world)
 *   N=1 npx tsx tests/integration/behaviours/tools/balanceControl.ts  (one character)
 *
 * Each character on its own floor slab, bodyBalanceB underneath, 1.5 s settle, then 4 s standing.
 * Prints the minimum stability margin over the characters (min / median / max), the largest
 * capture-point excursion, and character 0's margin every 1/3 s.
 */
import { createWorld } from '../../../../src/world/index.js';
import type { Character } from '../../../../src/world/types.js';
import { BALANCED, BALANCE_SETTLE, spawnPosture } from '../reachTable.js';

const N = Number(process.env.N ?? 48);
const world = await createWorld({ seed: 21 });
const chs: Character[] = [];
for (let i = 0; i < N; i++) {
  world.addStatic({ name: 'floor', shape: { kind: 'box', halfExtents: [1.4, 0.5, 1.4] }, position: [3 * i, -0.5, 0], friction: 1 });
  chs.push(spawnPosture(world, BALANCED, 3 * i));
}
for (let k = 0; k < Math.round(BALANCE_SETTLE * 60); k++) world.step();
const mm = chs.map((c) => c.sensors.stabilityMargin);
const cp0 = chs.map((c) => [c.sensors.capturePoint[0]!, c.sensors.capturePoint[2]!]);
const ex = chs.map(() => 0);
const trace: string[] = [];
for (let k = 0; k < 240; k++) {
  world.step();
  chs.forEach((c, i) => {
    const f = c.sensors;
    mm[i] = Math.min(mm[i]!, f.stabilityMargin);
    ex[i] = Math.max(ex[i]!, Math.hypot(f.capturePoint[0]! - cp0[i]![0]!, f.capturePoint[2]! - cp0[i]![1]!));
    if (i === 0 && k % 20 === 0) trace.push((100 * f.stabilityMargin).toFixed(1));
  });
}
const s = [...mm].sort((a, b) => a - b);
console.log(`no reach, ${N} character(s): min stability margin (cm) min ${(100 * s[0]!).toFixed(1)} median ${(100 * s[N >> 1]!).toFixed(1)} max ${(100 * s[N - 1]!).toFixed(1)}; largest capture-point excursion ${(100 * Math.max(...ex)).toFixed(1)} cm`);
console.log(`character 0 margin every 1/3 s (cm): ${trace.join(' ')}`);
