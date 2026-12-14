/**
 * Step time of today's 19-part body vs the spine4 variant (21 parts): N characters standing on bodyBalanceB with the
 * natural arms, flat ground, interleaved rounds so machine noise hits both alike.
 *   npx tsx scripts/dev/spine4-steptime.ts [--chars 1,8] [--steps 1200] [--rounds 3]
 */
import { parseArgs } from 'node:util';
import { createWorld } from '../../src/world/index.js';
import { bodyBalanceB } from '../../src/behaviours/library/balance2/index.js';
import { armsCounterbalance, PRIORITY } from '../../src/behaviours/index.js';
import { flatTerrain } from '../../src/harness/scenarios/terrain.js';
import { holdSpawnPose, spawnOnTerrain } from '../../src/harness/scenarios/terrainSpawn.js';
import { createHumanoid } from '../../src/rig/variants.js';

const { values } = parseArgs({ options: { chars: { type: 'string' }, steps: { type: 'string' }, rounds: { type: 'string' } }, strict: true });
const CHARS = (values.chars ?? '1,8').split(',').map(Number);
const STEPS = Number(values.steps ?? 1200), ROUNDS = Number(values.rounds ?? 3);

async function run(seg: 2 | 4, n: number): Promise<number> {
  const world = await createWorld({ seed: 1 });
  const terrain = flatTerrain(world);
  const definition = createHumanoid({ spineSegments: seg });
  for (let i = 0; i < n; i++) {
    const c = spawnOnTerrain(world, terrain, { x: 1.5 * i, heading: 0, definition });
    c.behaviours.start(bodyBalanceB);
    c.behaviours.start(armsCounterbalance, { style: 'natural' } as never, { priority: PRIORITY.upperBody });
    holdSpawnPose(c);
  }
  for (let k = 0; k < 120; k++) world.step(); // warm-up
  const t0 = performance.now();
  for (let k = 0; k < STEPS; k++) world.step();
  const ms = (performance.now() - t0) / STEPS;
  world.dispose?.();
  return ms;
}

for (const n of CHARS) {
  const t: Record<number, number[]> = { 2: [], 4: [] };
  for (let r = 0; r < ROUNDS; r++) for (const seg of [2, 4] as const) t[seg]!.push(await run(seg, n));
  const med = (a: number[]): number => [...a].sort((x, y) => x - y)[Math.floor(a.length / 2)]!;
  console.log(`${n} character(s): 19 parts ${med(t[2]!).toFixed(3)} ms/step, 21 parts ${med(t[4]!).toFixed(3)} ms/step (x${(med(t[4]!) / med(t[2]!)).toFixed(3)}; rounds ${t[2]!.map((x) => x.toFixed(3)).join('/')} vs ${t[4]!.map((x) => x.toFixed(3)).join('/')})`);
}
