/**
 * Push budget of a standing character (the table in src/behaviours/library/injury/INJURY.md, "Stagger and push budget").
 *   npx tsx scripts/injury-push-budget.ts --body 19|21 --mode shove|couple [--dirs back,forward,left,right]
 *     [--levels 10,20,...] [--seeds 1,...,10] [--hips 0.6] [--hit] [--stop 5]
 * Phase 2 standing body (flat ground, bodyBalanceB, held spawn pose, 1 s settle). One push at t = 1 s, horizontal,
 * in the character's frame (heading 0 faces +Z, left is +X):
 *   shove   J on spine_upper (split over the two upper trunk bodies on the 21-part body, as phase 2 does);
 *   couple  +k on spine_upper and −hips·k on the pelvis (net hips-complement: 0.4 k at hips 0.6).
 * `--hit`: an InjuryDirector and an 18 N·s chest bullet (damage 0.6, no instant kill) on the same step, the push on top.
 * A run "stays up" when the pelvis never drops below 0.6 of its height at the push within 4 s. Also reported: largest
 * horizontal pelvis travel (m) and largest chest tilt from its pose at the push (deg) over the 4 s, and whether bodyBalanceB reported balanceLost.
 * Levels go up until one has `--stop` or fewer of the seeds up. One JSON line per (direction, level).
 */
import { parseArgs } from 'node:util';
import { createWorld } from '../src/world/index.js';
import type { Character } from '../src/world/types.js';
import type { Vec3 } from '../src/core/types.js';
import { bodyBalanceB } from '../src/behaviours/library/balance2/index.js';
import { InjuryDirector } from '../src/behaviours/library/injury/index.js';
import { applyTrunkImpulse, createHumanoid } from '../src/rig/variants.js';
import { flatTerrain } from '../src/harness/scenarios/terrain.js';
import { holdSpawnPose, spawnOnTerrain } from '../src/harness/scenarios/terrainSpawn.js';

const { values } = parseArgs({ options: {
  body: { type: 'string', default: '19' }, mode: { type: 'string', default: 'shove' }, dirs: { type: 'string', default: 'back,forward,left,right' },
  levels: { type: 'string' }, seeds: { type: 'string', default: '1,2,3,4,5,6,7,8,9,10' }, hips: { type: 'string', default: '0.6' },
  hit: { type: 'boolean', default: false }, stop: { type: 'string', default: '5' },
}, strict: true });
const mode = values.mode as 'shove' | 'couple';
const hips = Number(values.hips);
const seeds = values.seeds!.split(',').map(Number);
const levels = (values.levels ?? (mode === 'shove' ? '10,15,20,25,30,35,40,45,50,60,70' : '20,30,40,50,60,70,80,90,100,120')).split(',').map(Number);
const def = values.body === '21' ? createHumanoid({ spineSegments: 4 }) : undefined;
const DIR: Record<string, Vec3> = { back: [0, 0, -1], forward: [0, 0, 1], left: [1, 0, 0], right: [-1, 0, 0] };
const S = 13;
/** World direction of a body's local +Y (quaternion x, y, z, w at offset 3 of its state). */
function upAxis(st: Float32Array, b: number): [number, number, number] {
  const o = b * S + 3, x = st[o]!, y = st[o + 1]!, z = st[o + 2]!, w = st[o + 3]!;
  return [2 * (x * y - w * z), 1 - 2 * (x * x + z * z), 2 * (y * z + w * x)];
}

async function once(seed: number, dir: Vec3, level: number): Promise<{ up: boolean; travel: number; tilt: number; lost: boolean }> {
  const world = await createWorld({ seed });
  const terrain = flatTerrain(world);
  const c: Character = spawnOnTerrain(world, terrain, { heading: 0, ...(def ? { definition: def } : {}) });
  c.behaviours.start(bodyBalanceB);
  holdSpawnPose(c);
  const d = values.hit ? new InjuryDirector(c) : null;
  for (let k = 0; k < 60; k++) { world.step(); d?.update(); }
  const pel = c.rig.partIndex('pelvis'), chest = c.rig.chest, st = c.sensors.states;
  const y0 = st[pel * S + 1]!, x0 = st[pel * S]!, z0 = st[pel * S + 2]!, u0 = upAxis(st, chest);
  if (d) d.applyHit({ part: 'spine_upper', direction: dir, impulse: 18, kind: 'bullet', damage: 0.6, lethal: false });
  if (mode === 'shove') applyTrunkImpulse(c, 'spine_upper', [dir[0] * level, 0, dir[2] * level]);
  else {
    applyTrunkImpulse(c, 'spine_upper', [dir[0] * level, 0, dir[2] * level]);
    c.applyImpulse(pel, [-dir[0] * level * hips, 0, -dir[2] * level * hips]);
  }
  let up = true, travel = 0, tilt = 0, lost = false;
  for (let k = 0; k < 240; k++) {
    world.step(); d?.update();
    for (const e of c.behaviours.events) if (e.type === 'balanceLost') lost = true;
    const y = st[pel * S + 1]!;
    if (y < 0.6 * y0) up = false;
    travel = Math.max(travel, Math.hypot(st[pel * S]! - x0, st[pel * S + 2]! - z0));
    const u = upAxis(st, chest);
    tilt = Math.max(tilt, Math.acos(Math.max(-1, Math.min(1, u[0] * u0[0] + u[1] * u0[1] + u[2] * u0[2]))) * 180 / Math.PI);
  }
  d?.dispose();
  world.dispose();
  return { up, travel, tilt, lost };
}

const stop = Number(values.stop);
for (const name of values.dirs!.split(',')) {
  const dir = DIR[name]!;
  for (const level of levels) {
    const rs = [];
    for (const seed of seeds) rs.push(await once(seed, dir, level));
    const up = rs.filter((r) => r.up).length;
    const med = (xs: number[]): number => { const s = [...xs].sort((a, b) => a - b); return s[s.length >> 1]!; };
    console.log(JSON.stringify({ body: values.body, mode, hips: mode === 'couple' ? hips : 0, hit: values.hit, dir: name, level, up, of: rs.length, lost: rs.filter((r) => r.lost).length,
      travelMedian: +med(rs.map((r) => r.travel)).toFixed(3), tiltMedian: +med(rs.map((r) => r.tilt)).toFixed(1) }));
    if (up <= stop) break;
  }
}
process.exit(0);
