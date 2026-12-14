/** Dev: per joint, the fraction of frames (from 3 s to the fall or 15 s) where the locomotion feed-forward is clamped at
 *  its torque limit, and the mean request/limit while clamped; split by phase (DS / SS). Pure physics unless --params.
 *    tsx scripts/dev/loco-ffclamp.ts <v> [seed] [params JSON] [count until t] */
import { createWorld } from '../../src/world/index.js';
import { flatTerrain } from '../../src/harness/scenarios/terrain.js';
import { spawnOnTerrain } from '../../src/harness/scenarios/terrainSpawn.js';
import { CharacterController } from '../../src/behaviours/library/locomotion/index.js';
const V = +(process.argv[2] ?? '1'), seed = +(process.argv[3] ?? '1'), extra = JSON.parse(process.argv[4] ?? '{}'), tEnd = +(process.argv[5] ?? '15');
const world = await createWorld({ seed });
const c = spawnOnTerrain(world, flatTerrain(world), { heading: 0 });
const cc = new CharacterController(c, { params: { recoverHandOver: 0, ...extra } as never });
const J = c.rig.jointCount, n = [0, 0], hit = [new Float64Array(J), new Float64Array(J)], over = [new Float64Array(J), new Float64Array(J)];
let fell = -1;
for (let i = 0; i < 60 * 15; i++) {
  const t = i / 60; cc.setVelocity(0, t > 1 ? V : 0);
  world.step(); cc.update();
  if (cc.state.mode === 'fallen' || c.sensors.com[1]! < 0.6) { fell = t; break; }
  const d = cc.loco?.debug;
  if (!d || t < 3 || t > tEnd) continue;
  const ph = d.phase === 1 ? 1 : 0; n[ph]!++;
  for (let j = 0; j < J; j++) if (d.ffRatio[j]! > 1) { hit[ph]![j]!++; over[ph]![j]! += d.ffRatio[j]!; }
  if (ph === 0 && process.env.FFDBG) for (const [k, nm] of [[0, 'ankle_l'], [1, 'ankle_r']] as const) {
    const r = d.ffRatio[c.rig.jointIndex(nm)]!;
    if (r <= 1) continue;
    const f = k === 0 ? c.sensors.footL : c.sensors.footR, o = k === 0 ? c.sensors.footR : c.sensors.footL;
    console.log(`  t ${t.toFixed(2)} ${nm} x${r.toFixed(2)} ${f.position[2]! > o.position[2]! ? 'LEADING' : 'trailing'} load ${f.load.toFixed(2)} contact ${+f.contact} pelvisVy ${c.sensors.states[c.rig.pelvis * 13 + 8]!.toFixed(2)} pelY ${c.sensors.states[c.rig.pelvis * 13 + 1]!.toFixed(3)} dsT ${(d.dsTime).toFixed(2)}`);
  }
}
console.log(`v ${V} seed ${seed}: ${fell < 0 ? 'held 15 s' : `fell at ${fell.toFixed(2)} s`}; frames DS ${n[0]} SS ${n[1]}`);
for (let j = 0; j < J; j++) {
  const a = hit[0]![j]!, b = hit[1]![j]!;
  if (a + b === 0) continue;
  console.log(`  ${c.rig.jointNames[j]!.padEnd(12)} DS ${(a / Math.max(1, n[0]!)).toFixed(2)} (x${a ? (over[0]![j]! / a).toFixed(2) : '-'})  SS ${(b / Math.max(1, n[1]!)).toFixed(2)} (x${b ? (over[1]![j]! / b).toFixed(2) : '-'})`);
}
