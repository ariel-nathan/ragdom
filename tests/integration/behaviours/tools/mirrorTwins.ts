/** Usage: [FI=0.1] [ALL=1 K0= K1=] npx tsx tests/integration/behaviours/tools/mirrorTwins.ts site hand posture
 *  Both worlds run armReach (mirrored site and hand); per frame: state divergence and command divergence (deg). */
import { createWorld } from '../../../../src/world/index.js';
import { armReach, defineBehaviour, PRIORITY } from '../../../../src/behaviours/index.js';
import { mirrorPose } from '../../../../src/behaviours/pose.js';
import { mirrorPosture, spawnPosture, type Posture } from '../reachTable.js';
const [site = 'thigh_outer_l', hand = 'left', posture = 'side'] = process.argv.slice(2);
const ms = (s: string) => s.endsWith('_l') ? s.slice(0, -2) + '_r' : s.endsWith('_r') ? s.slice(0, -2) + '_l' : s;
const vi = Number(process.env.VI ?? 0);
const mk = async () => { const w = await createWorld({ seed: 21 }); if (vi) w.backend.setVelocityIterations?.(vi); return w; };
const wA = await mk(), wB = await mk();
const A = spawnPosture(wA, posture as Posture, 0), B = spawnPosture(wB, mirrorPosture(posture as Posture), 0);
const rig = A.rig, J = rig.jointCount;
const cA = new Float32Array(4 * J), cB = new Float32Array(4 * J), mA = new Float32Array(4 * J);
const rec = (dst: Float32Array) => defineBehaviour({ id: 'rec', doc: 'rec', params: {}, create() { return { update(ctx) { dst.set(ctx.below.pose); return 'running'; } }; } });
A.behaviours.start(armReach, { target: 'part', site, hand } as never, { fadeIn: Number(process.env.FI ?? 0), priority: PRIORITY.upperBodyHigh });
B.behaviours.start(armReach, { target: 'part', site: ms(site), hand: hand === 'left' ? 'right' : hand === 'right' ? 'left' : hand } as never, { fadeIn: Number(process.env.FI ?? 0), priority: PRIORITY.upperBodyHigh });
A.behaviours.start(rec(cA), {}, { priority: 99, fadeIn: 0 }); B.behaviours.start(rec(cB), {}, { priority: 99, fadeIn: 0 });
const P = rig.partCount;
const mp = Array.from({ length: P }, (_, p) => rig.partIndex(ms(rig.partNames[p]!)));
const ev: string[] = [];
for (let k = 1; k <= 240; k++) {
  wA.step(); wB.step();
  for (const [n, ch] of [['A', A], ['B', B]] as const) for (const e of ch.behaviours.events) if (e.behaviour === 'armReach' && e.type !== 'started') ev.push(`${n}:${e.type}@${(k / 60).toFixed(2)}`);
  const s1 = A.sensors.states, s2 = B.sensors.states;
  let ws = 0; for (let p = 0; p < P; p++) { const q = mp[p]!; ws = Math.max(ws, Math.hypot(s1[13 * p]! + s2[13 * q]!, s1[13 * p + 1]! - s2[13 * q + 1]!, s1[13 * p + 2]! - s2[13 * q + 2]!)); }
  mirrorPose(rig, cA, mA);
  let wc = 0, wj = '';
  for (let j = 0; j < J; j++) { const d = Math.abs(mA[4*j]! * cB[4*j]! + mA[4*j+1]! * cB[4*j+1]! + mA[4*j+2]! * cB[4*j+2]! + mA[4*j+3]! * cB[4*j+3]!); const a = 2 * Math.acos(Math.min(1, d)) * 180 / Math.PI; if (a > wc) { wc = a; wj = rig.jointNames[j]!; } }
  if (k % 6 === 0 || (process.env.ALL && k >= Number(process.env.K0 ?? 0) && k < Number(process.env.K1 ?? 60))) console.log(`${(k / 60).toFixed(3)} state ${(1000 * ws).toFixed(3)}mm  cmd ${wc.toFixed(4)}deg ${wj}`);
}
console.log(ev.join(' '));
