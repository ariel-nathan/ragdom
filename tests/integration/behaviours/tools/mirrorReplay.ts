/**
 * Solver handedness with commands: world A runs armReach on a character; every frame the composed
 * command (pose, pose weight, tone, tone weight of all joints) is recorded, mirrored, and played
 * into the mirrored character in world B (no armReach there). Identical mirrored inputs; the
 * per-frame divergence of each body from the mirror of its partner is printed.
 * Usage: npx tsx tests/integration/behaviours/tools/mirrorReplay.ts site hand posture   (env VI = base iterations)
 */
import { createWorld } from '../../../../src/world/index.js';
import { armReach, defineBehaviour, PRIORITY } from '../../../../src/behaviours/index.js';
import { mirrorPose } from '../../../../src/behaviours/pose.js';
import { rigCache } from '../../../../src/behaviours/rigCache.js';
import { mirrorPosture, spawnPosture, type Posture } from '../reachTable.js';
const [site = 'thigh_outer_l', hand = 'left', posture = 'side'] = process.argv.slice(2);
const vi = Number(process.env.VI ?? 0);
const mk = async () => { const w = await createWorld({ seed: 21 }); if (vi) w.backend.setVelocityIterations?.(vi); return w; };
const wA = await mk(), wB = await mk();
const A = spawnPosture(wA, posture as Posture, 0), B = spawnPosture(wB, mirrorPosture(posture as Posture), 0);
const rig = A.rig, J = rig.jointCount, mj = rigCache(rig).mirror;
const pose = new Float32Array(4 * J), pw = new Float32Array(J), tone = new Float32Array(J), tw = new Float32Array(J);
let mvi = 0, msub = 0;
const recorder = defineBehaviour({ id: 'rec', doc: 'records the frame below', params: {}, create() { return { update(ctx) {
  const b = ctx.below; mirrorPose(rig, b.pose, pose);
  for (let j = 0; j < J; j++) { const m = mj[j]!; pw[m] = b.poseWeight[j]!; tone[m] = b.tone[j]!; tw[m] = b.toneWeight[j]!; }
  mvi = (b as any).minVelocityIterations ?? 0; msub = (b as any).minSubsteps ?? 0; return 'running'; } }; } });
const player = defineBehaviour({ id: 'play', doc: 'plays the recorded frame', params: {}, create() { return { update(ctx) {
  const o = ctx.out; o.pose.set(pose); o.poseWeight.set(pw); o.tone.set(tone); o.toneWeight.set(tw);
  if (mvi) (o as any).minVelocityIterations = mvi; if (msub) (o as any).minSubsteps = msub; return 'running'; } }; } });
A.behaviours.start(armReach, { target: 'part', site, hand } as never, { fadeIn: 0, priority: PRIORITY.upperBodyHigh });
A.behaviours.start(recorder, {}, { priority: 99, fadeIn: 0 });
B.behaviours.start(player, {}, { priority: 99, fadeIn: 0 });
const P = rig.partCount, mir = (n: string) => n.endsWith('_l') ? n.slice(0, -2) + '_r' : n.endsWith('_r') ? n.slice(0, -2) + '_l' : n;
const mp = Array.from({ length: P }, (_, p) => rig.partIndex(mir(rig.partNames[p]!)));
const line: string[] = [];
for (let k = 1; k <= 240; k++) {
  wA.step();  // A's behaviours run (recorder captures A's frame of this step) ...
  wB.step();  // ... and B plays it in the same step (one frame later than A would not be identical: see note)
  const s1 = A.sensors.states, s2 = B.sensors.states;
  let worst = 0, wp = '';
  for (let p = 0; p < P; p++) { const q = mp[p]!; const d = Math.hypot(s1[13 * p]! + s2[13 * q]!, s1[13 * p + 1]! - s2[13 * q + 1]!, s1[13 * p + 2]! - s2[13 * q + 2]!); if (d > worst) { worst = d; wp = rig.partNames[p]!; } }
  if (k % 6 === 0) line.push(`${(k / 60).toFixed(2)}:${(1000 * worst).toFixed(2)}mm ${wp}`);
}
console.log(`${site}/${hand} ${posture} vs mirrored, ${vi || 'default'} iterations, worst body divergence (mm):\n  ` + line.join('\n  '));
