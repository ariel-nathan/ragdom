// Dev: search one leg's hip (flex, abd, rot) and knee for a pose so that the leg rests on the floor (no part below, knee /
// shin low) — for authoring folded legs.  npx tsx scripts/dev/gu-legsearch.ts '<json as gu-pose>' l|r [kneeMin kneeMax]
import { createRigInfo } from '../../src/rig/rigInfo.js';
import { defaultHumanoid } from '../../src/rig/variants.js';
import { forwardKinematics, jointWorldPosition } from '../../src/behaviours/kinematics.js';
import { writeJointDofs } from '../../src/behaviours/anatomy.js';
import { eulerYPT } from '../../src/behaviours/library/getup/author.js';
import { partLowestY } from '../../src/behaviours/library/getup/geom.js';
const rig = createRigInfo(defaultHumanoid());
const a = JSON.parse(process.argv[2]!) as { rot: number[]; y: number; pose: Record<string, number[]> };
const side = process.argv[3] ?? 'r', k0 = Number(process.argv[4] ?? 60), k1 = Number(process.argv[5] ?? 130);
const D = Math.PI / 180;
const pose = new Float32Array(4 * rig.jointCount); for (let j = 0; j < rig.jointCount; j++) pose[4 * j + 3] = 1;
for (const [n, v] of Object.entries(a.pose)) writeJointDofs(rig, pose, rig.jointIndex(n), [(v[0] ?? 0) * D, (v[1] ?? 0) * D, (v[2] ?? 0) * D], true);
const rot = new Float64Array(4); eulerYPT(a.rot[0]!, a.rot[1]!, a.rot[2]!, rot, 0, a.rot[3] ?? 0);
const st = new Float64Array(7 * rig.partCount);
const parts = ['thigh_', 'shin_', 'foot_'].map((n) => rig.partIndex(n + side));
const hip = rig.jointIndex('hip_' + side), knee = rig.jointIndex('knee_' + side), kp = new Float64Array(3);
const res: [number, string][] = [];
for (let f = -10; f <= 120; f += 10) for (let ab = -30; ab <= 50; ab += 10) for (let r = -50; r <= 50; r += 10) for (let k = k0; k <= k1; k += 10) {
  writeJointDofs(rig, pose, hip, [f * D, ab * D, r * D], true); writeJointDofs(rig, pose, knee, [k * D], true);
  forwardKinematics(rig, pose, [0, a.y, 0], rot, st, 7);
  const lows = parts.map((p) => partLowestY(rig, st, 7, p));
  if (Math.min(...lows) < -0.005) continue;
  jointWorldPosition(rig, st, knee, kp, 7);
  // cost: knee and shin low (resting on the floor), foot low
  res.push([kp[1]! + lows[1]! + 0.5 * lows[2]!, `hip [${f},${ab},${r}] knee ${k}: lows ${lows.map((x) => x.toFixed(3)).join(' ')} knee (${kp[0]!.toFixed(2)},${kp[1]!.toFixed(2)},${kp[2]!.toFixed(2)})`]);
}
res.sort((x, y) => x[0] - y[0]);
for (const r of res.slice(0, 8)) console.log(r[1]);
