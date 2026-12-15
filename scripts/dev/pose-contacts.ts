/**
 * Dev: self-overlap of a named pose (FK, pelvis fixed): every arm capsule (upper arm, forearm, hand) against every other
 * non-adjacent part, signed surface distance (mm, negative = overlap), the closest few.
 *   npx tsx scripts/dev/pose-contacts.ts foetal ['{"shoulder":{...}}']
 */
import { createHumanoid, createRigInfo } from '../../src/rig/index.js';
import { forwardKinematics } from '../../src/behaviours/kinematics.js';
import { definePose, namedPose, POSE_SPECS, type PoseName } from '../../src/behaviours/index.js';
const rig = createRigInfo(createHumanoid());
const name = (process.argv[2] ?? 'foetal') as PoseName;
// optional override merged over the named spec: npx tsx scripts/dev/pose-contacts.ts foetal '{"shoulder":{"flexion":70,"abduction":-10}}'
const pose = process.argv[3] ? definePose(rig, { ...POSE_SPECS[name], ...JSON.parse(process.argv[3]) }) : namedPose(rig, name);
const st = new Float64Array(7 * rig.partCount);
const rp = rig.partRestPosition, pl = rig.pelvis;
forwardKinematics(rig, pose, [rp[3 * pl]!, rp[3 * pl + 1]!, rp[3 * pl + 2]!], [0, 0, 0, 1], st, 7);
type V = [number, number, number];
const qrot = (q: ArrayLike<number>, o: number, v: V, inv = false): V => {
  const x = inv ? -q[o]! : q[o]!, y = inv ? -q[o + 1]! : q[o + 1]!, z = inv ? -q[o + 2]! : q[o + 2]!, w = q[o + 3]!;
  const tx = 2 * (y * v[2] - z * v[1]), ty = 2 * (z * v[0] - x * v[2]), tz = 2 * (x * v[1] - y * v[0]);
  return [v[0] + w * tx + y * tz - z * ty, v[1] + w * ty + z * tx - x * tz, v[2] + w * tz + x * ty - y * tx];
};
function sdf(i: number, p: V): number {
  const s = rig.def.parts[i]!.shape, o = 7 * i;
  const l = qrot(st, o + 3, [p[0] - st[o]!, p[1] - st[o + 1]!, p[2] - st[o + 2]!], true);
  if (s.kind === 'box') { const q = [Math.abs(l[0]) - s.halfExtents[0], Math.abs(l[1]) - s.halfExtents[1], Math.abs(l[2]) - s.halfExtents[2]]; return Math.hypot(Math.max(q[0]!, 0), Math.max(q[1]!, 0), Math.max(q[2]!, 0)) + Math.min(Math.max(q[0]!, q[1]!, q[2]!), 0); }
  if (s.kind === 'capsule') { const y = Math.max(-s.halfHeight, Math.min(s.halfHeight, l[1])); return Math.hypot(l[0], l[1] - y, l[2]) - s.radius; }
  if (s.kind === 'sphere') return Math.hypot(l[0], l[1], l[2]) - s.radius;
  return Infinity;
}
const out: [string, number][] = [];
for (let a = 0; a < rig.partCount; a++) {
  const s = rig.def.parts[a]!.shape;
  if (s.kind !== 'capsule' || !/^(upperarm|forearm|hand)/.test(rig.partNames[a]!)) continue;
  for (let b = 0; b < rig.partCount; b++) {
    if (b === a || rig.partParent[a] === b || rig.partParent[b] === a) continue;
    let m = Infinity;
    for (let k = 0; k <= 60; k++) {
      const w = qrot(st, 7 * a + 3, [0, -s.halfHeight + (2 * s.halfHeight * k) / 60, 0]);
      m = Math.min(m, sdf(b, [st[7 * a]! + w[0], st[7 * a + 1]! + w[1], st[7 * a + 2]! + w[2]]) - s.radius);
    }
    out.push([`${rig.partNames[a]} / ${rig.partNames[b]}`, m]);
  }
}
out.sort((x, y) => x[1] - y[1]);
for (const [n, d] of out.slice(0, 12)) console.log(n.padEnd(32), (1000 * d).toFixed(1), 'mm');
