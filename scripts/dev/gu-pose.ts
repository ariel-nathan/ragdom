// Dev: FK of one authored pose (pelvis y and rot given) and the lowest point of every part (for authoring lying / sitting
// keys).  npx tsx scripts/dev/gu-pose.ts '<json {rot:[yaw,pitch,twist,roll], y, pose:{joint:[a,b,c]}}>'
import { createRigInfo } from '../../src/rig/rigInfo.js';
import { defaultHumanoid } from '../../src/rig/variants.js';
import { forwardKinematics, jointWorldPosition } from '../../src/behaviours/kinematics.js';
import { writeJointDofs } from '../../src/behaviours/anatomy.js';
import { eulerYPT } from '../../src/behaviours/library/getup/author.js';
import { partLowestY } from '../../src/behaviours/library/getup/geom.js';
const rig = createRigInfo(defaultHumanoid());
const a = JSON.parse(process.argv[2]!) as { rot: number[]; y: number; pose: Record<string, number[]> };
const pose = new Float32Array(4 * rig.jointCount); for (let j = 0; j < rig.jointCount; j++) pose[4 * j + 3] = 1;
for (const [n, v] of Object.entries(a.pose)) writeJointDofs(rig, pose, rig.jointIndex(n), [(v[0] ?? 0) * Math.PI / 180, (v[1] ?? 0) * Math.PI / 180, (v[2] ?? 0) * Math.PI / 180], true);
const rot = new Float64Array(4); eulerYPT(a.rot[0]!, a.rot[1]!, a.rot[2]!, rot, 0, a.rot[3] ?? 0);
const st = new Float64Array(7 * rig.partCount); forwardKinematics(rig, pose, [0, a.y, 0], rot, st, 7);
const out: string[] = [];
for (let i = 0; i < rig.partCount; i++) out.push(`${rig.partNames[i]} low ${partLowestY(rig, st, 7, i).toFixed(3)} at (${st[7 * i]!.toFixed(2)},${st[7 * i + 2]!.toFixed(2)})`);
const k = new Float64Array(3); for (const n of ['knee_l', 'knee_r']) { jointWorldPosition(rig, st, rig.jointIndex(n), k, 7); out.push(`${n} (${k[0]!.toFixed(2)},${k[1]!.toFixed(2)},${k[2]!.toFixed(2)})`); }
console.log(out.join('\n'));
