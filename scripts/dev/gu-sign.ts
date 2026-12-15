// Dev: which way the anatomical DOFs move parts (for authoring): FK of single-joint poses, part offsets from rest.
import { createRigInfo } from '../../src/rig/rigInfo.js';
import { defaultHumanoid } from '../../src/rig/variants.js';
import { forwardKinematics } from '../../src/behaviours/kinematics.js';
import { writeJointDofs } from '../../src/behaviours/anatomy.js';
import { CLAMP_OUT } from '../../src/behaviours/poseKernels.js';
const rig = createRigInfo(defaultHumanoid());
const D = Math.PI / 180;
const test = (joint: string, v: number[], part: string): void => {
  const pose = new Float32Array(4 * rig.jointCount); for (let j = 0; j < rig.jointCount; j++) pose[4 * j + 3] = 1;
  writeJointDofs(rig, pose, rig.jointIndex(joint), v.map((x) => x * D), true);
  const clamp = CLAMP_OUT[0]! / D;
  const st = new Float64Array(7 * rig.partCount), r = new Float64Array(7 * rig.partCount), id = new Float32Array(pose.length);
  for (let j = 0; j < rig.jointCount; j++) id[4 * j + 3] = 1;
  forwardKinematics(rig, pose, [0, 1, 0], [0, 0, 0, 1], st, 7); forwardKinematics(rig, id, [0, 1, 0], [0, 0, 0, 1], r, 7);
  const i = 7 * rig.partIndex(part);
  console.log(joint, JSON.stringify(v), part, 'dx', (st[i]! - r[i]!).toFixed(3), 'dy', (st[i + 1]! - r[i + 1]!).toFixed(3), 'dz', (st[i + 2]! - r[i + 2]!).toFixed(3), 'clamp', clamp.toFixed(1));
};
test('lumbar', [0, 20, 0], 'head'); test('lumbar', [0, 0, 18], 'hand_l'); test('lumbar', [30, 0, 0], 'head');
test('hip_l', [0, 0, 40], 'foot_l'); test('hip_l', [90, 0, 40], 'foot_l'); test('hip_l', [0, 30, 0], 'foot_l');
test('ankle_l', [40, 0, 0], 'foot_l'); test('ankle_l', [-60, 0, 0], 'foot_l'); test('ankle_l', [30, 0, 0], 'foot_l');test('ankle_l', [20, 0, 0], 'foot_l');
test('shoulder_l', [0, 0, 60], 'hand_l'); test('shoulder_l', [90, 0, 0], 'hand_l'); test('shoulder_l', [0, 90, 0], 'hand_l');test('shoulder_l', [-60, 0, 0], 'hand_l');
test('shoulder_l', [40, -30, 0], 'hand_l'); test('neck', [0, 0, 30], 'head'); test('neck', [30, 0, 0], 'head');
{
  const pose = new Float32Array(4 * rig.jointCount); for (let j = 0; j < rig.jointCount; j++) pose[4 * j + 3] = 1;
  for (const r of [-40, 40]) {
    writeJointDofs(rig, pose, rig.jointIndex('hip_l'), [0, 0, r * D], true); writeJointDofs(rig, pose, rig.jointIndex('knee_l'), [90 * D], true);
    const st = new Float64Array(7 * rig.partCount); forwardKinematics(rig, pose, [0, 1, 0], [0, 0, 0, 1], st, 7);
    const i = 7 * rig.partIndex('foot_l'); console.log('hip_l rot', r, 'knee 90: foot', st[i]!.toFixed(3), st[i + 2]!.toFixed(3));
  }
}
