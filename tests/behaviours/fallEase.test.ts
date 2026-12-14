import { describe, expect, it } from 'vitest';
import { easeModes, easePose } from '../../src/behaviours/library/falls/ease.js';
import { writeJointDofs } from '../../src/behaviours/anatomy.js';
import { clampJointInternal } from '../../src/behaviours/poseKernels.js';
import { rigCache } from '../../src/behaviours/rigCache.js';
import { buildRig } from './fixtures.js';

const rig = buildRig();
const J = (n: string): number => rig.jointNames.indexOf(n);
const DEG = Math.PI / 180;
const hingeDeg = (q: Float32Array, j: number): number => (2 * Math.atan2(Math.hypot(q[4 * j]!, q[4 * j + 1]!, q[4 * j + 2]!), Math.abs(q[4 * j + 3]!))) / DEG;

function pose(set: Record<string, number[]>): Float32Array {
  const p = new Float32Array(4 * rig.jointCount);
  for (let j = 0; j < rig.jointCount; j++) p[4 * j + 3] = 1;
  for (const [n, v] of Object.entries(set)) writeJointDofs(rig, p, J(n), v.map((d) => d * DEG), true);
  return p;
}

describe('fall rest ease (ease.ts)', () => {
  const modes = easeModes(rig);
  const moved = new Uint8Array(rig.jointCount);

  it('a knee folded to its flexion stop eases to the margin; a straight knee and a mid-range elbow stay', () => {
    const src = pose({ knee_l: [140], knee_r: [0], elbow_l: [70] }), dst = new Float32Array(src.length);
    easePose(rig, modes, 10 * DEG, src, dst, moved);
    expect(hingeDeg(dst, J('knee_l'))).toBeCloseTo(130, 3);
    expect(moved[J('knee_l')]).toBe(1);
    for (const n of ['knee_r', 'elbow_l']) {
      expect(moved[J(n)]).toBe(0);
      for (let k = 0; k < 4; k++) expect(dst[4 * J(n) + k]).toBe(src[4 * J(n) + k]);
    }
  });

  it('clavicles are never moved; a joint inside the margin is copied bit for bit', () => {
    expect(modes[J('clavicle_l')]).toBe(0);
    const src = pose({ clavicle_l: [30, 25, 10], hip_l: [10, 5, 0] }), dst = new Float32Array(src.length);
    easePose(rig, modes, 10 * DEG, src, dst, moved);
    for (const n of ['clavicle_l', 'hip_l']) for (let k = 0; k < 4; k++) expect(dst[4 * J(n) + k]).toBe(src[4 * J(n) + k]);
  });

  it('a swing-twist joint at its limit is moved inside the physics limits, and a margin-0 ease changes nothing', () => {
    const c = rigCache(rig);
    for (const n of ['wrist_l', 'shoulder_r', 'hip_l', 'ankle_r', 'neck']) {
      const j = J(n);
      const src = pose({ [n]: [200, 200, 200] }), dst = new Float32Array(src.length);
      easePose(rig, modes, 10 * DEG, src, dst, moved);
      expect(moved[j], n).toBe(1);
      const q = dst.slice();
      expect(clampJointInternal(c, q, j), n).toBe(0);
      easePose(rig, modes, 0, src, dst, moved);
      expect(moved[j], n).toBe(0);
    }
  });
});
