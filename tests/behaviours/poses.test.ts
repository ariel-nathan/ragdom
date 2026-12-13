import { describe, expect, it } from 'vitest';
import {
  clampPoseToLimits, forwardKinematics, getHingeAngle, getJointAngles, jointWorldPosition, namedPose, POSE_NAMES,
  poseDistance, createPose, type PoseName,
} from '../../src/behaviours/index.js';
import { buildRig, DEG, quatAngle } from './fixtures.js';

const rig = buildRig();
const P = rig.partCount;
const root = Array.from(rig.partRestPosition.subarray(0, 3));
const fk = (name: PoseName): Float64Array => {
  const s = new Float64Array(P * 7);
  forwardKinematics(rig, namedPose(rig, name), root, [0, 0, 0, 1], s);
  return s;
};
const pos = (s: Float64Array, part: string): number[] => {
  const i = rig.partIndex(part);
  return [s[7 * i]!, s[7 * i + 1]!, s[7 * i + 2]!];
};
const jpos = (s: Float64Array, joint: string): number[] => Array.from(jointWorldPosition(rig, s, rig.jointIndex(joint), new Float64Array(3)));
const dist = (a: number[], b: number[]): number => Math.hypot(a[0]! - b[0]!, a[1]! - b[1]!, a[2]! - b[2]!);

describe('pose library', () => {
  it('every library pose is within joint limits and left/right symmetric', () => {
    for (const name of POSE_NAMES) {
      const p = namedPose(rig, name);
      const c = Float32Array.from(p);
      expect(clampPoseToLimits(rig, c), name).toBe(0); // inside the physics limits
      const s = fk(name);
      for (let i = 0; i < P; i++) {
        const n = rig.partNames[i]!;
        if (!n.endsWith('_l')) continue;
        const a = pos(s, n), b = pos(s, n.replace(/_l$/, '_r'));
        expect(b[0], `${name} ${n}`).toBeCloseTo(-a[0]!, 5);
        expect(b[1]).toBeCloseTo(a[1]!, 5);
        expect(b[2]).toBeCloseTo(a[2]!, 5);
      }
    }
    expect(poseDistance(namedPose(rig, 'rest'), createPose(rig)).max).toBe(0);
  });

  it('crouch: equal knee flexion, feet flat, ankles under the hips, hips lowered', () => {
    const p = namedPose(rig, 'crouch');
    const kl = getHingeAngle(rig, p, rig.jointIndex('knee_l'));
    expect(kl).toBeCloseTo(38 * DEG, 5);
    expect(getHingeAngle(rig, p, rig.jointIndex('knee_r'))).toBeCloseTo(kl, 6);
    const s = fk('crouch');
    for (const side of ['l', 'r']) {
      const hip = jpos(s, `hip_${side}`), ankle = jpos(s, `ankle_${side}`);
      expect(Math.abs(ankle[0]! - hip[0]!)).toBeLessThan(1e-5);
      expect(Math.abs(ankle[2]! - hip[2]!)).toBeLessThan(0.005); // within 5 mm fore-aft
      const foot = rig.partIndex(`foot_${side}`);
      expect(quatAngle(s, rig.partRestRotation, 7 * foot + 3, 4 * foot)).toBeLessThan(1e-4); // flat
      // hip-to-ankle height shrinks by L·(1 − cos 19°) for thigh and shin
      const restDrop = (0.53 - 0.039) * 1.78;
      expect(hip[1]! - ankle[1]!).toBeCloseTo(restDrop * Math.cos(19 * DEG), 2);
      expect(hip[1]! - ankle[1]!).toBeLessThan(restDrop - 0.04);
    }
  });

  it('tPose: hands at shoulder height, straight out to the sides', () => {
    const s = fk('tPose');
    const shoulderY = 0.818 * 1.78;
    for (const [side, sign] of [['l', 1], ['r', -1]] as const) {
      const hand = pos(s, `hand_${side}`);
      expect(hand[1]).toBeCloseTo(shoulderY, 5);
      expect(hand[2]).toBeCloseTo(0, 5);
      expect(sign * hand[0]!).toBeGreaterThan(0.7);
    }
  });

  it('armsOverhead: hands above the head', () => {
    const s = fk('armsOverhead');
    const head = pos(s, 'head');
    for (const side of ['l', 'r']) {
      const hand = pos(s, `hand_${side}`);
      expect(hand[1]!).toBeGreaterThan(head[1]! + 0.3);
      expect(Math.abs(hand[2]!)).toBeLessThan(0.3);
    }
    // authored anatomically, identical on both sides
    for (const side of ['shoulder_l', 'shoulder_r']) {
      const a = getJointAngles(rig, namedPose(rig, 'armsOverhead'), side);
      expect(a.flexion! / DEG).toBeCloseTo(160, 4);
      expect(a.abduction! / DEG).toBeCloseTo(10, 4);
      expect(a.rotation! / DEG).toBeCloseTo(45, 4);
    }
  });

  it('foetal: knees close to the chest, hands near the face, body compact', () => {
    const rest = fk('rest');
    const s = fk('foetal');
    const chest = pos(s, 'spine_upper');
    const head = pos(s, 'head');
    for (const side of ['l', 'r']) {
      const knee = jpos(s, `knee_${side}`);
      expect(dist(knee, chest)).toBeLessThan(0.45);
      expect(dist(knee, chest)).toBeLessThan(0.5 * dist(jpos(rest, `knee_${side}`), pos(rest, 'spine_upper')));
      expect(dist(pos(s, `hand_${side}`), head)).toBeLessThan(0.45);
    }
    // bounding extent shrinks a lot compared with standing
    const extent = (st: Float64Array): number => {
      let lo = Infinity, hi = -Infinity;
      for (let i = 0; i < P; i++) { lo = Math.min(lo, st[7 * i + 1]!); hi = Math.max(hi, st[7 * i + 1]!); }
      return hi - lo;
    };
    expect(extent(s)).toBeLessThan(0.6 * extent(rest));
  });
});
