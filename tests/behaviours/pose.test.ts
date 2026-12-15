import { describe, expect, it } from 'vitest';
import {
  aimSegment, blendPoses, clampJointToLimits, clampPoseToLimits, copyPose, createPose, createRng, definePose,
  forwardKinematics, getHingeAngle, getSwingTwist, jointWorldPosition, mirrorJointIndex, mirrorPose, poseDistance,
  setAxisAngle, setHingeAngle, setIdentity, setQuat, setSwingTwist, type SwingTwistAngles,
} from '../../src/behaviours/index.js';
import { axisAngle, buildRig, DEG, poseLimitViolation, quatAngle } from './fixtures.js';
import { createLimitFrames, limitViolation } from '../../src/rig/limits.js';
import { qConj, qMul } from '../../src/core/math.js';

const rig = buildRig();
const J = rig.jointCount;
const j = (n: string): number => {
  const i = rig.jointIndex(n);
  if (i < 0) throw new Error(n);
  return i;
};
const q = (p: Float32Array, k: number): number[] => Array.from(p.subarray(4 * k, 4 * k + 4));
const rotate = (qq: readonly number[], v: readonly number[]): number[] => {
  const [x, y, z, w] = qq as [number, number, number, number];
  const tx = 2 * (y * v[2]! - z * v[1]!), ty = 2 * (z * v[0]! - x * v[2]!), tz = 2 * (x * v[1]! - y * v[0]!);
  return [v[0]! + w * tx + (y * tz - z * ty), v[1]! + w * ty + (z * tx - x * tz), v[2]! + w * tz + (x * ty - y * tx)];
};
const angles = (): SwingTwistAngles => ({ swing1: 0, swing2: 0, twist: 0 });
/** Rest direction (world, shoulder to elbow etc.) of a part's long axis: the rig's arm hangs a few degrees abducted. */
const restDown = (part: string): number[] => {
  const i = rig.partIndex(part);
  return rotate(Array.from(rig.partRestRotation.subarray(4 * i, 4 * i + 4)), [0, -1, 0]);
};

describe('rig fixture', () => {
  it('has 21 parts / 20 joints with the expected names', () => {
    expect(rig.partCount).toBe(21);
    expect(J).toBe(20);
    for (const n of ['lumbar', 'thoracic', 'neck', 'head', 'hip_l', 'hip_r', 'knee_l', 'elbow_r', 'shoulder_l', 'ankle_r']) j(n);
  });
});

describe('basic writes', () => {
  it('createPose / setIdentity / setQuat / setAxisAngle', () => {
    const p = createPose(rig);
    expect(p.length).toBe(4 * J);
    expect(q(p, 3)).toEqual([0, 0, 0, 1]);
    setQuat(p, 2, [0, 0, 0, 2]);
    expect(q(p, 2)).toEqual([0, 0, 0, 1]);
    setAxisAngle(p, 1, [0, 2, 0], 90 * DEG);
    expect(quatAngle(q(p, 1), axisAngle([0, 1, 0], 90 * DEG))).toBeLessThan(1e-6);
    setIdentity(p, 1);
    expect(q(p, 1)).toEqual([0, 0, 0, 1]);
    expect(() => setIdentity(p, J)).toThrow(RangeError);
  });
});

describe('hinges', () => {
  it('setHingeAngle round-trips and clamps, returning the clamped amount', () => {
    const p = createPose(rig);
    const knee = j('knee_l');
    expect(setHingeAngle(rig, p, knee, 60 * DEG)).toBe(0);
    expect(getHingeAngle(rig, p, knee)).toBeCloseTo(60 * DEG, 6);
    // knee flexion = +rotation about +X (shin swings backward)
    expect(quatAngle(q(p, knee), axisAngle([1, 0, 0], 60 * DEG))).toBeLessThan(1e-6);
    expect(setHingeAngle(rig, p, knee, 170 * DEG)).toBeCloseTo(30 * DEG, 9);
    expect(getHingeAngle(rig, p, knee)).toBeCloseTo(140 * DEG, 5);
    expect(setHingeAngle(rig, p, knee, -10 * DEG)).toBeCloseTo(-10 * DEG, 9);
    expect(getHingeAngle(rig, p, knee)).toBeCloseTo(0, 6);
    // elbow flexion brings the forearm forward: axis is -X
    const elbow = j('elbow_l');
    setHingeAngle(rig, p, elbow, 90 * DEG);
    const fwd = rotate(q(p, elbow), restDown('forearm_l'));
    expect(fwd[2]).toBeCloseTo(1, 5);
    expect(() => setHingeAngle(rig, p, j('hip_l'), 0)).toThrow(/not a hinge/);
  });
});

describe('swing-twist', () => {
  it('round-trips random in-range angles', () => {
    const r = createRng(3);
    const p = createPose(rig);
    const out = angles();
    for (let k = 0; k < 200; k++) {
      const jj = j(['hip_l', 'hip_r', 'shoulder_l', 'lumbar', 'ankle_r', 'wrist_l', 'neck'][k % 7]!);
      const def = rig.def.parts[rig.jointChild[jj]!]!.joint!;
      if (def.type !== 'swingTwist') throw new Error();
      // round trip of the composition itself (unclamped)
      const pick = (rng: readonly [number, number]): number => r.range(rng[0] * 0.5, rng[1] * 0.5) * DEG;
      const a1 = pick(def.swing1.range), a2 = pick(def.swing2.range), tw = pick(def.twist);
      expect(setSwingTwist(rig, p, jj, a1, a2, tw, false)).toBe(0);
      getSwingTwist(rig, p, jj, out);
      expect(out.swing1).toBeCloseTo(a1, 5);
      expect(out.swing2).toBeCloseTo(a2, 5);
      expect(out.twist).toBeCloseTo(tw, 5);
    }
  });

  it('single-axis swing equals the anatomical rotation; twist is applied about the swung segment axis', () => {
    const p = createPose(rig);
    const hip = j('hip_l');
    setSwingTwist(rig, p, hip, -30 * DEG, 0, 0);
    expect(quatAngle(q(p, hip), axisAngle([1, 0, 0], -30 * DEG))).toBeLessThan(1e-6);
    setSwingTwist(rig, p, hip, -90 * DEG, 0, 20 * DEG);
    // D = S·T  ==  T(about S·t)·S
    const S = axisAngle([1, 0, 0], -90 * DEG);
    const segAxis = rotate(S, [0, -1, 0]); // thigh points forward
    expect(segAxis[2]).toBeCloseTo(1, 6);
    const T2 = axisAngle(segAxis, 20 * DEG);
    const expected = mul(T2, S);
    expect(quatAngle(q(p, hip), expected)).toBeLessThan(1e-5);
  });

  it('clamps into the PHYSICS limit model (rig/limits.ts limitViolation), minimally and only when needed', () => {
    const frames = createLimitFrames(rig);
    const violation = (p: Float32Array, k: number): number => {
      const f = frames[k]!;
      // split spine leader: the pair's halves (sqrt(D)) against the half's limits; trunk rest frames are identity
      if (rig.jointNames[k] === 'lumbar' || rig.jointNames[k] === 'thoracic') return poseLimitViolation(rig, frames, k, q(p, k));
      return limitViolation(f, qMul(qMul(qConj(f.rp0), q(p, k)), f.rc0));
    };
    const r = createRng(5);
    const p = createPose(rig);
    let outside = 0;
    for (let it = 0; it < 300; it++) {
      for (let k = 0; k < J; k++) {
        setQuat(p, k, [r.gauss(), r.gauss(), r.gauss(), r.gauss()]);
        const before = q(p, k);
        const v0 = violation(p, k);
        const c = clampJointToLimits(rig, p, k);
        expect(violation(p, k)).toBeLessThan(2e-6);
        if (rig.jointType[k] === 'hinge') continue; // hinges also drop off-axis rotation, which limitViolation ignores
        if (v0 < 1e-7) expect(c).toBe(0);
        else {
          outside++;
          expect(c).toBeGreaterThan(0);
          expect(c).toBeCloseTo(quatAngle(before, q(p, k)), 4);
        }
      }
    }
    expect(outside).toBeGreaterThan(1000);
    // shoulder extension beyond the physics limit (swing1 range [-161, 58] at the time of writing) is clamped back
    const sh = j('shoulder_l');
    expect(setSwingTwist(rig, p, sh, 85 * DEG, 0, 0, false)).toBe(0);
    expect(violation(p, sh)).toBeGreaterThan(10 * DEG);
    expect(setSwingTwist(rig, p, sh, 85 * DEG, 0, 0)).toBeGreaterThan(10 * DEG);
    expect(violation(p, sh)).toBeLessThan(2e-6);
    // pyramid single axis: hip flexion 150 > 122 is clamped back to the boundary
    const hip = j('hip_l');
    expect(setSwingTwist(rig, p, hip, -150 * DEG, 0, 0)).toBeGreaterThan(25 * DEG);
    expect(violation(p, hip)).toBeLessThan(2e-6);
    expect(setSwingTwist(rig, p, hip, -150 * DEG, 0, 0, false)).toBe(0); // unclamped on request
    const out = angles();
    getSwingTwist(rig, p, hip, out);
    expect(out.swing1).toBeCloseTo(-150 * DEG, 5);
    expect(() => setSwingTwist(rig, p, j('knee_l'), 0, 0, 0)).toThrow(/hinge/);
  });

  it('clampPoseToLimits fixes every joint and is idempotent', () => {
    const r = createRng(11);
    const p = createPose(rig);
    for (let k = 0; k < J; k++) setQuat(p, k, [r.gauss(), r.gauss(), r.gauss(), r.gauss()]);
    expect(clampPoseToLimits(rig, p)).toBeGreaterThan(0);
    expect(clampPoseToLimits(rig, p)).toBeLessThan(1e-5);
    // clamping a hinge removes off-axis rotation
    const p2 = createPose(rig);
    setAxisAngle(p2, j('knee_l'), [0, 1, 0], 30 * DEG);
    expect(clampJointToLimits(rig, p2, j('knee_l'))).toBeCloseTo(30 * DEG, 5);
    expect(q(p2, j('knee_l'))).toEqual([0, 0, 0, 1]);
  });
});

describe('aimSegment', () => {
  it('points the segment along the direction with zero twist (minimum-twist swing)', () => {
    const r = createRng(5);
    const p = createPose(rig);
    const out = angles();
    for (const name of ['shoulder_l', 'hip_r', 'neck', 'clavicle_l']) {
      const jj = j(name);
      const def = rig.def.parts[rig.jointChild[jj]!]!.joint!;
      if (def.type !== 'swingTwist') throw new Error();
      for (let k = 0; k < 20; k++) {
        const d = [r.gauss(), r.gauss(), r.gauss()];
        const n = Math.hypot(d[0]!, d[1]!, d[2]!);
        aimSegment(rig, p, jj, d);
        const seg = rotate(q(p, jj), def.twistAxis);
        for (let c = 0; c < 3; c++) expect(seg[c]).toBeCloseTo(d[c]! / n, 5);
        getSwingTwist(rig, p, jj, out);
        expect(Math.abs(out.twist)).toBeLessThan(1e-5);
        aimSegment(rig, p, jj, d, 25 * DEG);
        getSwingTwist(rig, p, jj, out);
        expect(out.twist).toBeCloseTo(25 * DEG, 5);
      }
    }
  });

  it('arm overhead via aim has no twist, unlike a single 170° rotation about a tilted axis', () => {
    const p = createPose(rig);
    const out = angles();
    const sh = j('shoulder_l');
    aimSegment(rig, p, sh, [0.3, 1, 0.2]);
    getSwingTwist(rig, p, sh, out);
    expect(Math.abs(out.twist)).toBeLessThan(1e-6);
    // opposite of the rest direction: 180° about swing1
    const down = restDown('upperarm_l');
    const ang = aimSegment(rig, p, sh, down.map((x) => -x));
    expect(ang).toBeCloseTo(Math.PI, 9);
    const up = rotate(q(p, sh), down);
    for (let k = 0; k < 3; k++) expect(up[k]).toBeCloseTo(-down[k]!, 6);
    expect(() => aimSegment(rig, p, j('knee_l'), [0, -1, 0])).toThrow(/hinge/);
    expect(() => aimSegment(rig, p, sh, [0, 0, 0])).toThrow(RangeError);
  });
});

describe('mirrorPose', () => {
  it('maps hip_l flexion to hip_r flexion and is an involution', () => {
    const p = definePose(rig, { hip_l: { swing1: -30 }, knee_l: 45, lumbar: { swing2: 10, twist: 5 }, shoulder_r: { swing2: -60 } }); // right abduction is negative about its mirrored axis
    const m = createPose(rig);
    mirrorPose(rig, p, m);
    const out = angles();
    getSwingTwist(rig, m, j('hip_r'), out);
    expect(out.swing1).toBeCloseTo(30 * DEG, 5); // right swing1 axis is -X: +30 = flexion
    expect(quatAngle(q(m, j('hip_r')), axisAngle([1, 0, 0], -30 * DEG))).toBeLessThan(1e-6);
    expect(q(m, j('hip_l'))).toEqual([0, 0, 0, 1]);
    expect(getHingeAngle(rig, m, j('knee_r'))).toBeCloseTo(45 * DEG, 5);
    getSwingTwist(rig, m, j('lumbar'), out);
    expect(out.swing2).toBeCloseTo(-10 * DEG, 5);
    expect(out.twist).toBeCloseTo(-5 * DEG, 5);
    getSwingTwist(rig, m, j('shoulder_l'), out);
    expect(out.swing2).toBeCloseTo(60 * DEG, 5); // abduction stays abduction
    const back = createPose(rig);
    mirrorPose(rig, m, back);
    expect(poseDistance(back, p).max).toBeLessThan(1e-6);
    // in place
    const inPlace = Float32Array.from(p);
    mirrorPose(rig, inPlace, inPlace);
    expect(poseDistance(inPlace, m).max).toBe(0);
    expect(mirrorJointIndex(rig, j('elbow_l'))).toBe(j('elbow_r'));
    expect(mirrorJointIndex(rig, j('neck'))).toBe(j('neck'));
  });

  it('mirrored pose produces mirrored forward kinematics', () => {
    const p = definePose(rig, { shoulder_l: { swing1: -40, swing2: 30, twist: 20 }, elbow_l: 70, hip_l: { swing1: -50, swing2: 10 }, lumbar: { swing2: 8 } });
    const m = createPose(rig);
    mirrorPose(rig, p, m);
    const a = new Float64Array(rig.partCount * 7), b = new Float64Array(rig.partCount * 7);
    const root = Array.from(rig.partRestPosition.subarray(0, 3));
    forwardKinematics(rig, p, root, [0, 0, 0, 1], a);
    forwardKinematics(rig, m, root, [0, 0, 0, 1], b);
    for (let i = 0; i < rig.partCount; i++) {
      const mi = rig.partIndex(rig.partNames[i]!.replace(/_l$/, '_R').replace(/_r$/, '_l').replace(/_R$/, '_r'));
      expect(b[7 * mi]).toBeCloseTo(-a[7 * i]!, 5);
      expect(b[7 * mi + 1]).toBeCloseTo(a[7 * i + 1]!, 5);
      expect(b[7 * mi + 2]).toBeCloseTo(a[7 * i + 2]!, 5);
    }
  });
});

describe('blend / copy / distance', () => {
  it('blendPoses interpolates per joint; poseDistance reports max and RMS', () => {
    const a = createPose(rig);
    const b = definePose(rig, { knee_l: 90 });
    const out = createPose(rig);
    blendPoses(a, b, 0.5, out);
    expect(getHingeAngle(rig, out, j('knee_l'))).toBeCloseTo(45 * DEG, 5);
    const d = poseDistance(a, b);
    expect(d.max).toBeCloseTo(90 * DEG, 5);
    expect(d.rms).toBeCloseTo(90 * DEG / Math.sqrt(J), 5);
    const reuse = { max: 0, rms: 0 };
    expect(poseDistance(a, a, reuse)).toBe(reuse);
    expect(reuse.max).toBe(0);
    const c = createPose(rig);
    copyPose(b, c);
    expect(poseDistance(b, c).max).toBe(0);
  });
});

describe('definePose', () => {
  it('builds poses in degrees with symmetric keys; rejects unknown names, wrong shapes and limit violations', () => {
    const p = definePose(rig, { hip: { swing1: -30 }, knee: 60 });
    expect(quatAngle(q(p, j('hip_l')), axisAngle([1, 0, 0], -30 * DEG))).toBeLessThan(1e-6);
    expect(quatAngle(q(p, j('hip_r')), axisAngle([1, 0, 0], -30 * DEG))).toBeLessThan(1e-6);
    expect(getHingeAngle(rig, p, j('knee_r'))).toBeCloseTo(60 * DEG, 5);
    expect(() => definePose(rig, { hipp_l: { swing1: 1 } })).toThrow(/unknown joint 'hipp_l'.*hip_l/);
    expect(() => definePose(rig, { knee_l: { swing1: 10 } })).toThrow(/hinge/);
    expect(() => definePose(rig, { hip_l: 10 })).toThrow(/swing-twist/);
    expect(() => definePose(rig, { hip_l: { swing: 10 } as never })).toThrow(/unknown field 'swing'/);
    expect(() => definePose(rig, { hip: { swing1: -10 }, hip_l: { swing1: -10 } })).toThrow(/conflicts/);
    expect(() => definePose(rig, { knee_l: 170 })).toThrow(/outside its limits/);
    const clamped = definePose(rig, { knee_l: 170 }, { limits: 'clamp' });
    expect(getHingeAngle(rig, clamped, j('knee_l'))).toBeCloseTo(140 * DEG, 5);
    const aimed = definePose(rig, { shoulder_l: { aim: [1, 0, 0] } });
    expect(rotate(q(aimed, j('shoulder_l')), restDown('upperarm_l'))[0]).toBeCloseTo(1, 6);
  });
});

describe('forwardKinematics', () => {
  it('rest pose reproduces the rest table, including the rotated clavicles', () => {
    const s = new Float64Array(rig.partCount * 7);
    forwardKinematics(rig, createPose(rig), rig.partRestPosition.subarray(0, 3), [0, 0, 0, 1], s);
    for (let i = 0; i < rig.partCount; i++) {
      for (let c = 0; c < 3; c++) expect(s[7 * i + c]).toBeCloseTo(rig.partRestPosition[3 * i + c]!, 6);
      expect(quatAngle(s, rig.partRestRotation, 7 * i + 3, 4 * i)).toBeLessThan(1e-5);
    }
  });

  it('matches hand-computed cases', () => {
    const s = new Float64Array(rig.partCount * 7);
    const root = Array.from(rig.partRestPosition.subarray(0, 3));
    // knee 90°: shin COM swings from 0.219 m below the knee to 0.219 m behind it
    const p = definePose(rig, { knee_l: 90 });
    forwardKinematics(rig, p, root, [0, 0, 0, 1], s);
    const shin = rig.partIndex('shin_l');
    const kneeY = 0.285 * 1.78;
    const shinY = (kneeY + 0.039 * 1.78) / 2;
    expect(s[7 * shin + 1]).toBeCloseTo(kneeY, 5);
    expect(s[7 * shin + 2]).toBeCloseTo(-(kneeY - shinY), 5);
    // foot toes now point down (foot rotated 90° with the shin)
    const footQ = Array.from(s.subarray(7 * rig.partIndex('foot_l') + 3, 7 * rig.partIndex('foot_l') + 7));
    expect(quatAngle(footQ, axisAngle([1, 0, 0], 90 * DEG))).toBeLessThan(1e-5);
    // whole body rotated 90° about Y and translated: every part is the rotated rest pose
    const R = axisAngle([0, 1, 0], 90 * DEG);
    forwardKinematics(rig, createPose(rig), [1, 2, 3], R, s);
    for (let i = 0; i < rig.partCount; i++) {
      const rel = [0, 1, 2].map((c) => rig.partRestPosition[3 * i + c]! - root[c]!);
      const w = rotate(R, rel);
      for (let c = 0; c < 3; c++) expect(s[7 * i + c]).toBeCloseTo([1, 2, 3][c]! + w[c]!, 5);
    }
    // joint positions from states
    const hip = jointWorldPosition(rig, s, j('hip_l'), new Float64Array(3));
    const hipRel = rotate(R, [0.26 * 0.191 * 1.78, 0.53 * 1.78 - root[1]!, 0]);
    for (let c = 0; c < 3; c++) expect(hip[c]).toBeCloseTo([1, 2, 3][c]! + hipRel[c]!, 5);
  });
});

function mul(a: readonly number[], b: readonly number[]): number[] {
  const [ax, ay, az, aw] = a as [number, number, number, number];
  const [bx, by, bz, bw] = b as [number, number, number, number];
  return [aw * bx + ax * bw + ay * bz - az * by, aw * by - ax * bz + ay * bw + az * bx, aw * bz + ax * by - ay * bx + az * bw, aw * bw - ax * bx - ay * by - az * bz];
}
