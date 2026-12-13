import { describe, expect, it } from 'vitest';
import {
  ANATOMY, anatomicalClassOf, createPose, createRng, definePose, describeAnatomy, forwardKinematics, getJointAngles,
  getSwingTwist, jointDofs, setJointAngles, type JointAngles,
} from '../../src/behaviours/index.js';
import { createLimitFrames, limitViolation } from '../../src/rig/limits.js';
import { qConj, qMul } from '../../src/core/math.js';
import { buildRig, DEG } from './fixtures.js';
import { HUMANOID } from '../../src/rig/humanoid.js';

/** Hip flexion limit (deg) from the rig definition (swing1 range lower bound, negated). */
const HIP_FLEX_MAX = -(HUMANOID.parts.find((p) => p.joint?.name === 'hip_l')!.joint as unknown as { swing1: { range: [number, number] } }).swing1.range[0];

const rig = buildRig();
const P = rig.partCount;
const J = rig.jointCount;
const root = Array.from(rig.partRestPosition.subarray(0, 3));
const fk = (pose: Float32Array): Float64Array => {
  const s = new Float64Array(P * 7);
  forwardKinematics(rig, pose, root, [0, 0, 0, 1], s);
  return s;
};
const pos = (s: Float64Array, part: string): number[] => {
  const i = rig.partIndex(part);
  if (i < 0) throw new Error(part);
  return [s[7 * i]!, s[7 * i + 1]!, s[7 * i + 2]!];
};
const rest = fk(createPose(rig));
/** Displacement of a part's centre from rest when only `joint` is set to `angles` (degrees). */
const move = (joint: string, angles: Readonly<Record<string, number>>, part: string): number[] => {
  const p = createPose(rig);
  const rad: Record<string, number> = {};
  for (const [k, v] of Object.entries(angles)) rad[k] = v * DEG;
  setJointAngles(rig, p, joint, rad, false);
  const a = pos(fk(p), part), b = pos(rest, part);
  return [a[0]! - b[0]!, a[1]! - b[1]!, a[2]! - b[2]!];
};
/** Direction (world) of a part's local axis after the pose. */
const partAxis = (s: Float64Array, part: string, v: readonly number[]): number[] => {
  const i = rig.partIndex(part);
  const x = s[7 * i + 3]!, y = s[7 * i + 4]!, z = s[7 * i + 5]!, w = s[7 * i + 6]!;
  // world axis = R · R0⁻¹ · v (v given in world-at-rest terms)
  const r0 = rig.partRestRotation;
  const bx = -r0[4 * i]!, by = -r0[4 * i + 1]!, bz = -r0[4 * i + 2]!, bw = r0[4 * i + 3]!;
  const qx = w * bx + x * bw + y * bz - z * by, qy = w * by - x * bz + y * bw + z * bx;
  const qz = w * bz + x * by - y * bx + z * bw, qw = w * bw - x * bx - y * by - z * bz;
  const tx = 2 * (qy * v[2]! - qz * v[1]!), ty = 2 * (qz * v[0]! - qx * v[2]!), tz = 2 * (qx * v[1]! - qy * v[0]!);
  return [v[0]! + qw * tx + (qy * tz - qz * ty), v[1]! + qw * ty + (qz * tx - qx * tz), v[2]! + qw * tz + (qx * ty - qy * tx)];
};

describe('anatomical vocabulary', () => {
  it('classifies the humanoid joints and lists their DOFs', () => {
    expect(anatomicalClassOf('hip_r')).toBe('hip');
    expect(anatomicalClassOf('neck')).toBe('spine');
    expect(anatomicalClassOf('lumbar')).toBe('spine');
    expect(anatomicalClassOf('tail')).toBeNull();
    expect(jointDofs(rig, 'knee_l')).toEqual(['flexion']);
    expect(jointDofs(rig, 'ankle_r')).toEqual(['dorsiflexion', 'inversion', 'rotation']);
    expect(jointDofs(rig, 'head')).toEqual(ANATOMY.spine);
    for (let j = 0; j < J; j++) expect(jointDofs(rig, j).length).toBeGreaterThan(0);
  });

  it('derives the axis/sign mapping from the definition (opposite raw signs on the two sides)', () => {
    const m = new Map(describeAnatomy(rig).map((d) => [d.joint, d.dofs]));
    const get = (j: string, dof: string) => m.get(j)!.find((d) => d.dof === dof)!;
    expect(get('hip_l', 'flexion')).toEqual({ dof: 'flexion', axis: 'swing1', sign: -1 });
    expect(get('hip_r', 'flexion')).toEqual({ dof: 'flexion', axis: 'swing1', sign: 1 });
    expect(get('shoulder_l', 'abduction')).toEqual({ dof: 'abduction', axis: 'swing2', sign: 1 });
    expect(get('shoulder_r', 'abduction')).toEqual({ dof: 'abduction', axis: 'swing2', sign: -1 });
    expect(get('clavicle_r', 'elevation')).toEqual({ dof: 'elevation', axis: 'swing2', sign: -1 });
    expect(get('knee_r', 'flexion')).toEqual({ dof: 'flexion', axis: 'hinge', sign: 1 });
    expect(get('elbow_l', 'flexion')).toEqual({ dof: 'flexion', axis: 'hinge', sign: 1 });
    expect(get('neck', 'lateralBend')).toEqual({ dof: 'lateralBend', axis: 'swing2', sign: -1 });
  });
});

describe('anatomical meaning (forward kinematics)', () => {
  it('limbs: the same numbers give the same motion on both sides', () => {
    for (const [side, out] of [['l', 1], ['r', -1]] as const) {
      expect(move(`hip_${side}`, { flexion: 60 }, `thigh_${side}`)[2]).toBeGreaterThan(0.15); // thigh forward (+Z)
      expect(out * move(`hip_${side}`, { abduction: 30 }, `foot_${side}`)[0]!).toBeGreaterThan(0.3); // foot outward
      expect(move(`knee_${side}`, { flexion: 90 }, `foot_${side}`)[2]).toBeLessThan(-0.3); // heel back
      expect(move(`shoulder_${side}`, { flexion: 90 }, `hand_${side}`)[2]).toBeGreaterThan(0.5); // arm forward
      expect(out * move(`shoulder_${side}`, { abduction: 90 }, `hand_${side}`)[0]!).toBeGreaterThan(0.5); // arm out
      expect(move(`elbow_${side}`, { flexion: 90 }, `hand_${side}`)[2]).toBeGreaterThan(0.2); // hand forward
      expect(move(`ankle_${side}`, { dorsiflexion: 15 }, `foot_${side}`)[1]).toBeGreaterThan(0.005); // toes up
      expect(move(`clavicle_${side}`, { elevation: 15 }, `upperarm_${side}`)[1]).toBeGreaterThan(0.02); // shoulder up
      expect(move(`clavicle_${side}`, { protraction: 15 }, `upperarm_${side}`)[2]).toBeGreaterThan(0.02); // forward
      expect(-out * move(`wrist_${side}`, { flexion: 40 }, `hand_${side}`)[0]!).toBeGreaterThan(0.02); // toward the palm (medial)
      expect(move(`wrist_${side}`, { radialDeviation: 20 }, `hand_${side}`)[2]).toBeGreaterThan(0.01); // toward the thumb
      // internal rotation: the front of the thigh / the forearm (elbow flexed) turns medially
      const p = createPose(rig);
      setJointAngles(rig, p, `hip_${side}`, { rotation: 30 * DEG }, false);
      expect(-out * partAxis(fk(p), `thigh_${side}`, [0, 0, 1])[0]!).toBeGreaterThan(0.4);
      // inversion: the sole (local -Y) turns medially
      setJointAngles(rig, p, `ankle_${side}`, { inversion: 20 * DEG }, false);
      expect(-out * partAxis(fk(p), `foot_${side}`, [0, -1, 0])[0]!).toBeGreaterThan(0.25);
      // pronation: palm (medial at rest) turns backward
      setJointAngles(rig, p, `wrist_${side}`, { pronation: 40 * DEG }, false);
      expect(partAxis(fk(p), `hand_${side}`, [-out, 0, 0])[2]).toBeLessThan(-0.5);
    }
  });

  it('spine/neck/head: flexion forward, lateral bend and rotation toward the character\'s left (+X)', () => {
    for (const j of ['lumbar', 'thoracic', 'neck']) {
      expect(move(j, { flexion: 20 }, 'head')[2]).toBeGreaterThan(0.05);
      expect(move(j, { lateralBend: 15 }, 'head')[0]).toBeGreaterThan(0.03);
      expect(move(j, { lateralBend: -15 }, 'head')[0]).toBeLessThan(-0.03);
    }
    const p = createPose(rig);
    setJointAngles(rig, p, 'neck', { rotation: 30 * DEG }, false);
    expect(partAxis(fk(p), 'head', [0, 0, 1])[0]).toBeCloseTo(Math.sin(30 * DEG), 5); // face turns to +X
  });

  it('same anatomical angles on both sides give mirror-image FK; get/set round-trip', () => {
    const r = createRng(9);
    const p = createPose(rig);
    for (let it = 0; it < 50; it++) {
      for (const base of ['hip', 'shoulder', 'ankle', 'wrist', 'clavicle', 'knee', 'elbow']) {
        const dofs = jointDofs(rig, `${base}_l`);
        const a: Record<string, number> = {};
        for (const d of dofs) a[d] = r.range(-0.4, 0.4);
        setJointAngles(rig, p, `${base}_l`, a, false);
        setJointAngles(rig, p, `${base}_r`, a, false);
        for (const side of ['l', 'r']) {
          const back = getJointAngles(rig, p, `${base}_${side}`) as Record<string, number>;
          for (const d of dofs) expect(back[d]).toBeCloseTo(a[d]!, 5);
        }
      }
      const s = fk(p);
      for (let i = 0; i < P; i++) {
        const n = rig.partNames[i]!;
        if (!n.endsWith('_l')) continue;
        const L = pos(s, n), R = pos(s, n.replace(/_l$/, '_r'));
        expect(R[0]).toBeCloseTo(-L[0]!, 6);
        expect(R[1]).toBeCloseTo(L[1]!, 6);
        expect(R[2]).toBeCloseTo(L[2]!, 6);
      }
    }
  });
});

describe('setJointAngles / getJointAngles', () => {
  it('clamps into the physics limits by default and reports the correction', () => {
    const frames = createLimitFrames(rig);
    const p = createPose(rig);
    for (const side of ['hip_l', 'hip_r'] as const) {
      const c = setJointAngles(rig, p, side, { flexion: 150 * DEG });
      expect(c).toBeGreaterThan(25 * DEG);
      expect(Math.abs(getJointAngles(rig, p, side).flexion / DEG - HIP_FLEX_MAX)).toBeLessThan(1); // clamped onto the rig's limit
      const k = rig.jointIndex(side);
      const f = frames[k]!;
      expect(limitViolation(f, qMul(qMul(qConj(f.rp0), Array.from(p.subarray(4 * k, 4 * k + 4))), f.rc0))).toBeLessThan(2e-6);
      expect(setJointAngles(rig, p, side, { flexion: 150 * DEG }, false)).toBe(0);
      expect(getJointAngles(rig, p, side).flexion / DEG).toBeCloseTo(150, 3);
    }
    expect(setJointAngles(rig, p, 'knee_r', { flexion: 30 * DEG })).toBe(0);
    expect(setJointAngles(rig, p, 'knee_r', { flexion: -10 * DEG })).toBeCloseTo(10 * DEG, 6);
    // omitted DOFs are zero: this sets the whole joint
    setJointAngles(rig, p, 'hip_l', { flexion: 0.3, abduction: 0.2, rotation: 0.1 });
    setJointAngles(rig, p, 'hip_l', { abduction: 0.2 });
    expect(getJointAngles(rig, p, 'hip_l')).toEqual({ flexion: expect.closeTo(0, 6), abduction: expect.closeTo(0.2, 6), rotation: expect.closeTo(0, 6) });
  });

  it('rejects misspelt, foreign or non-finite DOFs and unknown joints at runtime', () => {
    const p = createPose(rig);
    // @ts-expect-error misspelt DOF is a compile error for a literal joint name
    expect(() => setJointAngles(rig, p, 'hip_r', { flexon: 0.3 })).toThrow(/'flexon' is not a degree of freedom of hip_r. Valid: flexion, abduction, rotation/);
    // @ts-expect-error knees have no abduction
    expect(() => setJointAngles(rig, p, 'knee_l', { abduction: 0.1 })).toThrow(/Valid: flexion/);
    const byIndex: JointAngles = { abduction: 0.1 };
    expect(() => setJointAngles(rig, p, rig.jointIndex('elbow_l'), byIndex)).toThrow(/abduction/);
    expect(() => setJointAngles(rig, p, 'hip_l', { flexion: Number.NaN })).toThrow(/finite/);
    // @ts-expect-error unknown joint names are not checked at compile time, only their DOFs; this one fails at runtime
    expect(() => setJointAngles(rig, p, 'hipp_l', { flexon: 1 })).toThrow(/unknown joint 'hipp_l'/);
    expect(() => getJointAngles(rig, p, 99)).toThrow(RangeError);
  });

});

describe('definePose anatomical form (degrees)', () => {
  it('matches setJointAngles, symmetric keys set both sides with the same anatomical angles', () => {
    const a = definePose(rig, { hip_r: { flexion: 30, abduction: 10 }, knee: { flexion: 45 }, neck: { rotation: 20 } });
    const b = createPose(rig);
    setJointAngles(rig, b, 'hip_r', { flexion: 30 * DEG, abduction: 10 * DEG });
    setJointAngles(rig, b, 'knee_l', { flexion: 45 * DEG });
    setJointAngles(rig, b, 'knee_r', { flexion: 45 * DEG });
    setJointAngles(rig, b, 'neck', { rotation: 20 * DEG });
    for (let i = 0; i < a.length; i++) expect(a[i]).toBeCloseTo(b[i]!, 6);
    const sym = definePose(rig, { shoulder: { flexion: 40, abduction: 20, rotation: -10 } });
    for (const side of ['shoulder_l', 'shoulder_r'] as const) {
      const g = getJointAngles(rig, sym, side);
      expect(g.flexion / DEG).toBeCloseTo(40, 4);
      expect(g.abduction / DEG).toBeCloseTo(20, 4);
      expect(g.rotation / DEG).toBeCloseTo(-10, 4);
    }
    // raw form still works (low level), and the two agree
    const raw = definePose(rig, { hip_r: { swing1: 30 } });
    const out = { swing1: 0, swing2: 0, twist: 0 };
    getSwingTwist(rig, raw, rig.jointIndex('hip_r'), out);
    expect(getJointAngles(rig, raw, 'hip_r').flexion / DEG).toBeCloseTo(30, 5);
  });

  it('checks DOF names per joint (compile time for literals, runtime always) and limits', () => {
    // @ts-expect-error knees have no abduction
    expect(() => definePose(rig, { knee: { abduction: 5 } })).toThrow(/'abduction' is not a degree of freedom of knee_l/);
    // @ts-expect-error misspelt DOF
    expect(() => definePose(rig, { hip: { flexon: 5 } })).toThrow(/unknown field/);
    expect(() => definePose(rig, { hip_l: { flexion: 5, swing2: 3 } })).toThrow(/mixed/);
    expect(() => definePose(rig, { hip_l: { flexion: 130 } })).toThrow(/outside its limits/);
    expect(Math.abs(getJointAngles(rig, definePose(rig, { hip_l: { flexion: 130 } }, { limits: 'clamp' }), 'hip_l').flexion / DEG - HIP_FLEX_MAX)).toBeLessThan(1);
  });
});
