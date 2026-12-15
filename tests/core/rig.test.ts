import { describe, expect, it } from 'vitest';
import { createJoltBackend } from '../../src/backend/jolt/index.js';
import { FIXED_DT, POSE_STRIDE } from '../../src/core/types.js';
import { qAngleBetween, qAxisAngle, qMul } from '../../src/core/math.js';
import { HUMANOID } from '../../src/rig/humanoid.js';
import { createRigInfo, validateRigDefinition } from '../../src/rig/rigInfo.js';
import { buildRig, jointPriorities } from '../../src/rig/build.js';
import type { PartDef, RigDefinition, SwingTwistJointDef } from '../../src/rig/types.js';

const withParts = (parts: PartDef[], over: Partial<RigDefinition> = {}): RigDefinition => ({ ...HUMANOID, parts, ...over });

describe('humanoid rig definition', () => {
  const rig = createRigInfo(HUMANOID);

  it('has 21 parts / 20 joints, 75 kg, roles and regions', () => {
    expect(rig.partCount).toBe(21);
    expect(rig.jointCount).toBe(20);
    expect(rig.totalMass).toBeCloseTo(75, 3);
    expect(rig.partNames[rig.chest]).toBe('spine_upper');
    expect(rig.partNames[rig.footR]).toBe('foot_r');
    const region = (n: string): string => rig.partRegion[rig.partIndex(n)]!;
    for (const s of ['l', 'r'] as const) {
      for (const p of ['clavicle', 'upperarm', 'forearm', 'hand']) expect(region(`${p}_${s}`)).toBe(`arm_${s}`);
      for (const p of ['thigh', 'shin', 'foot']) expect(region(`${p}_${s}`)).toBe(`leg_${s}`);
    }
    for (const p of ['spine_lumbar', 'spine_lower', 'spine_thoracic', 'spine_upper']) expect(region(p)).toBe('spine');
    expect(region('neck')).toBe('neck');
    expect(region('head')).toBe('head');
    expect(region('pelvis')).toBe('pelvis');
    expect(rig.jointsIn(['leg_l']).length).toBe(3);
    expect(rig.partIndex('nope')).toBe(-1);
    expect(rig.jointIndex('knee_l')).toBe(rig.partJoint[rig.partIndex('shin_l')]);
  });

  it('chain inertia is positive and grows toward the root', () => {
    for (let j = 0; j < rig.jointCount; j++) expect(rig.jointChainInertia[j]).toBeGreaterThan(0);
    const I = (n: string): number => rig.jointChainInertia[rig.jointIndex(n)]!;
    expect(I('hip_l')).toBeGreaterThan(I('knee_l'));
    expect(I('knee_l')).toBeGreaterThan(I('ankle_l'));
    expect(I('shoulder_l')).toBeGreaterThan(I('elbow_l'));
    expect(I('lumbar')).toBeGreaterThan(I('thoracic'));
  });

  it('priorities are root-first (larger near the root)', () => {
    const pr = jointPriorities(rig);
    const P = (n: string): number => pr[rig.jointIndex(n)]!;
    expect(P('lumbar')).toBeGreaterThan(P('thoracic'));
    expect(P('hip_l')).toBeGreaterThan(P('knee_l'));
    expect(P('knee_l')).toBeGreaterThan(P('ankle_l'));
  });
});

describe('rig validation', () => {
  const parts = HUMANOID.parts;
  it('accepts the humanoid', () => expect(() => validateRigDefinition(HUMANOID)).not.toThrow());

  it('rejects a child listed before its parent', () => {
    const p = [...parts];
    const i = p.findIndex((x) => x.name === 'shin_l');
    const [shin] = p.splice(i, 1);
    p.splice(1, 0, shin!);
    expect(() => createRigInfo(withParts(p))).toThrow(/shin_l/);
  });

  it('rejects swing2 not perpendicular to swing1 x twist', () => {
    const p = parts.map((x) => {
      if (x.name !== 'thigh_l') return x;
      const j = x.joint as SwingTwistJointDef;
      return { ...x, joint: { ...j, swing2: { ...j.swing2, axis: j.swing1.axis } } };
    });
    expect(() => createRigInfo(withParts(p))).toThrow(/swing2/);
  });

  it('rejects non-positive masses and a wrong total mass', () => {
    const p = parts.map((x) => (x.name === 'head' ? { ...x, mass: 0 } : x));
    expect(() => createRigInfo(withParts(p))).toThrow(/mass/);
    expect(() => createRigInfo(withParts([...parts], { mass: 80 }))).toThrow(/mass/);
  });

  it('rejects roles naming missing parts', () => {
    expect(() => createRigInfo(withParts([...parts], { roles: { ...HUMANOID.roles, head: 'skull' } }))).toThrow(/skull/);
  });
});

describe('buildRig', () => {
  it('places the rest pose at a position and heading, and stands still when driven to rest', async () => {
    const b = await createJoltBackend();
    const rig = createRigInfo(HUMANOID);
    b.createBody({ name: 'g', motion: 'static', layer: 'world', shape: { kind: 'box', halfExtents: [50, 1, 50] }, position: [0, -1, 0], rotation: [0, 0, 0, 1] });
    const heading = Math.PI / 2;
    const built = buildRig(b, rig, { position: [2, 0.002, 3], heading, group: 0, allowSleep: false });
    expect(built.bodies.length).toBe(21);
    expect(built.joints.length).toBe(20);
    const poses = new Float32Array(rig.partCount * POSE_STRIDE);
    b.readPoses(built.bodies, poses);
    const hq = qAxisAngle([0, 1, 0], heading);
    for (let i = 0; i < rig.partCount; i++) {
      const p0 = rig.partRestPosition;
      // heading +90 deg maps rest (x, z) to (z, -x)
      expect(poses[i * 7]).toBeCloseTo(2 + p0[i * 3 + 2]!, 4);
      expect(poses[i * 7 + 2]).toBeCloseTo(3 - p0[i * 3]!, 4);
      const want = qMul(hq, Array.from(rig.partRestRotation.subarray(i * 4, i * 4 + 4)));
      expect(qAngleBetween(Array.from(poses.subarray(i * 7 + 3, i * 7 + 7)), want)).toBeLessThan(1e-3);
    }
    // relative rotations read back as the rest relative rotations; hold them for 1 s
    const rel = new Float32Array(rig.jointCount * 4);
    b.readJointRotations(built.joints, rel);
    b.setJointTargets(built.joints, rel);
    const drives = new Float32Array(rig.jointCount * 3);
    for (let j = 0; j < rig.jointCount; j++) drives.set([rig.jointStiffness[j]!, 2 * Math.sqrt(rig.jointStiffness[j]! * rig.jointChainInertia[j]!), rig.jointMaxTorque[j]!], j * 3);
    b.setJointDrives(built.joints, drives);
    for (let i = 0; i < 60; i++) b.step(FIXED_DT);
    b.readPoses(built.bodies, poses);
    expect(poses[rig.head * 7 + 1]).toBeGreaterThan(1.5); // still standing
    // parent/child pairs never report contacts with each other
    const c = b.contacts;
    for (let i = 0; i < c.count; i++) {
      const pa = built.bodies.indexOf(c.bodyA[i]!), pb = built.bodies.indexOf(c.bodyB[i]!);
      if (pa >= 0 && pb >= 0) expect(rig.partParent[pa] === pb || rig.partParent[pb] === pa).toBe(false);
    }
    b.dispose();
  });
});

describe('rig metadata (Phase 2)', () => {
  it('createRigInfo fills jointAnatomy, partInertiaDiag, stature and legLength', async () => {
    const { createRigInfo } = await import('../../src/rig/rigInfo.js');
    const { HUMANOID } = await import('../../src/rig/humanoid.js');
    const { stabilisedInertia } = await import('../../src/rig/inertia.js');
    const rig = createRigInfo(HUMANOID);
    const an = rig.jointAnatomy!;
    expect(an.length).toBe(rig.jointCount);
    const want: Record<string, string> = { lumbar: 'spine', thoracic: 'spine', neck: 'spine', head: 'spine', clavicle_r: 'clavicle', shoulder_l: 'shoulder', elbow_r: 'elbow', wrist_l: 'wrist', hip_r: 'hip', knee_l: 'knee', ankle_r: 'ankle' };
    for (const [n, a] of Object.entries(want)) expect(an[rig.jointIndex(n)]).toBe(a);
    expect(an.every((a) => a !== null)).toBe(true);
    const inertia = stabilisedInertia(HUMANOID);
    expect(rig.partInertiaDiag!.length).toBe(3 * rig.partCount);
    for (let p = 0; p < rig.partCount; p++) for (let k = 0; k < 3; k++) expect(rig.partInertiaDiag![3 * p + k]).toBeCloseTo(inertia[p]![k]!, 6);
    expect(rig.stature).toBe(HUMANOID.stature);
    // hip joint centre (0.53 H) to sole (y = 0)
    expect(rig.legLength!).toBeCloseTo(0.53 * HUMANOID.stature, 3);
  });
});

describe('inertia floors (PartDef.minInertia)', () => {
  it('raise only the parts that set them (neck, head, clavicles); legs and trunk unchanged', async () => {
    const { HUMANOID } = await import('../../src/rig/humanoid.js');
    const { stabilisedInertia } = await import('../../src/rig/inertia.js');
    const bare = { ...HUMANOID, parts: HUMANOID.parts.map(({ minInertia: _m, ...p }) => p) };
    const a = stabilisedInertia(bare), b = stabilisedInertia(HUMANOID);
    HUMANOID.parts.forEach((p, i) => {
      if (p.minInertia === undefined) expect(b[i]).toEqual(a[i]);
      else for (let k = 0; k < 3; k++) expect(b[i]![k]).toBeCloseTo(Math.max(a[i]![k]!, p.minInertia), 9);
    });
    const floored = HUMANOID.parts.filter((p) => p.minInertia !== undefined).map((p) => p.name).sort();
    expect(floored).toEqual(['clavicle_l', 'clavicle_r', 'head', 'neck']);
  });
});
