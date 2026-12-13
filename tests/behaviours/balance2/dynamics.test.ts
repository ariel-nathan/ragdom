/**
 * bodyBalanceB helper layer: joint torque pairs, chain gravity compensation, Jacobian-transpose mapping.
 */
import { describe, expect, it } from 'vitest';
import { createAssistBuffer, createRng } from '../../../src/behaviours/index.js';
import { createBodyKinematics, createJointTorques } from '../../../src/behaviours/library/balance2/dynamics.js';
import { createLegIk } from '../../../src/behaviours/ik/leg.js';
import { STATE_STRIDE } from '../../../src/core/types.js';
import { buildRig, neutralSensors } from '../fixtures.js';

const rig = buildRig();
const G = 9.81;

function restStates(): Float32Array {
  return neutralSensors(rig).states as Float32Array;
}

const legL = createLegIk(rig, 'l');
const JOINT: Record<string, number> = { thighL: legL.hipJoint, shinL: legL.kneeJoint, footL: legL.ankleJoint };
function jointIndex(name: string): number {
  return JOINT[name]!;
}
const root = Array.from(rig.partParent).indexOf(-1);

describe('bodyBalanceB dynamics helpers', () => {
  it('kinematics: whole-body COM is the mass-weighted mean of the parts; subtree mass of the root is the total', () => {
    const kin = createBodyKinematics(rig);
    const st = restStates();
    kin.update(st);
    let m = 0; const c = [0, 0, 0];
    for (let p = 0; p < rig.partCount; p++) {
      const mp = rig.partMass[p]!;
      m += mp;
      for (let a = 0; a < 3; a++) c[a]! += mp * st[p * STATE_STRIDE + a]!;
    }
    expect(kin.totalMass).toBeCloseTo(m, 6);
    for (let a = 0; a < 3; a++) expect(kin.com[a]!).toBeCloseTo(c[a]! / m, 6);
    expect(kin.subMass[root]!).toBeCloseTo(m, 6);
  });

  it('torque pairs are momentum-free: the parts receive +tau / -tau, net torque 0, no forces; per-joint clamp holds', () => {
    const tq = createJointTorques(rig);
    const rng = createRng(3);
    const assists = createAssistBuffer(64);
    const limit = new Float64Array(rig.jointCount).fill(50);
    tq.clear();
    for (let j = 0; j < rig.jointCount; j++) tq.add(j, rng.range(-80, 80), rng.range(-80, 80), rng.range(-80, 80));
    tq.emit(assists, limit);
    const net = [0, 0, 0];
    for (let i = 0; i < assists.count; i++) {
      expect(assists.kind[i]).toBe(1); // torques only
      for (let a = 0; a < 3; a++) net[a]! += assists.vector[3 * i + a]!;
    }
    for (let a = 0; a < 3; a++) expect(Math.abs(net[a]!)).toBeLessThan(1e-3);
    for (let j = 0; j < rig.jointCount; j++) {
      const n = Math.hypot(tq.joint[3 * j]!, tq.joint[3 * j + 1]!, tq.joint[3 * j + 2]!);
      expect(n).toBeLessThanOrEqual(50 + 1e-9);
    }
    expect(tq.lastClamp).toBeGreaterThan(1);
  });

  it('gravity compensation of a joint = subtree weight x horizontal lever (r x (0, m g, 0))', () => {
    const kin = createBodyKinematics(rig);
    // tilt the shin/foot forward a little so the lever is not zero: shift every part below the knee by +5 cm z
    const st = restStates().slice();
    const knee = jointIndex('shinL');
    const below: number[] = [];
    const stack = [rig.jointChild[knee]!];
    while (stack.length) {
      const p = stack.pop()!; below.push(p);
      for (let q = 0; q < rig.partCount; q++) if (rig.partParent[q] === p) stack.push(q);
    }
    for (const p of below) st[p * STATE_STRIDE + 2] = st[p * STATE_STRIDE + 2]! + 0.05;
    kin.update(st);
    const tq = createJointTorques(rig);
    tq.clear();
    tq.addGravity(kin, knee, 1);
    let m = 0; const c = [0, 0, 0];
    for (const p of below) { const mp = rig.partMass[p]!; m += mp; for (let a = 0; a < 3; a++) c[a]! += mp * st[p * STATE_STRIDE + a]!; }
    const jp = [kin.jointPos[3 * knee]!, kin.jointPos[3 * knee + 1]!, kin.jointPos[3 * knee + 2]!];
    const rx = c[0]! / m - jp[0]!, rz = c[2]! / m - jp[2]!;
    expect(tq.joint[3 * knee]!).toBeCloseTo(-rz * m * G, 6);
    expect(tq.joint[3 * knee + 1]!).toBeCloseTo(0, 9);
    expect(tq.joint[3 * knee + 2]!).toBeCloseTo(rx * m * G, 6);
  });

  it('Jacobian transpose: tau_j = (p - p_j) x F, so virtual work F . dp equals tau . dtheta for any small joint rotation', () => {
    const kin = createBodyKinematics(rig);
    kin.update(restStates());
    const tq = createJointTorques(rig);
    const chain = Int32Array.of(jointIndex('footL'), jointIndex('shinL'), jointIndex('thighL'));
    const rng = createRng(11);
    for (let trial = 0; trial < 5; trial++) {
      const p = [rng.range(-0.3, 0.3), rng.range(0.5, 1.2), rng.range(-0.3, 0.3)];
      const F = [rng.range(-100, 100), rng.range(-100, 700), rng.range(-100, 100)];
      tq.clear();
      tq.addForceAt(kin, chain, 1, p[0]!, p[1]!, p[2]!, F[0]!, F[1]!, F[2]!);
      for (const j of chain) {
        const a = [rng.range(-1, 1), rng.range(-1, 1), rng.range(-1, 1)];
        const r = [p[0]! - kin.jointPos[3 * j]!, p[1]! - kin.jointPos[3 * j + 1]!, p[2]! - kin.jointPos[3 * j + 2]!];
        const dp = [a[1]! * r[2]! - a[2]! * r[1]!, a[2]! * r[0]! - a[0]! * r[2]!, a[0]! * r[1]! - a[1]! * r[0]!];
        const work = F[0]! * dp[0]! + F[1]! * dp[1]! + F[2]! * dp[2]!;
        const tauDot = a[0]! * tq.joint[3 * j]! + a[1]! * tq.joint[3 * j + 1]! + a[2]! * tq.joint[3 * j + 2]!;
        expect(tauDot).toBeCloseTo(work, 6);
      }
      // sign −1 flips every joint torque
      const before = Array.from(tq.joint);
      tq.clear();
      tq.addForceAt(kin, chain, -1, p[0]!, p[1]!, p[2]!, F[0]!, F[1]!, F[2]!);
      for (let i = 0; i < before.length; i++) expect(tq.joint[i]! + before[i]!).toBeCloseTo(0, 9);
    }
  });
});
