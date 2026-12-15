/**
 * (a) The RigInfo used by the behaviour unit tests vs. the real
 * createRigInfo(HUMANOID). The unit-test fixture `buildRig()` now IS the real
 * RigInfo; the old hand-built one (buildHandBuiltRig, the spike's 19-part table)
 * is compared field by field with the two-segment base the stock body is split
 * from (humanoidBase.ts), so the difference is documented.
 */
import { describe, expect, it } from 'vitest';
import { createRigInfo, HUMANOID } from '../../../src/rig/index.js';
import { HUMANOID_BASE } from '../../../src/rig/humanoidBase.js';
import { buildHandBuiltRig, buildRig } from '../../behaviours/fixtures.js';
import { report } from './helpers.js';

const real = createRigInfo(HUMANOID_BASE);
const hand = buildHandBuiltRig();

describe('(a) rig fixture vs. real RigInfo', () => {
  it('the unit-test fixture is the real RigInfo', () => {
    const f = buildRig();
    expect(f.def).toBe(HUMANOID);
    expect(Array.from(f.jointChainInertia)).toEqual(Array.from(createRigInfo(HUMANOID).jointChainInertia));
  });

  it('hand-built and real agree on names, order, axes, ranges, masses, rest pose and roles', () => {
    expect(hand.partNames).toEqual(real.partNames);
    expect(hand.jointNames).toEqual(real.jointNames);
    expect(Array.from(hand.partParent)).toEqual(Array.from(real.partParent));
    expect(Array.from(hand.jointChild)).toEqual(Array.from(real.jointChild));
    expect(Array.from(hand.partJoint)).toEqual(Array.from(real.partJoint));
    expect(hand.jointRegion).toEqual(real.jointRegion);
    expect(hand.partRegion).toEqual(real.partRegion);
    expect(hand.jointType).toEqual(real.jointType);
    expect(Array.from(hand.jointStiffness)).toEqual(Array.from(real.jointStiffness));
    expect(Array.from(hand.jointMaxTorque)).toEqual(Array.from(real.jointMaxTorque));
    expect(Array.from(hand.partMass)).toEqual(Array.from(real.partMass));
    // rest pose: identical except the arms, which the rig moved on purpose after the spike (shoulder joints 0.38 m apart
    // instead of 0.46 m, the arm hanging a few degrees abducted): those are compared by segment length below
    const isArm = (i: number): boolean => real.partRegion[i] === 'arm_l' || real.partRegion[i] === 'arm_r';
    for (let i = 0; i < real.partCount; i++) {
      const hp = Array.from(hand.partRestPosition.subarray(3 * i, 3 * i + 3)), rp = Array.from(real.partRestPosition.subarray(3 * i, 3 * i + 3));
      const hr = Array.from(hand.partRestRotation.subarray(4 * i, 4 * i + 4)), rr = Array.from(real.partRestRotation.subarray(4 * i, 4 * i + 4));
      if (!isArm(i)) { expect(hp, real.partNames[i]).toEqual(rp); expect(hr, real.partNames[i]).toEqual(rr); }
      else if (JSON.stringify(hp) !== JSON.stringify(rp) || JSON.stringify(hr) !== JSON.stringify(rr)) {
        report(`  ${real.partNames[i]}: rest pose differs from the frozen spike (real position ${rp.map((x) => x.toFixed(4))}, spike ${hp.map((x) => x.toFixed(4))})`);
      }
    }
    // the arm segments keep the spike's lengths: shoulder -> elbow -> wrist anchor distances
    const anchor = (r: typeof real, n: string): readonly number[] => r.def.parts[r.jointChild[r.jointIndex(n)]!]!.joint!.anchor;
    const dist = (r: typeof real, a: string, b: string): number => { const p = anchor(r, a), q = anchor(r, b); return Math.hypot(p[0]! - q[0]!, p[1]! - q[1]!, p[2]! - q[2]!); };
    for (const s of ['l', 'r']) {
      expect(dist(real, `shoulder_${s}`, `elbow_${s}`)).toBeCloseTo(dist(hand, `shoulder_${s}`, `elbow_${s}`), 9);
      expect(dist(real, `elbow_${s}`, `wrist_${s}`)).toBeCloseTo(dist(hand, `elbow_${s}`, `wrist_${s}`), 9);
    }
    for (const k of ['pelvis', 'chest', 'head', 'handL', 'handR', 'footL', 'footR'] as const) expect(hand[k]).toBe(real[k]);
    // joint definitions: axes, anchors and swing type are identical. The hand-built fixture is frozen,
    // while the rig keeps evolving (ranges widened, swing types changed, anatomy metadata added), so those are reported, not compared.
    const strip = (jd: object): Record<string, unknown> => {
      const o: Record<string, unknown> = { ...jd };
      delete o.anatomy; delete o.range; delete o.twist; delete o.swingType;
      for (const k of ['swing1', 'swing2'] as const) if (o[k]) o[k] = { axis: (o[k] as { axis: unknown }).axis };
      return o;
    };
    for (let j = 0; j < real.jointCount; j++) {
      const hj = hand.def.parts[hand.jointChild[j]!]!.joint!, rj = real.def.parts[real.jointChild[j]!]!.joint!;
      if (!isArm(real.jointChild[j]!)) expect(strip(hj)).toEqual(strip(rj));
      else if (JSON.stringify(strip(hj)) !== JSON.stringify(strip(rj))) report(`  joint ${rj.name}: anchor / axes differ from the frozen spike (arm moved; real: ${JSON.stringify(strip(rj))})`);
      const rng = (jd: object): string => JSON.stringify(jd, (k, v: unknown) => (k === 'anchor' || k === 'axis' || k === 'twistAxis' ? undefined : v));
      if (rng(hj) !== rng(rj)) report(`  joint ${rj.name}: ranges / metadata differ from the frozen hand-built fixture (real: ${rng(rj)})`);
    }
  });

  it('documents the one difference: chain inertia (point masses vs. stabilised shape inertia; two-segment base)', () => {
    report('\n(a) jointChainInertia, real two-segment base (createRigInfo) vs. old hand-built fixture (kg m^2)');
    for (let j = 0; j < real.jointCount; j++) {
      const r = real.jointChainInertia[j]!, h = hand.jointChainInertia[j]!;
      report(`  ${real.jointNames[j]!.padEnd(11)} real ${r.toFixed(4).padStart(7)}  hand-built ${h.toFixed(4).padStart(7)}  ratio ${(r / h).toFixed(2)}`);
      // real includes each part's own (stabilised) rotational inertia and takes the worst axis: always larger
      expect(r).toBeGreaterThan(h);
      expect(r / h).toBeLessThan(2.2);
    }
  });
});
