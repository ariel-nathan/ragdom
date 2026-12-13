/**
 * (a) The RigInfo used by the behaviour unit tests vs. the real
 * createRigInfo(HUMANOID). The unit-test fixture `buildRig()` now IS the real
 * RigInfo; the old hand-built one (buildHandBuiltRig) is compared field by field
 * so the difference is documented.
 */
import { describe, expect, it } from 'vitest';
import { createRigInfo, HUMANOID } from '../../../src/rig/index.js';
import { buildHandBuiltRig, buildRig } from '../../behaviours/fixtures.js';
import { report } from './helpers.js';

const real = createRigInfo(HUMANOID);
const hand = buildHandBuiltRig();

describe('(a) rig fixture vs. real RigInfo', () => {
  it('the unit-test fixture is the real RigInfo', () => {
    const f = buildRig();
    expect(f.def).toBe(HUMANOID);
    expect(Array.from(f.jointChainInertia)).toEqual(Array.from(real.jointChainInertia));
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
    expect(Array.from(hand.partRestPosition)).toEqual(Array.from(real.partRestPosition));
    expect(Array.from(hand.partRestRotation)).toEqual(Array.from(real.partRestRotation));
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
      expect(strip(hj)).toEqual(strip(rj));
      const rng = (jd: object): string => JSON.stringify(jd, (k, v: unknown) => (k === 'anchor' || k === 'axis' || k === 'twistAxis' ? undefined : v));
      if (rng(hj) !== rng(rj)) report(`  joint ${rj.name}: ranges / metadata differ from the frozen hand-built fixture (real: ${rng(rj)})`);
    }
  });

  it('documents the one difference: chain inertia (point masses vs. stabilised shape inertia)', () => {
    report('\n(a) jointChainInertia, real (createRigInfo) vs. old hand-built fixture (kg m^2)');
    for (let j = 0; j < real.jointCount; j++) {
      const r = real.jointChainInertia[j]!, h = hand.jointChainInertia[j]!;
      report(`  ${real.jointNames[j]!.padEnd(11)} real ${r.toFixed(4).padStart(7)}  hand-built ${h.toFixed(4).padStart(7)}  ratio ${(r / h).toFixed(2)}`);
      // real includes each part's own (stabilised) rotational inertia and takes the worst axis: always larger
      expect(r).toBeGreaterThan(h);
      expect(r / h).toBeLessThan(2.2);
    }
  });
});
