/**
 * Rig fitting (src/rig/fit.ts): landmarks hit, rest overlap, mass rules and symmetry, round trip (definition and
 * behaviour bit for bit), partial landmarks, skeleton landmarks, spine4.
 */
import { describe, expect, it } from 'vitest';
import { HUMANOID, createRigInfo } from '../../src/rig/index.js';
import { HUMANOID_BASE } from '../../src/rig/humanoidBase.js';
import { fitHumanoid, humanoidLandmarks, inferLandmarks, restOverlaps, scaleHumanoid, type HumanoidLandmarks } from '../../src/rig/fit.js';
import { landmarksFromSkeleton, type SkeletonBone } from '../../src/rig/fitSkeleton.js';
import { spineSplitOf } from '../../src/rig/variants.js';
import type { RigDefinition } from '../../src/rig/types.js';
import { bodyBalanceB } from '../../src/behaviours/library/balance2/index.js';
import { applyTrunkImpulse } from '../../src/rig/variants.js';
import { createWorld } from '../../src/world/index.js';

const anchor = (d: RigDefinition, joint: string): readonly number[] => d.parts.find((p) => p.joint?.name === joint)!.joint!.anchor;
const part = (d: RigDefinition, n: string) => d.parts.find((p) => p.name === n)!;
const total = (d: RigDefinition): number => d.parts.reduce((s, p) => s + p.mass, 0);

/** A character of other proportions (heights and half-widths in m), as a host measures them on its mesh. */
const OTHER: HumanoidLandmarks = {
  ankle: 0.091, knee: 0.533, hip: 0.971, hipHalfWidth: 0.092, shoulder: 1.347, shoulderHalfWidth: 0.177,
  elbow: 1.054, wrist: 0.799, handTip: 0.629, neckBase: 1.37, headJoint: 1.49, headTop: 1.68, footLength: 0.25,
};

function checkLandmarks(d: RigDefinition, lm: HumanoidLandmarks): void {
  const tol = 1e-3;
  const pairs: [keyof HumanoidLandmarks, string, 0 | 1][] = [
    ['ankle', 'ankle_l', 1], ['knee', 'knee_l', 1], ['hip', 'hip_l', 1], ['hipHalfWidth', 'hip_l', 0], ['shoulder', 'shoulder_l', 1],
    ['shoulderHalfWidth', 'shoulder_l', 0], ['elbow', 'elbow_l', 1], ['wrist', 'wrist_l', 1], ['neckBase', 'neck', 1], ['headJoint', 'head', 1],
  ];
  for (const [k, j, ax] of pairs) {
    const v = lm[k];
    if (v === undefined) continue;
    expect(Math.abs(Math.abs(anchor(d, j)[ax]!) - v), `${k}`).toBeLessThan(tol);
    // right side mirrors
    const jr = j.replace(/_l$/, '_r');
    if (jr !== j) expect(Math.abs(Math.abs(anchor(d, jr)[ax]!) - v), `${k} right`).toBeLessThan(tol);
  }
  const got = humanoidLandmarks(d);
  if (lm.headTop !== undefined) { expect(Math.abs(got.headTop - lm.headTop)).toBeLessThan(tol); expect(Math.abs(d.stature - lm.headTop)).toBeLessThan(tol); }
  if (lm.handTip !== undefined) expect(Math.abs(got.handTip - lm.handTip)).toBeLessThan(tol);
  if (lm.footLength !== undefined) expect(Math.abs(got.footLength - lm.footLength)).toBeLessThan(tol);
}

function checkSymmetric(d: RigDefinition): void {
  for (const p of d.parts) {
    if (!p.name.endsWith('_l')) continue;
    const r = part(d, p.name.replace(/_l$/, '_r'));
    expect(r.mass).toBe(p.mass);
    expect(r.shape).toEqual(p.shape);
    expect(r.position[0]).toBeCloseTo(-p.position[0], 12);
    expect(r.position[1]).toBe(p.position[1]);
    expect(r.joint!.anchor[0]).toBeCloseTo(-p.joint!.anchor[0], 12);
    expect(r.joint!.maxTorque).toBe(p.joint!.maxTorque);
  }
}

describe('rig fitting', () => {
  it('round trip: fitting the stock body to its own landmarks gives the stock definition bit for bit (and its two-segment base)', () => {
    const fit = fitHumanoid(HUMANOID, humanoidLandmarks(HUMANOID));
    expect(fit.parts).toEqual(HUMANOID.parts);
    expect(fit.mass).toBe(HUMANOID.mass);
    expect(fit.stature).toBe(HUMANOID.stature);
    expect(spineSplitOf(fit)?.dampingScale).toEqual(spineSplitOf(HUMANOID)?.dampingScale);
    expect(scaleHumanoid(HUMANOID).parts).toEqual(HUMANOID.parts);
    // a custom rig without the split (the base the stock body is split from) fits the same way
    expect(fitHumanoid(HUMANOID_BASE, humanoidLandmarks(HUMANOID_BASE)).parts).toEqual(HUMANOID_BASE.parts);
  });

  it('every given landmark lands on its joint within 1 mm (full set, other proportions)', () => {
    const d = fitHumanoid(HUMANOID, OTHER);
    checkLandmarks(d, OTHER);
    checkSymmetric(d);
    expect(() => createRigInfo(d)).not.toThrow();
    expect(createRigInfo(d).legLength).toBeCloseTo(OTHER.hip!, 9);
  });

  it('split-spine bases fit the same landmarks (split from the fitted two-segment body)', () => {
    const d = fitHumanoid(HUMANOID, OTHER);
    expect(d.parts.length).toBe(21);
    checkLandmarks(d, OTHER);
    const split = spineSplitOf(d)!;
    expect(split.pairs.length).toBe(2);
    // the pairs' damping refers to the fitted two-segment body: the same multipliers as the stock body's within a few %
    for (const [k, v] of Object.entries(spineSplitOf(HUMANOID)!.dampingScale)) expect(Math.abs(split.dampingScale[k]! / v - 1)).toBeLessThan(0.05);
    expect(restOverlaps(d)).toEqual([]);
  });

  it('partial landmarks: given ones exact, the rest in proportion', () => {
    const b = humanoidLandmarks(HUMANOID);
    // height only: a uniform scale
    const s = 1.6 / b.headTop;
    const u = fitHumanoid(HUMANOID, { headTop: 1.6 });
    const lu = humanoidLandmarks(u);
    for (const k of ['ankle', 'knee', 'hip', 'shoulder', 'elbow', 'wrist', 'neckBase', 'headJoint', 'hipHalfWidth', 'shoulderHalfWidth', 'footLength'] as const) {
      expect(lu[k]).toBeCloseTo(b[k] * s, 9);
    }
    // hip and shoulder only: exact; knee between floor and hip in the stock proportion; head above the shoulder at the overall scale
    const p = fitHumanoid(HUMANOID, { hip: 1.0, shoulder: 1.5 });
    const lp = humanoidLandmarks(p);
    expect(lp.hip).toBeCloseTo(1.0, 12);
    expect(lp.shoulder).toBeCloseTo(1.5, 12);
    expect(lp.knee / lp.hip).toBeCloseTo(b.knee / b.hip, 9);
    const inf = inferLandmarks(HUMANOID, { hip: 1.0, shoulder: 1.5 });
    expect(lp.headTop).toBeCloseTo(inf.headTop, 9);
    expect(inf.headTop).toBeGreaterThan(1.5);
    // the head centre fills a missing head joint
    const h = inferLandmarks(HUMANOID, { headTop: 1.7, headCentre: 1.6 });
    expect(h.headJoint).toBeCloseTo(1.5, 12);
    // out of order landmarks are refused
    expect(() => fitHumanoid(HUMANOID, { knee: 1.0, hip: 0.9 })).toThrow(/out of order/);
  });

  it('no shape overlap at rest beyond the stock rig own (which has none), for scales and builds', () => {
    expect(restOverlaps(HUMANOID)).toEqual([]);
    const builds: RigDefinition[] = [
      ...[0.85, 0.95, 1.1, 1.2].map((k) => scaleHumanoid(HUMANOID, { height: k * HUMANOID.stature })),
      scaleHumanoid(HUMANOID, { segments: { trunk: 0.85, leg: 1.08 } }),
      scaleHumanoid(HUMANOID, { segments: { shoulderWidth: 1.2 } }),
      scaleHumanoid(HUMANOID, { segments: { shoulderWidth: 0.82, arm: 0.88 } }),
      scaleHumanoid(HUMANOID, { segments: { shoulderWidth: 0.8, hipWidth: 1.15 }, girth: 1.15 }), // narrow shoulders, wide hips, thick: clamped
      scaleHumanoid(HUMANOID, { segments: { shoulderWidth: 0.75, hipWidth: 1.2 }, girth: 1.2 }), // forearms over the thighs: radii shrunk
      fitHumanoid(HUMANOID, OTHER),
    ];
    for (const d of builds) {
      expect(restOverlaps(d), d.name).toEqual([]);
      checkSymmetric(d);
    }
    // arms hanging inside the hips cannot be separated: refused
    expect(() => scaleHumanoid(HUMANOID, { segments: { shoulderWidth: 0.5, hipWidth: 1.4 } })).toThrow(/overlap at rest/);
  });

  it('mass and strength rules: constant density by default, host total by fractions, torque ∝ mass x stature', () => {
    const k = 1.1;
    const big = scaleHumanoid(HUMANOID, { height: k * HUMANOID.stature });
    expect(total(big) / total(HUMANOID)).toBeCloseTo(k ** 3, 9);
    expect(big.mass).toBeCloseTo(total(big), 9);
    const hip = (d: RigDefinition) => part(d, 'thigh_l').joint!;
    expect(hip(big).maxTorque / hip(HUMANOID).maxTorque).toBeCloseTo(k ** 4, 9);
    expect(hip(big).stiffness / hip(HUMANOID).stiffness).toBeCloseTo(k ** 4, 9);
    expect(part(big, 'neck').minInertia! / part(HUMANOID, 'neck').minInertia!).toBeCloseTo(k ** 5, 9);
    // the same body with the host's total mass distributed by the stock fractions
    const f = scaleHumanoid(HUMANOID, { height: k * HUMANOID.stature, massRule: 'fractions', mass: 80 });
    expect(total(f)).toBeCloseTo(80, 9);
    for (let i = 0; i < f.parts.length; i++) expect(f.parts[i]!.mass / 80).toBeCloseTo(HUMANOID.parts[i]!.mass / HUMANOID.mass, 9);
    // density with a given total: shares follow volume, total exact
    const g = scaleHumanoid(HUMANOID, { height: k * HUMANOID.stature, mass: 90 });
    expect(total(g)).toBeCloseTo(90, 9);
    expect(part(g, 'thigh_l').mass / part(g, 'head').mass).toBeCloseTo(part(big, 'thigh_l').mass / part(big, 'head').mass, 9);
    // stock strength on request
    expect(hip(scaleHumanoid(HUMANOID, { height: 2, strength: 'stock' })).maxTorque).toBe(hip(HUMANOID).maxTorque);
    // limits and axes are carried over
    for (let i = 1; i < big.parts.length; i++) {
      const jb = big.parts[i]!.joint!, js = HUMANOID.parts[i]!.joint!;
      expect({ ...jb, anchor: 0, maxTorque: 0, stiffness: 0 }).toEqual({ ...js, anchor: 0, maxTorque: 0, stiffness: 0 });
    }
  });

  it('landmarks from a skeleton (Mixamo names) reproduce the rig it was made from', () => {
    const lm = humanoidLandmarks(HUMANOID);
    const j = lm.joints;
    const L = (n: string) => j[n]!;
    const R = (n: string): [number, number, number] => { const v = L(n); return [-v[0], v[1], v[2]]; };
    const foot = part(HUMANOID, 'foot_l');
    const toe: [number, number, number] = [L('ankle_l')[0], 0.02, foot.position[2] + (foot.shape.kind === 'box' ? foot.shape.halfExtents[2] : 0)];
    const bones: SkeletonBone[] = [
      { name: 'mixamorig:Hips', parent: null, position: [0, lm.pelvisCentre, 0] },
      { name: 'mixamorig:Spine', parent: 'mixamorig:Hips', position: [0, lm.lumbar, 0] },
      { name: 'mixamorig:Spine1', parent: 'mixamorig:Spine', position: [0, lm.thoracic, 0] },
      { name: 'mixamorig:Neck', parent: 'mixamorig:Spine1', position: [0, lm.neckBase, 0] },
      { name: 'mixamorig:Head', parent: 'mixamorig:Neck', position: [0, lm.headJoint, 0] },
      { name: 'mixamorig:HeadTop_End', parent: 'mixamorig:Head', position: [0, lm.headTop, 0] },
      ...(['Left', 'Right'] as const).flatMap((s): SkeletonBone[] => {
        const P = s === 'Left' ? L : R, m = s === 'Left' ? 1 : -1;
        return [
          { name: `mixamorig:${s}Shoulder`, parent: 'mixamorig:Spine1', position: P('clavicle_l') },
          { name: `mixamorig:${s}Arm`, parent: `mixamorig:${s}Shoulder`, position: P('shoulder_l') },
          { name: `mixamorig:${s}ForeArm`, parent: `mixamorig:${s}Arm`, position: P('elbow_l') },
          { name: `mixamorig:${s}Hand`, parent: `mixamorig:${s}ForeArm`, position: P('wrist_l') },
          { name: `mixamorig:${s}HandMiddle4`, parent: `mixamorig:${s}Hand`, position: [m * lm.shoulderHalfWidth, lm.handTip, 0] },
          { name: `mixamorig:${s}UpLeg`, parent: 'mixamorig:Hips', position: P('hip_l') },
          { name: `mixamorig:${s}Leg`, parent: `mixamorig:${s}UpLeg`, position: P('knee_l') },
          { name: `mixamorig:${s}Foot`, parent: `mixamorig:${s}Leg`, position: P('ankle_l') },
          { name: `mixamorig:${s}ToeBase`, parent: `mixamorig:${s}Foot`, position: [m * toe[0], toe[1], toe[2]] },
        ];
      }),
    ];
    const got = landmarksFromSkeleton(bones);
    for (const k of ['ankle', 'knee', 'hip', 'hipHalfWidth', 'shoulder', 'shoulderHalfWidth', 'elbow', 'wrist', 'handTip', 'neckBase', 'headJoint', 'headTop', 'footLength'] as const) {
      expect(got[k], k).toBeCloseTo(lm[k], 9);
    }
    expect(fitHumanoid(HUMANOID, got).parts).toEqual(HUMANOID.parts);
    // units and floor
    const cm = landmarksFromSkeleton(bones.map((b) => ({ ...b, position: [b.position[0] * 100, b.position[1] * 100 + 5, b.position[2] * 100] })), { unitScale: 0.01, floorY: 5 });
    expect(cm.hip).toBeCloseTo(lm.hip, 9);
  });

  it('behaviour on the round-trip fit is bit-identical to the stock body (2 s stand and a push)', async () => {
    const run = async (def: RigDefinition): Promise<Float32Array> => {
      const world = await createWorld({ seed: 3 });
      const c = world.spawnCharacter({ definition: def });
      c.behaviours.start(bodyBalanceB);
      for (let i = 0; i < 150; i++) {
        if (i === 40) applyTrunkImpulse(c, 'spine_upper', [30, 0, 20]);
        world.step();
      }
      const out = Float32Array.from(c.sensors.states);
      world.dispose();
      return out;
    };
    const a = await run(HUMANOID);
    const b = await run(fitHumanoid(HUMANOID, humanoidLandmarks(HUMANOID), { name: 'roundTrip' }));
    expect(Buffer.from(b.buffer).equals(Buffer.from(a.buffer))).toBe(true);
  });
});
