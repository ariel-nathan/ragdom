/**
 * The stock humanoid's four-segment spine (src/rig/humanoid.ts = splitSpine of the two-segment base in humanoidBase.ts;
 * 21 parts / 20 joints): exactly mirror symmetric, and the same body as the base in what fitting and the trunk helpers
 * lean on: total mass, centre of mass, standing height, trunk span and joint ranges of each pair.
 */
import { describe, expect, it } from 'vitest';
import { HUMANOID } from '../../src/rig/humanoid.js';
import { HUMANOID_BASE as BASE } from '../../src/rig/humanoidBase.js';
import { auditMirror } from '../../src/rig/mirrorAudit.js';
import { createRigInfo, validateRigDefinition } from '../../src/rig/rigInfo.js';
import { legacyBodiesOf, legacyDefinitionOf, legacyPartName, spineSplitOf, trunkPartNames } from '../../src/rig/variants.js';
import type { RigDefinition, SwingTwistJointDef } from '../../src/rig/types.js';
import { BODY_SITE_NAMES, BODY_SITES, projectToSurface, siteFor } from '../../src/behaviours/bodySurface.js';
import { zoneOf } from '../../src/behaviours/library/injury/zones.js';

function com(def: RigDefinition): [number, number, number] {
  let m = 0, x = 0, y = 0, z = 0;
  for (const p of def.parts) { m += p.mass; x += p.mass * p.position[0]; y += p.mass * p.position[1]; z += p.mass * p.position[2]; }
  return [x / m, y / m, z / m];
}
/** Highest point of the body at rest (head sphere top). */
function top(def: RigDefinition): number {
  let t = -Infinity;
  for (const p of def.parts) {
    const s = p.shape;
    const h = s.kind === 'sphere' ? s.radius : s.kind === 'box' ? s.halfExtents[1] : s.kind === 'capsule' ? s.halfHeight + s.radius : 0;
    t = Math.max(t, p.position[1] + h);
  }
  return t;
}

describe('stock humanoid: the split spine', () => {
  it('is the base split: legacyDefinitionOf gives the two-segment base back; a rig without the split has none', () => {
    expect(legacyDefinitionOf(HUMANOID)).toBe(BASE);
    expect(spineSplitOf(BASE)).toBeUndefined();
    expect(trunkPartNames(BASE)).toEqual(['spine_lower', 'spine_upper']);
    expect(legacyBodiesOf(BASE, 'spine_upper')).toEqual(['spine_upper']);
  });

  it('has 21 parts / 20 joints, parents before children, and validates', () => {
    validateRigDefinition(HUMANOID);
    const info = createRigInfo(HUMANOID);
    expect(info.partCount).toBe(21);
    expect(info.jointCount).toBe(20);
    expect(HUMANOID.parts.slice(0, 6).map((p) => p.name)).toEqual(['pelvis', 'spine_lumbar', 'spine_lower', 'spine_thoracic', 'spine_upper', 'neck']);
    for (const n of ['lumbar', 'lumbar_upper', 'thoracic', 'thoracic_upper']) expect(info.jointIndex(n)).toBeGreaterThanOrEqual(0);
    for (let i = 1; i < info.partCount; i++) expect(info.partParent[i]!).toBeLessThan(i);
    expect(HUMANOID.roles).toEqual(BASE.roles);
    expect(trunkPartNames(HUMANOID)).toEqual(['spine_lumbar', 'spine_lower', 'spine_thoracic', 'spine_upper']);
    expect(legacyBodiesOf(HUMANOID, 'spine_upper')).toEqual(['spine_thoracic', 'spine_upper']);
    expect(legacyPartName('spine_lumbar')).toBe('spine_lower');
  });

  it('passes the mirror audit (definition, limits, rest margins, inertia, priorities)', () => {
    expect(auditMirror(HUMANOID)).toEqual([]);
  });

  it('mass, centre of mass and standing height match the two-segment base', () => {
    const m2 = BASE.parts.reduce((a, p) => a + p.mass, 0), m4 = HUMANOID.parts.reduce((a, p) => a + p.mass, 0);
    expect(m4).toBeCloseTo(m2, 9);
    const c2 = com(BASE), c4 = com(HUMANOID);
    for (let k = 0; k < 3; k++) expect(Math.abs(c4[k]! - c2[k]!)).toBeLessThan(1e-9);
    expect(top(HUMANOID)).toBeCloseTo(top(BASE), 9);
    // each pair spans the base's body exactly, at half its mass each, with the base's cross-section
    for (const pr of spineSplitOf(HUMANOID)!.pairs) {
      const old = BASE.parts.find((p) => p.name === pr.oldPart)!;
      const [a, b] = pr.parts.map((n) => HUMANOID.parts.find((p) => p.name === n)!);
      if (old.shape.kind !== 'box' || a!.shape.kind !== 'box' || b!.shape.kind !== 'box') throw new Error('box expected');
      expect(a!.mass + b!.mass).toBeCloseTo(old.mass, 12);
      expect(a!.position[1] - a!.shape.halfExtents[1]).toBeCloseTo(old.position[1] - old.shape.halfExtents[1], 12);
      expect(b!.position[1] + b!.shape.halfExtents[1]).toBeCloseTo(old.position[1] + old.shape.halfExtents[1], 12);
      expect(a!.shape.halfExtents[0]).toBe(old.shape.halfExtents[0]);
      expect(a!.shape.halfExtents[2]).toBe(old.shape.halfExtents[2]);
      // the pair's ranges add up to the base's joint, its series stiffness equals the base's
      const jo = old.joint as SwingTwistJointDef, ja = a!.joint as SwingTwistJointDef, jb = b!.joint as SwingTwistJointDef;
      expect(ja.name).toBe(pr.leader);
      expect(jb.name).toBe(pr.follower);
      expect(ja.anchor).toEqual(jo.anchor);
      for (const k of [0, 1] as const) {
        expect(ja.swing1.range[k] + jb.swing1.range[k]).toBeCloseTo(jo.swing1.range[k], 12);
        expect(ja.swing2.range[k] + jb.swing2.range[k]).toBeCloseTo(jo.swing2.range[k], 12);
        expect(ja.twist[k] + jb.twist[k]).toBeCloseTo(jo.twist[k], 12);
      }
      expect(1 / (1 / ja.stiffness + 1 / jb.stiffness)).toBeCloseTo(jo.stiffness, 9);
    }
  });

  it('body sites and wound zones land where they land on the two-segment base', () => {
    const r2 = createRigInfo(BASE), r4 = createRigInfo(HUMANOID);
    const sp = new Float64Array(3), sq = new Float64Array(3), n = new Float64Array(3);
    for (const name of BODY_SITE_NAMES) {
      const s2 = BODY_SITES[name]!, s4 = siteFor(r4, name)!;
      expect(siteFor(r2, name)).toBe(s2);
      projectToSurface(r2, r2.partIndex(s2.part), s2.offset, sp, n);
      const p2 = [0, 1, 2].map((k) => r2.partRestPosition[3 * r2.partIndex(s2.part) + k]! + sp[k]!);
      const i4 = r4.partIndex(s4.part);
      projectToSurface(r4, i4, s4.offset, sq, n);
      const p4 = [0, 1, 2].map((k) => r4.partRestPosition[3 * i4 + k]! + sq[k]!);
      for (let k = 0; k < 3; k++) expect(Math.abs(p4[k]! - p2[k]!), `${name}[${k}]`).toBeLessThan(1e-9);
      expect(legacyPartName(s4.part)).toBe(s2.part);
      const z2 = zoneOf(s2.part, sp).zone, z4 = zoneOf(s4.part, sq).zone;
      expect(z4, name).toBe(z2);
    }
  });
});
