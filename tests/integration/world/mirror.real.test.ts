/**
 * Physics mirror symmetry: what the simulated humanoid does on its left it must do on its right.
 *
 * The rig is exactly mirrored (tests/core/mirrorAudit.test.ts). What is left is the solver. Jolt's
 * Gauss-Seidel solver applies constraints one after another, and three orders are not mirrored:
 *  - joints of equal priority are solved in creation order (left part, then its twin): with the feet
 *    pinned and no contacts that gives 0.16 mm of lateral COM drift in 0.7 s, and swapping the
 *    creation order mirrors it EXACTLY (test 1). That shows the rig and the joint frames are exactly
 *    mirrored, and that this part is pure solve order.
 *  - a box foot's contact points are solved in its face's vertex order. That order is the same on
 *    both feet in each foot's own frame and cannot be mirrored (a face polygon is always
 *    counter-clockwise). A heavy body landing on the feet therefore rolls both feet THE SAME WAY.
 *    This is the main term. At the default (Jolt) 2 cm penetration slop the roll stays (feet resting
 *    tilted in the ground: standing 1.7 mm right of centre, left load share 0.475; test 3 guards it).
 *    At a 0.5 mm slop the position solver flattens the feet again (test 2). That slop is not the
 *    default yet: the controllers need retuning first (src/backend/types.ts, DEFAULT_PENETRATION_SLOP).
 *  - what is left is a transient of the velocity solver. It shrinks with more iterations or substeps
 *    (test 3: mirrored pushes, at the default 2x40 and at 8 substeps).
 */
import { describe, expect, it } from 'vitest';
import { STATE_STRIDE } from '../../../src/core/types.js';
import { createWorld } from '../../../src/world/index.js';
import { createJoltBackend } from '../../../src/backend/jolt/index.js';
import { defaultHumanoid } from '../../../src/rig/variants.js';
import { mirrorPartName } from '../../../src/rig/mirrorAudit.js';
import type { RigDefinition } from '../../../src/rig/types.js';
import type { Character, World } from '../../../src/world/types.js';

/** The humanoid with every right part created before its left twin (bodies and joints). */
const BASE = defaultHumanoid(); // today's humanoid (the spine4 variant with RAGDOM_SPINE=4)
const SWAPPED: RigDefinition = {
  ...BASE,
  parts: (() => {
    const parts = [...BASE.parts];
    for (let i = 0; i + 1 < parts.length; i++) {
      if (parts[i]!.name.endsWith('_l') && parts[i + 1]!.name === mirrorPartName(parts[i]!.name)) {
        [parts[i], parts[i + 1]] = [parts[i + 1]!, parts[i]!];
        i++;
      }
    }
    return parts;
  })(),
};

function comX(c: Character): number {
  const s = (c as unknown as { states: Float32Array }).states;
  let x = 0, m = 0;
  for (let i = 0; i < c.rig.partCount; i++) {
    x += c.rig.partMass[i]! * s[i * STATE_STRIDE]!;
    m += c.rig.partMass[i]!;
  }
  return x / m;
}

function ground(w: World): void {
  w.addStatic({ name: 'ground', shape: { kind: 'box', halfExtents: [50, 0.5, 50] }, position: [0, -0.5, 0], friction: 0.9 });
}

/** Lateral COM (m) per step of a character with no behaviours (muscles hold the rest pose). */
async function track(opts: { def?: RigDefinition; pinFeet?: boolean; steps: number; substeps?: number; penetrationSlop?: number; push?: { part: string; x: number; step: number } }): Promise<number[]> {
  const backend = await createJoltBackend({ substeps: opts.substeps ?? 2, ...(opts.penetrationSlop !== undefined ? { penetrationSlop: opts.penetrationSlop } : {}) });
  const w = await createWorld({ seed: 1, backend });
  try {
    if (!opts.pinFeet) ground(w);
    const c = w.spawnCharacter({ position: [0, 0, 0], ...(opts.def ? { definition: opts.def } : {}) });
    if (opts.pinFeet) {
      c.setPinned('foot_l', true);
      c.setPinned('foot_r', true);
    }
    const out: number[] = [];
    for (let k = 0; k < opts.steps; k++) {
      if (opts.push && k === opts.push.step) c.applyImpulse(opts.push.part, [opts.push.x, 0, 0]);
      w.step();
      out.push(comX(c));
    }
    return out;
  } finally {
    w.dispose();
    backend.dispose();
  }
}

/** Jolt's own default penetration slop (m). */
const JOLT_PENETRATION_SLOP = 0.02;
const maxAbs = (a: readonly number[]): number => a.reduce((m, v) => Math.max(m, Math.abs(v)), 0);
const maxSum = (a: readonly number[], b: readonly number[]): number => a.reduce((m, v, i) => Math.max(m, Math.abs(v + b[i]!)), 0);

describe('physics mirror symmetry', () => {
  it('joints alone (feet pinned, no contacts): swapping left/right creation order mirrors the result exactly', async () => {
    const a = await track({ pinFeet: true, steps: 60 });
    const b = await track({ pinFeet: true, steps: 60, def: SWAPPED });
    // the joint solve-order residual itself: sub-millimetre (0.16 mm at 2x40)
    expect(maxAbs(a)).toBeLessThan(0.0004);
    // ... and exactly order-made: the swapped build is its mirror image to float precision (4e-8 m measured)
    expect(maxSum(a, b)).toBeLessThan(1e-6);
  });

  /** No-behaviour standing: peak |COM x| and |vx| over the first 1 s, |COM x| and left load share at 3 s. */
  async function stand(penetrationSlop: number): Promise<{ peak: number; peakV: number; end: number; share: number }> {
    const backend = await createJoltBackend({ substeps: 2, penetrationSlop });
    const w = await createWorld({ seed: 1, backend });
    try {
      ground(w);
      const c = w.spawnCharacter({ position: [0, 0, 0] });
      let peak = 0, peakV = 0;
      for (let k = 0; k < 180; k++) {
        w.step();
        if (k < 60) {
          peak = Math.max(peak, Math.abs(c.sensors.com[0]!));
          peakV = Math.max(peakV, Math.abs(c.sensors.comVel[0]!));
        }
      }
      const lL = c.sensors.footL.load, lR = c.sensors.footR.load;
      return { peak, peakV, end: Math.abs(c.sensors.com[0]!), share: lL / (lL + lR) };
    } finally {
      w.dispose();
      backend.dispose();
    }
  }

  it('no-behaviour standing: small lateral drift and an even load split once feet cannot rest tilted (0.5 mm slop)', async () => {
    // measured: peak 0.72 mm, 3.8 mm/s, at 3 s 0.20 mm and load share 0.501
    const s = await stand(0.0005);
    expect(s.peak).toBeLessThan(0.0012);
    expect(s.peakV).toBeLessThan(0.006);
    expect(s.end).toBeLessThan(0.0006);
    expect(Math.abs(s.share - 0.5)).toBeLessThan(0.005);
  });

  it('no-behaviour standing at the default (Jolt) 2 cm slop: the frozen foot tilt, guarded so it cannot grow unnoticed', async () => {
    // measured: peak 2.73 mm, 8.0 mm/s, at 3 s 1.75 mm and load share 0.475 (both feet rolled ~3 mrad the same way)
    const s = await stand(JOLT_PENETRATION_SLOP);
    expect(s.peak).toBeLessThan(0.0035);
    expect(s.peakV).toBeLessThan(0.010);
    expect(s.end).toBeLessThan(0.0025);
    expect(Math.abs(s.share - 0.5)).toBeLessThan(0.035);
  });

  it('mirrored pushes give mirrored responses (the residual is solver convergence: it shrinks with substeps)', async () => {
    for (const [part, J] of [['pelvis', 8], ['thigh_l', 12]] as const) {
      for (const [slop, bound] of [[0.0005, 0.004], [JOLT_PENETRATION_SLOP, 0.0075]] as const) {
        const a = await track({ steps: 150, penetrationSlop: slop, push: { part, x: J, step: 60 } });
        const b = await track({ steps: 150, penetrationSlop: slop, push: { part: mirrorPartName(part), x: -J, step: 60 } });
        expect(maxSum(a, b)).toBeLessThan(bound); // 2x40: 2.5-2.7 mm at 0.5 mm slop, 5.5-6.2 mm at 2 cm
      }
    }
    const a = await track({ steps: 150, substeps: 8, penetrationSlop: 0.0005, push: { part: 'pelvis', x: 8, step: 60 } });
    const b = await track({ steps: 150, substeps: 8, penetrationSlop: 0.0005, push: { part: 'pelvis', x: -8, step: 60 } });
    expect(maxSum(a, b)).toBeLessThan(0.0006); // 8x40: 0.37 mm
  }, 90_000);
});
