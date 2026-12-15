/**
 * Body measures of a rig for behaviours that were written against the stock humanoid's sizes, and the stock body's own
 * measures to compare with (rig fitting, src/rig/fit.ts). Read from the definition's rest geometry, cached per definition.
 *
 * Rule for the behaviours that use it: a stock-size constant c becomes c · (rig measure / stock measure), or
 * c + (rig measure − stock measure) for an offset from a body feature. On the stock humanoid (and its split spine,
 * whose measures are the same numbers) the ratio is exactly 1 and the difference exactly 0, so those behaviours compute
 * the very same numbers as before (bit for bit).
 */
import { HUMANOID } from '../rig/humanoid.js';
import type { PartDef, RigDefinition, RigInfo } from '../rig/types.js';
import { createRigInfo } from '../rig/rigInfo.js';
import { legacyRigInfoOf, spineSplitOf } from '../rig/variants.js';

export interface RigMeasures {
  /** Hip joint to sole (RigInfo.legLength). */
  readonly legLength: number;
  /** Standing height. */
  readonly stature: number;
  /** Rest height of the pelvis centre of mass. */
  readonly pelvisY: number;
  /** Bottom of the pelvis body, top of the chest (role) body, at rest. */
  readonly pelvisBottom: number;
  readonly chestTop: number;
  /** Largest half-width / half-depth of the trunk boxes (pelvis and spine bodies). */
  readonly trunkHalfX: number;
  readonly trunkHalfZ: number;
  /** Head centre height and radius. */
  readonly headY: number;
  readonly headR: number;
  /** Neck joint and head joint heights, neck radius. */
  readonly neckY0: number;
  readonly neckY1: number;
  readonly neckR: number;
  /** Thigh and shin radii (left). */
  readonly thighR: number;
  readonly shinR: number;
  /** Shoulder and hip joint half-widths (left). */
  readonly shoulderX: number;
  readonly hipX: number;
}

const halfY = (p: PartDef): number => (p.shape.kind === 'box' ? p.shape.halfExtents[1] : p.shape.kind === 'sphere' ? p.shape.radius : p.shape.kind === 'capsule' ? p.shape.halfHeight + p.shape.radius : 0);
const radius = (p: PartDef | undefined, fallback: number): number => (p && (p.shape.kind === 'capsule' || p.shape.kind === 'sphere') ? p.shape.radius : fallback);

function measure(rig: RigInfo): RigMeasures {
  const def: RigDefinition = rig.def;
  const part = (n: string): PartDef | undefined => def.parts.find((p) => p.name === n);
  const anchor = (j: string, fallback: [number, number, number]): readonly number[] => def.parts.find((p) => p.joint?.name === j)?.joint?.anchor ?? fallback;
  const pelvis = def.parts[rig.pelvis]!, chest = def.parts[rig.chest]!, head = def.parts[rig.head]!;
  let hx = 0, hz = 0;
  for (const p of def.parts) {
    if ((p.region === 'pelvis' || p.region === 'spine') && p.shape.kind === 'box') { hx = Math.max(hx, p.shape.halfExtents[0]); hz = Math.max(hz, p.shape.halfExtents[2]); }
  }
  return {
    legLength: rig.legLength ?? 0,
    stature: def.stature,
    pelvisY: pelvis.position[1],
    pelvisBottom: pelvis.position[1] - halfY(pelvis),
    chestTop: chest.position[1] + halfY(chest),
    trunkHalfX: hx,
    trunkHalfZ: hz,
    headY: head.position[1],
    headR: radius(head, 0.1),
    neckY0: anchor('neck', [0, 0, 0])[1]!,
    neckY1: anchor('head', [0, 0, 0])[1]!,
    neckR: radius(part('neck'), 0.045),
    thighR: radius(part('thigh_l'), 0.07),
    shinR: radius(part('shin_l'), 0.05),
    shoulderX: Math.abs(anchor('shoulder_l', [0, 0, 0])[0]!),
    hipX: Math.abs(anchor('hip_l', [0, 0, 0])[0]!),
  };
}

const CACHE = new WeakMap<RigDefinition, RigMeasures>();
/** Measures of a rig (cached per definition). A split-spine rig is measured on the two-segment body it was split from. */
export function rigMeasures(rig: RigInfo): RigMeasures {
  let m = CACHE.get(rig.def);
  if (!m) {
    m = spineSplitOf(rig.def) ? rigMeasures(legacyRigInfoOf(rig.def)) : measure(rig);
    CACHE.set(rig.def, m);
  }
  return m;
}

let stock: RigMeasures | undefined;
/** Measures of the stock humanoid (the body the behaviours' constants were written for). */
export function stockMeasures(): RigMeasures {
  stock ??= rigMeasures(createRigInfo(HUMANOID));
  return stock;
}

/** Leg length of the rig over the stock leg length (exactly 1 on the stock body). */
export function legRatio(rig: RigInfo): number {
  return rigMeasures(rig).legLength / stockMeasures().legLength;
}

/** Stature of the rig over the stock stature (exactly 1 on the stock body). */
export function statureRatio(rig: RigInfo): number {
  return rigMeasures(rig).stature / stockMeasures().stature;
}
