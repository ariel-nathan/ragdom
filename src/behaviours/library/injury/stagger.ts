/**
 * Stagger: a trunk-snap couple sized from the measured push budget, so a standing character visibly staggers without
 * falling. The chest is driven along the push by k and the pelvis the other way by hips × k: the trunk snaps hard while
 * the centre of mass gets only (1 − hips) × k, which is what would topple it.
 *
 * PUSH_BUDGET is measured (scripts/injury-push-budget.ts; INJURY.md "Stagger and push budget"): per direction in the
 * character's frame, the largest level at which ≥ 9 of 10 seeds stayed up on both bodies (19 and 21 parts), with every
 * lower level measured also ≥ 9/10.
 */
import type { Vec3 } from '../../../core/types.js';
import type { Character } from '../../../world/types.js';
import { partRestDirToWorld } from '../../bodyFrame.js';
import { applyTrunkImpulse } from '../../../rig/variants.js';

/** Push direction in the character's frame: 'back' = pushed backwards (a hit from the front), 'forward' = from behind. */
export type PushDirection = 'back' | 'forward' | 'left' | 'right';
export type PushTable = Readonly<Record<PushDirection, number>>;

/**
 * Measured push budget (N·s), horizontal, one impulse at t = 1 s on the phase 2 standing body (bodyBalanceB):
 *  - standing: nothing else; justHit: an InjuryDirector and an 18 N·s chest bullet (damage 0.6) on the same step;
 *  - shove: J on spine_upper; couple: +k on spine_upper and −0.6 k on the pelvis (`hips` 0.6).
 * Values: per body the largest measured level with it and every lower measured level ≥ 9/10 up; the smaller of the two
 * bodies (19 and 21 parts). Grid: 5 N·s steps from 0 / 10 N·s, refined in 2 N·s steps next to the first failure.
 */
export const PUSH_BUDGET = Object.freeze({
  hips: 0.6,
  standing: Object.freeze({
    shove: Object.freeze({ back: 70, forward: 90, left: 62, right: 64 }) as PushTable,
    couple: Object.freeze({ back: 90, forward: 105, left: 62, right: 64 }) as PushTable,
  }),
  justHit: Object.freeze({
    shove: Object.freeze({ back: 50, forward: 35, left: 36, right: 41 }) as PushTable,
    couple: Object.freeze({ back: 62, forward: 46, left: 44, right: 44 }) as PushTable,
  }),
});
export interface StaggerOptions {
  /** World direction of the push (horizontal part used; need not be unit). */
  readonly direction: Vec3;
  /** 0..1 of the budget couple for that direction (default 0.8: inside the measured ≥ 90 % level). */
  readonly strength?: number;
  /** Pelvis counter-push as a share of the chest push (default 0.6, the measured one; other values are not measured). */
  readonly hips?: number;
  /** Which budget row: 'justHit' (default: a character that was just hit) or 'standing' (an unhurt standing one). */
  readonly budget?: 'justHit' | 'standing';
}

export interface StaggerResult {
  /** Chest impulse k (N·s) along the push, pelvis impulse (N·s) against it, and the net (N·s) along it. */
  readonly chest: number;
  readonly pelvis: number;
  readonly net: number;
  /** The budget couple (N·s) for this direction (strength 1). */
  readonly budget: number;
}

const DEFAULT_STRENGTH = 0.8;
const S = new Float64Array(3);

/** Budget of a table for a world direction on a character: the four directions blended by the squared cosines in the
 *  character's frame (from the pelvis's facing). */
export function pushBudgetFor(character: Character, direction: Vec3, table: PushTable): number {
  const rig = character.rig, pel = rig.partIndex('pelvis');
  partRestDirToWorld(rig, character.sensors.states, pel, [0, 0, 1], S);
  let fx = S[0]!, fz = S[2]!;
  const fl = Math.hypot(fx, fz);
  if (fl > 1e-6) { fx /= fl; fz /= fl; } else { fx = 0; fz = 1; }
  const dl = Math.hypot(direction[0], direction[2]);
  if (!(dl > 1e-9)) return 0;
  const dx = direction[0] / dl, dz = direction[2] / dl;
  const a = dx * fx + dz * fz;            // along the facing (+: pushed forward)
  const b = dx * fz - dz * fx;            // toward the character's left (+X when facing +Z)
  return a * a * (a >= 0 ? table.forward : table.back) + b * b * (b >= 0 ? table.left : table.right);
}

/** Apply the stagger couple to `character` (horizontal; returns what was applied). */
export function staggerImpulse(character: Character, options: StaggerOptions): StaggerResult {
  const st = Math.min(1, Math.max(0, options.strength ?? DEFAULT_STRENGTH));
  const hips = options.hips ?? PUSH_BUDGET.hips;
  if (!(hips >= 0 && hips <= 1)) throw new Error('staggerImpulse: hips must be in 0..1');
  const table = PUSH_BUDGET[options.budget ?? 'justHit'].couple;
  const dl = Math.hypot(options.direction[0], options.direction[2]);
  const budget = pushBudgetFor(character, options.direction, table);
  const k = st * budget;
  if (!(dl > 1e-9) || !(k > 0)) return { chest: 0, pelvis: 0, net: 0, budget };
  const ux = options.direction[0] / dl, uz = options.direction[2] / dl;
  applyTrunkImpulse(character, 'spine_upper', [ux * k, 0, uz * k]);
  if (hips > 0) character.applyImpulse('pelvis', [-ux * k * hips, 0, -uz * k * hips]);
  return { chest: k, pelvis: k * hips, net: k * (1 - hips), budget };
}
