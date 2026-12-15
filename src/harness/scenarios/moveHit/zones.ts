/**
 * Hit zones of the moving-reactions judge (movehit:report) and its calibration (movehit:calibrate): the part a hit lands
 * on and the surface point facing the incoming hit (the same projection InjuryDirector.applyHit makes when it is given
 * no point), so the calibration's pushes and the judge's shots land where the injury model puts the wound.
 */
import type { Vec3 } from '../../../core/types.js';
import { STATE_STRIDE } from '../../../core/types.js';
import type { Character } from '../../../world/types.js';
import { partPointToWorld, worldDirToPartRest } from '../../../behaviours/bodyFrame.js';
import { projectToSurface } from '../../../behaviours/bodySurface.js';

export interface MoveHitZone {
  /** Judge label. */
  readonly label: string;
  /** Part the hit lands on. */
  readonly part: string;
}

/** The judge's zones (task list: head, shoulder L/R, chest, abdomen, thigh L/R, shin, arm). */
export const MOVE_HIT_ZONES: readonly MoveHitZone[] = [
  { label: 'head', part: 'head' },
  { label: 'shoulderL', part: 'clavicle_l' },
  { label: 'shoulderR', part: 'clavicle_r' },
  { label: 'chest', part: 'spine_upper' },
  { label: 'abdomen', part: 'spine_lower' },
  { label: 'thighL', part: 'thigh_l' },
  { label: 'thighR', part: 'thigh_r' },
  { label: 'shin', part: 'shin_l' },
  { label: 'arm', part: 'upperarm_r' },
];

const V = new Float64Array(3), L = new Float64Array(3), N = new Float64Array(3), W = new Float64Array(3);

/**
 * World surface point of `part` facing a hit travelling along `dir` (unit, world), from the character's current part
 * states (STATE_STRIDE, e.g. read with backend.readStates). Writes it into out.
 */
export function hitPoint(c: Character, states: ArrayLike<number>, part: number, dir: ArrayLike<number>, out: [number, number, number]): Vec3 {
  worldDirToPartRest(c.rig, states, part, dir, V, STATE_STRIDE);
  V[0] = -V[0]!; V[1] = -V[1]!; V[2] = -V[2]!;
  projectToSurface(c.rig, part, V, L, N);
  partPointToWorld(c.rig, states, part, L, W, STATE_STRIDE);
  out[0] = W[0]!; out[1] = W[1]!; out[2] = W[2]!;
  return out;
}

/** Hit directions in the character's heading frame: the side the hit comes FROM (front = travelling backward). */
export const HIT_FROM: readonly [string, number][] = [['front', 180], ['back', 0], ['left', 270], ['right', 90]];

/** World direction of travel of a hit coming from `fromDeg` (heading frame: 0 = travelling forward, 90 = travelling
 *  toward +X local, i.e. coming from the right) for a character with heading `heading`. */
export function hitDirection(fromDeg: number, heading: number, out: [number, number, number]): Vec3 {
  const a = (fromDeg * Math.PI) / 180, ch = Math.cos(heading), sh = Math.sin(heading);
  const lx = Math.sin(a), lz = Math.cos(a);
  out[0] = ch * lx + sh * lz; out[1] = 0; out[2] = -sh * lx + ch * lz;
  return out;
}
