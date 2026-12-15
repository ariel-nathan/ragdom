/**
 * Get-up pose classification from the measured resting body (pure functions, allocation-free).
 *
 * Inputs are the part states (STATE_STRIDE per part: pos 0-2, quat xyzw 3-6) and, optionally, the per-part contact force
 * (sensors.partForce). The trunk frame is the upper spine's: local +Y along the spine (toward the head), +Z out of the chest
 * (forward), +X to the character's left (rig convention: faces +Z, LEFT = +X).
 *
 *   lying  (spine axis within 30 deg of horizontal, chest low):   the chest axis that points most toward the ground picks
 *          prone (front down), supine (back down), side_l (left side down) or side_r.
 *   seated (spine axis up, pelvis low and loaded, knees not):     seated / propped on the hands.
 *   kneeling (spine axis up, a knee on the ground):               kneeling (upright or sitting on the heels).
 *   allFours (chest faces the ground, hands and knees or feet loaded, pelvis raised).
 *   standing (pelvis high, only the feet loaded).
 *   other  (anything else: inverted, draped over something).
 */
import { STATE_STRIDE } from '../../../core/types.js';
import type { RigInfo } from '../../../rig/types.js';
import { legRatio } from '../../rigScale.js';

export type GetUpPose = 'prone' | 'supine' | 'side_l' | 'side_r' | 'seated' | 'kneeling' | 'allFours' | 'standing' | 'other';
export const GETUP_POSES: readonly GetUpPose[] = ['prone', 'supine', 'side_l', 'side_r', 'seated', 'kneeling', 'allFours', 'standing', 'other'];

/** Features measured for the classification (all world frame, Y up). */
export interface PoseFeatures {
  /** World Y of the spine axis (+1 = upright, 0 = lying). */
  spineUp: number;
  /** World Y of the chest forward axis (-1 = facing the ground). */
  chestFwdY: number;
  /** World Y of the chest left axis (-1 = left side toward the ground). */
  chestLeftY: number;
  /** Heights above the ground (m) of the pelvis and upper spine centres. */
  pelvisY: number;
  chestY: number;
  /** Contact force (N) on: hands (hand + forearm), knees (shin), feet, pelvis + thighs, trunk. */
  hands: number;
  knees: number;
  feet: number;
  seat: number;
  trunk: number;
}

/** Part indices used by the classification (resolved once per rig). */
export interface ClassifyParts {
  pelvis: number; chest: number; head: number;
  handL: number; handR: number; forearmL: number; forearmR: number;
  shinL: number; shinR: number; thighL: number; thighR: number;
  footL: number; footR: number; spineLower: number;
  /** Leg length over the stock body's (rigScale.legRatio; 1 on the stock body): the height thresholds scale by it. */
  heightScale?: number;
}

export function classifyParts(rig: RigInfo): ClassifyParts {
  const p = (n: string): number => {
    const i = rig.partNames.indexOf(n);
    if (i < 0) throw new Error(`getup classify: rig has no part ${n}`);
    return i;
  };
  return {
    pelvis: p('pelvis'), chest: p('spine_upper'), head: p('head'),
    handL: p('hand_l'), handR: p('hand_r'), forearmL: p('forearm_l'), forearmR: p('forearm_r'),
    shinL: p('shin_l'), shinR: p('shin_r'), thighL: p('thigh_l'), thighR: p('thigh_r'),
    footL: p('foot_l'), footR: p('foot_r'), spineLower: p('spine_lower'),
    heightScale: legRatio(rig),
  };
}

/**
 * World Y component of a body axis (0 = left X, 1 = up Y, 2 = forward Z) of a part: its orientation (st[o+3..o+6]) relative
 * to its rest orientation (rest[ro..ro+3], rig.partRestRotation; as the sensors' chest axes), q · conj(rest).
 */
export function axisY(st: ArrayLike<number>, o: number, rest: ArrayLike<number>, ro: number, axis: 0 | 1 | 2): number {
  const ax = st[o + 3]!, ay = st[o + 4]!, az = st[o + 5]!, aw = st[o + 6]!;
  const bx = -(rest[ro] ?? 0), by = -(rest[ro + 1] ?? 0), bz = -(rest[ro + 2] ?? 0), bw = rest[ro + 3] ?? 1;
  const x = aw * bx + ax * bw + ay * bz - az * by;
  const y = aw * by - ax * bz + ay * bw + az * bx;
  const z = aw * bz + ax * by - ay * bx + az * bw;
  const w = aw * bw - ax * bx - ay * by - az * bz;
  // second row of the rotation matrix
  if (axis === 0) return 2 * (x * y + w * z);
  if (axis === 1) return 1 - 2 * (x * x + z * z);
  return 2 * (y * z - w * x);
}

/** Fill `f` from the part states (heights relative to `groundY`) and contact forces (may be undefined: forces 0). */
export function measureFeatures(
  parts: ClassifyParts, rest: ArrayLike<number>, st: ArrayLike<number>, force: ArrayLike<number> | undefined, groundY: number, f: PoseFeatures,
): PoseFeatures {
  const oc = parts.chest * STATE_STRIDE, rc = 4 * parts.chest;
  f.spineUp = axisY(st, oc, rest, rc, 1);
  f.chestFwdY = axisY(st, oc, rest, rc, 2);
  f.chestLeftY = axisY(st, oc, rest, rc, 0);
  f.pelvisY = st[parts.pelvis * STATE_STRIDE + 1]! - groundY;
  f.chestY = st[oc + 1]! - groundY;
  if (!force) {
    f.hands = 0; f.knees = 0; f.feet = 0; f.seat = 0; f.trunk = 0;
    return f;
  }
  f.hands = force[parts.handL]! + force[parts.handR]! + force[parts.forearmL]! + force[parts.forearmR]!;
  f.knees = force[parts.shinL]! + force[parts.shinR]!;
  f.feet = force[parts.footL]! + force[parts.footR]!;
  f.seat = force[parts.pelvis]! + force[parts.thighL]! + force[parts.thighR]!;
  f.trunk = force[parts.chest]! + force[parts.spineLower]!;
  return f;
}

export function makeFeatures(): PoseFeatures {
  return { spineUp: 0, chestFwdY: 0, chestLeftY: 0, pelvisY: 0, chestY: 0, hands: 0, knees: 0, feet: 0, seat: 0, trunk: 0 };
}

/** Contact force (N) that counts as "loaded" for the classification. */
const LOADED = 40;

/** Classify the features (see the header). */
export function classifyFeatures(f: PoseFeatures, k = 1): GetUpPose {
  // heights (m) are the stock body's, times k (rig leg length / stock leg length; exactly 1 on the stock body)
  const lying = Math.abs(f.spineUp) < 0.5 && f.chestY < 0.45 * k && f.pelvisY < 0.4 * k;
  if (lying) {
    // the chest axis pointing most toward the ground: -fwd (front down), +fwd (back down), -left (left side down), +left
    let best: GetUpPose = 'prone', score = -f.chestFwdY;
    if (f.chestFwdY > score) { best = 'supine'; score = f.chestFwdY; }
    if (-f.chestLeftY > score) { best = 'side_l'; score = -f.chestLeftY; }
    if (f.chestLeftY > score) { best = 'side_r'; }
    return best;
  }
  if (f.chestFwdY < -0.5 && f.hands > LOADED && (f.knees > LOADED || f.feet > LOADED)) return 'allFours';
  if (f.spineUp > 0.5) {
    if (f.knees > LOADED && f.pelvisY < 0.7 * k) return 'kneeling';
    if (f.pelvisY < 0.35 * k && f.seat > LOADED) return 'seated';
    if (f.pelvisY > 0.7 * k && f.feet > LOADED && f.hands < LOADED && f.knees < LOADED && f.seat < LOADED) return 'standing';
  }
  return 'other';
}
