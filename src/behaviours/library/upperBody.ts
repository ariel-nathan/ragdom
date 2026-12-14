/**
 * Shared, allocation-free helpers for the upper-body behaviours (headLook,
 * flinch, armsCounterbalance, breathe, armReach). Not part of the public API.
 */
import type { PoseArray, RigInfo } from '../../rig/types.js';
import { writeJointDofs } from '../anatomy.js';
import { mulInto } from '../quat.js';
import type { ControlFrame } from '../types.js';

/** Constant-shape angle objects (one per call site keeps V8 monomorphic). */
export interface SpineAngles { flexion: number; lateralBend: number; rotation: number }
export interface ClavicleAngles { elevation: number; protraction: number; rotation: number }
export interface ShoulderAngles { flexion: number; abduction: number; rotation: number }
export interface WristAngles { flexion: number; radialDeviation: number; pronation: number }

export const spineAngles = (): SpineAngles => ({ flexion: 0, lateralBend: 0, rotation: 0 });
export const clavicleAngles = (): ClavicleAngles => ({ elevation: 0, protraction: 0, rotation: 0 });
export const shoulderAngles = (): ShoulderAngles => ({ flexion: 0, abduction: 0, rotation: 0 });

/**
 * Additive layering: out.pose[j] = below.pose[j] · D(angles) with weight 1, so a
 * light contribution (breathing, a crunch, a lean) rides on top of whatever the
 * layers below (bodyBalance, a held pose) do on that joint. `scratch` is a
 * full-size pose used as workspace.
 */
export function addJointDofs(
  rig: RigInfo, ctxBelow: ControlFrame, out: ControlFrame, scratch: PoseArray, j: number, dofs: Float64Array,
): void {
  writeJointDofs(rig, scratch, j, dofs);
  const p = out.pose, o = 4 * j;
  mulInto(p, o, ctxBelow.pose, o, scratch, o);
  normalize32(p, o);
  out.poseWeight[j] = 1;
}

/** Monomorphic (Float32Array) in-place normalisation for the hot paths of these behaviours. */
export function normalize32(q: Float32Array, o: number): void {
  const x = q[o]!, y = q[o + 1]!, z = q[o + 2]!, w = q[o + 3]!;
  const l = Math.sqrt(x * x + y * y + z * z + w * w);
  if (l > 1e-12) { const k = 1 / l; q[o] = x * k; q[o + 1] = y * k; q[o + 2] = z * k; q[o + 3] = w * k; }
  else { q[o] = 0; q[o + 1] = 0; q[o + 2] = 0; q[o + 3] = 1; }
}

// Angle objects → DOF arrays (anatomy.setJointDofs order). One function per shape keeps the
// property loads monomorphic: the object form of setJointAngles reads keys dynamically, which
// goes megamorphic with several shapes and boxes every number (measured ~1–4 kB per update).
const D3 = new Float64Array(3);
export function spineD(a: SpineAngles): Float64Array { D3[0] = a.flexion; D3[1] = a.lateralBend; D3[2] = a.rotation; return D3; }
export function clavicleD(a: ClavicleAngles): Float64Array { D3[0] = a.elevation; D3[1] = a.protraction; D3[2] = a.rotation; return D3; }
export function shoulderD(a: ShoulderAngles): Float64Array { D3[0] = a.flexion; D3[1] = a.abduction; D3[2] = a.rotation; return D3; }
export function wristD(a: WristAngles): Float64Array { D3[0] = a.flexion; D3[1] = a.radialDeviation; D3[2] = a.pronation; return D3; }
export interface HingeAngle { flexion: number }
export function hingeD(a: HingeAngle): Float64Array { D3[0] = a.flexion; D3[1] = 0; D3[2] = 0; return D3; }

/** Find a joint by its anatomical class (and side for limbs) using the rig's names; -1 if absent. */
export function jointByName(rig: RigInfo, ...names: string[]): number {
  for (const n of names) {
    const j = rig.jointIndex(n);
    if (j >= 0) return j;
  }
  return -1;
}

/** Joint indices used by the upper-body behaviours (missing joints are -1 and skipped). */
export interface UpperJoints {
  lumbar: number; thoracic: number; neck: number; head: number;
  clavicle: [number, number]; shoulder: [number, number]; elbow: [number, number]; wrist: [number, number];
}

export function upperJoints(rig: RigInfo): UpperJoints {
  return {
    lumbar: jointByName(rig, 'lumbar'),
    thoracic: jointByName(rig, 'thoracic'),
    neck: jointByName(rig, 'neck'),
    head: jointByName(rig, 'head'),
    clavicle: [jointByName(rig, 'clavicle_l'), jointByName(rig, 'clavicle_r')],
    shoulder: [jointByName(rig, 'shoulder_l'), jointByName(rig, 'shoulder_r')],
    elbow: [jointByName(rig, 'elbow_l'), jointByName(rig, 'elbow_r')],
    wrist: [jointByName(rig, 'wrist_l'), jointByName(rig, 'wrist_r')],
  };
}

export const DEG = Math.PI / 180;

export function clampAbs(x: number, m: number): number {
  return x > m ? m : x < -m ? -m : x;
}

/**
 * Joint-speed limiter for commanded rotations: moves out.pose[j] from prev[j]
 * toward the new target by at most maxStep radians (slerp), and stores the result
 * back in prev. It guards against IK branch flips (for example shoulder twist near
 * overhead targets), which would otherwise command 1000+ deg/s jumps. The step comes in
 * step[0] (radians), not as a number argument: a double passed to a call V8 does not inline
 * is boxed (a heap number per call).
 */
export function rateLimitJoint(prev: Float32Array, out: Float32Array, j: number, step: Float64Array): void {
  const o = 4 * j, maxStep = step[0]!;
  let dot = prev[o]! * out[o]! + prev[o + 1]! * out[o + 1]! + prev[o + 2]! * out[o + 2]! + prev[o + 3]! * out[o + 3]!;
  const sign = dot < 0 ? -1 : 1;
  dot = Math.abs(dot);
  const ang = 2 * Math.acos(dot > 1 ? 1 : dot);
  if (ang > maxStep) {
    const t = maxStep / ang;
    const half = ang / 2, s = Math.sin(half);
    const a = Math.sin((1 - t) * half) / s, b = (Math.sin(t * half) / s) * sign;
    for (let k = 0; k < 4; k++) out[o + k] = a * prev[o + k]! + b * out[o + k]!;
    normalize32(out, o);
  }
  for (let k = 0; k < 4; k++) prev[o + k] = out[o + k]!;
}

/**
 * Minimum-jerk position profile (Flash & Hogan 1985): s(u) = 10u³ − 15u⁴ + 6u⁵ for
 * u in [0, 1] (clamped). Peak velocity is 1.875·Δ/T at u = 0.5, so a move of Δ
 * radians whose peak speed must stay below v takes T ≥ 1.875·Δ / v.
 */
export function minJerk(u: number): number {
  if (u <= 0) return 0;
  if (u >= 1) return 1;
  const u3 = u * u * u;
  return u3 * (10 - 15 * u + 6 * u * u);
}

/** Peak-speed factor of the minimum-jerk profile: v_peak = MIN_JERK_PEAK · Δ / T. */
export const MIN_JERK_PEAK = 1.875;

/**
 * Smooth tracking of one joint angle (or any DOF) toward a moving target:
 * critically damped second order (natural frequency omega, rad/s) with the
 * velocity capped at vmax and the acceleration at amax, so a step in the target
 * becomes a bell-shaped velocity profile (accelerate, cruise ≤ vmax, brake)
 * instead of a jump. State in S[3i] (value), S[3i+1] (velocity), S[3i+2]
 * (target, written by the caller before the call); returns nothing (read S[3i]).
 * The target goes through the array because a computed double passed as an
 * argument to a non-inlined function is boxed (16 B) by V8; pass omega / vmax /
 * amax as constants.
 */
export function trackDof(S: Float64Array, i: number, dt: number, omega: number, vmax: number, amax: number): void {
  const x = S[3 * i]!, v = S[3 * i + 1]!, target = S[3 * i + 2]!;
  // (branch-free with Math.min/max: rarely taken branches deoptimise the function, and an
  // unoptimised function boxes every double it computes)
  const a = Math.max(-amax, Math.min(amax, omega * omega * (target - x) - 2 * omega * v));
  const e = target - x;
  const sgn = e >= 0 ? 1 : -1;
  // braking-aware: no more speed toward the target than can still be stopped in time
  const cap = Math.min(vmax, Math.sqrt(2 * amax * Math.abs(e)));
  let nv = sgn * Math.min((v + a * dt) * sgn, cap);
  nv = Math.max(-vmax, Math.min(vmax, nv));
  S[3 * i + 1] = nv;
  S[3 * i] = x + nv * dt;
}
