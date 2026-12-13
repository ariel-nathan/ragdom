/**
 * Joint-limit evaluation from the rig definition (engine independent).
 *
 * For a joint with rest world orientations Rp0 (parent) and Rc0 (child) and a
 * current relative rotation q = parent⁻¹·child, the anatomical joint delta is
 *     D = Rp0 · q · Rc0⁻¹                      (POSE CONVENTION, rig/types.ts)
 *
 * Swing-twist limits are evaluated the way the Jolt backend enforces them: the
 * asymmetric swing ranges are centred by rotating the parent's constraint frame
 * by the range centre (qOff), so with
 *     CS2 = basis(t, p×t, p)        t = twist axis, p = swing1 axis (anatomical)
 *     CS1 = qOff · CS2 (as a basis: t1 = qOff·t, p1 = qOff·p)
 * the rotation of the child constraint frame relative to the parent's is
 *     q_cs = CS1⁻¹ · D · CS2
 * which is decomposed as swing·twist about X (twist about the segment axis), with
 * symmetric limits ±halfNormal about CS Z (= swing1) and ±halfPlane about CS Y
 * (= swing1 × twist), either independently ('pyramid') or as an ellipse ('cone').
 * Hinges: the signed angle of D about the hinge axis against [min, max].
 */
import { DEG, qFromBasis, qFromRotVec, qMul, qConj, qRotate, qSwingTwistX, qTwistAngle, vAdd, vCross, vDot, vNorm, vScale, type Q4, type V3 } from '../core/math.js';
import type { RigInfo } from './types.js';

export interface JointLimitFrame {
  readonly type: 'swingTwist' | 'hinge';
  readonly rp0: Q4;
  readonly rc0: Q4;
  /** swing-twist */
  readonly cs1: Q4;
  readonly cs2: Q4;
  readonly halfNormal: number;
  readonly halfPlane: number;
  readonly twistMin: number;
  readonly twistMax: number;
  readonly cone: boolean;
  /** hinge (anatomical axis, radians) */
  readonly axis: V3;
  readonly min: number;
  readonly max: number;
}

/** Centred constraint frames for an asymmetric swing-twist joint (axes unit, ranges radians). */
export function swingTwistFrames(
  twistAxis: readonly number[],
  swing1Axis: readonly number[],
  swing2Axis: readonly number[],
  swing1Range: readonly [number, number],
  swing2Range: readonly [number, number],
): { t: V3; p: V3; t1: V3; p1: V3; halfNormal: number; halfPlane: number } {
  const t = vNorm(twistAxis);
  const p = vNorm(swing1Axis);
  const s = vCross(p, t); // CS Y axis
  const sign2 = Math.sign(vDot(s, swing2Axis)) || 1;
  const rangeB: [number, number] = sign2 > 0 ? [swing2Range[0], swing2Range[1]] : [-swing2Range[1], -swing2Range[0]];
  const cA = (swing1Range[0] + swing1Range[1]) / 2;
  const cB = (rangeB[0] + rangeB[1]) / 2;
  const qOff = qFromRotVec(vAdd(vScale(p, cA), vScale(s, cB)));
  return {
    t,
    p,
    t1: qRotate(qOff, t),
    p1: qRotate(qOff, p),
    halfNormal: (swing1Range[1] - swing1Range[0]) / 2,
    halfPlane: (rangeB[1] - rangeB[0]) / 2,
  };
}

export function createLimitFrames(rig: RigInfo): JointLimitFrame[] {
  const frames: JointLimitFrame[] = [];
  for (let j = 0; j < rig.jointCount; j++) {
    const c = rig.jointChild[j]!;
    const p = rig.partParent[c]!;
    const rp0 = Array.from(rig.partRestRotation.subarray(p * 4, p * 4 + 4)) as Q4;
    const rc0 = Array.from(rig.partRestRotation.subarray(c * 4, c * 4 + 4)) as Q4;
    const def = rig.def.parts[c]!.joint!;
    if (def.type === 'swingTwist') {
      const f = swingTwistFrames(def.twistAxis, def.swing1.axis, def.swing2.axis,
        [def.swing1.range[0] * DEG, def.swing1.range[1] * DEG], [def.swing2.range[0] * DEG, def.swing2.range[1] * DEG]);
      frames.push({
        type: 'swingTwist', rp0, rc0,
        cs1: qFromBasis(f.t1, vCross(f.p1, f.t1), f.p1),
        cs2: qFromBasis(f.t, vCross(f.p, f.t), f.p),
        halfNormal: f.halfNormal, halfPlane: f.halfPlane,
        twistMin: def.twist[0] * DEG, twistMax: def.twist[1] * DEG,
        cone: def.swingType === 'cone',
        axis: [1, 0, 0], min: 0, max: 0,
      });
    } else {
      frames.push({
        type: 'hinge', rp0, rc0,
        cs1: [0, 0, 0, 1], cs2: [0, 0, 0, 1], halfNormal: 0, halfPlane: 0, twistMin: 0, twistMax: 0, cone: false,
        axis: vNorm(def.axis), min: def.range[0] * DEG, max: def.range[1] * DEG,
      });
    }
  }
  return frames;
}

/** Anatomical delta D = Rp0 · q · Rc0⁻¹ for a relative rotation q = parent⁻¹·child. */
export function jointDelta(f: JointLimitFrame, q: readonly number[]): Q4 {
  return qMul(qMul(f.rp0, q), qConj(f.rc0));
}

/** Limit exceedance in radians (0 inside the limits) for relative rotation q = parent⁻¹·child. */
export function limitViolation(f: JointLimitFrame, q: readonly number[]): number {
  return limitViolationDelta(f, jointDelta(f, q));
}

/** Limit exceedance in radians (0 inside the limits) for an anatomical joint delta D (see header). */
export function limitViolationDelta(f: JointLimitFrame, d: readonly number[]): number {
  if (f.type === 'hinge') {
    const a = qTwistAngle(d, f.axis);
    return Math.max(0, a - f.max, f.min - a);
  }
  const qcs = qMul(qMul(qConj(f.cs1), d), f.cs2);
  const { swing, twist } = qSwingTwistX(qcs);
  let ta = 2 * Math.atan2(twist[0], twist[3]);
  if (ta > Math.PI) ta -= 2 * Math.PI;
  if (ta < -Math.PI) ta += 2 * Math.PI;
  let v = Math.max(0, ta - f.twistMax, f.twistMin - ta);
  const sw = swing[3] < 0 ? [-swing[0], -swing[1], -swing[2], -swing[3]] : swing;
  if (f.cone) {
    const sy = sw[1]!, sz = sw[2]!;
    const sl = Math.hypot(sy, sz);
    if (sl > 1e-9) {
      const ang = 2 * Math.atan2(sl, sw[3]!);
      const dy = sy / sl, dz = sz / sl;
      const ey = Math.sin(f.halfPlane / 2), ez = Math.sin(f.halfNormal / 2);
      const sinB = 1 / Math.sqrt((dy / ey) ** 2 + (dz / ez) ** 2);
      const bound = 2 * Math.asin(Math.min(1, sinB));
      v = Math.max(v, ang - bound);
    }
  } else {
    const ay = 2 * Math.atan2(sw[1]!, sw[3]!);
    const az = 2 * Math.atan2(sw[2]!, sw[3]!);
    v = Math.max(v, Math.abs(ay) - f.halfPlane, Math.abs(az) - f.halfNormal);
  }
  return v;
}
