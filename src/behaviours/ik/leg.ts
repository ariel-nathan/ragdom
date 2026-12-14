/**
 * Analytic leg IK: hip (swing-twist) + knee (hinge) + ankle (swing-twist) joint
 * targets that put a foot's SOLE CENTRE at a world point with a world
 * orientation, given the pelvis pose, with knee-direction control.
 *
 *   const ik = createLegIk(rig, 'l');
 *   ik.solve(pelvisPos, 0, pelvisRot, 0, solePos, 0, footRot, 0, kneeDir, 0, out.pose);
 *
 * The result is written as joint deltas D_j (pose convention, rig/types.ts) into
 * the pose array for the three joints and, by default, clamped into the physics
 * limits. Forward kinematics of the written pose from the same pelvis pose
 * reproduces the target (exactly when reachable and inside the limits; see the
 * unit tests). Allocation-free after creation; one solver per leg.
 *
 * Geometry is read from the rig at creation: hip/knee/ankle anchors, segment
 * lengths, the sole centre (lowest face centre of the foot shape) and the rest
 * rotations (general, not assumed identity).
 */
import type { PoseArray, RigInfo } from '../../rig/types.js';
import { clampJointToLimits } from '../pose.js';
import { conjInto, mulInto } from '../quat.js';
import { hypot3 } from '../../core/math.js';
import {
  frameFromXY, frameFromYZ, mat3MulTN, matrixFromQuat, quatFromMatrix, solveTwoBone, type TwoBoneResult,
} from './twoBone.js';

export interface LegIkResult {
  /** Requested sole target lies this far outside the reach of the leg (m); 0 = reachable. */
  shortfall: number;
  /** Knee flexion of the solution before limit clamping (rad). */
  kneeFlexion: number;
  /** Limit corrections applied to hip / knee / ankle (rad); 0 = inside the limits. */
  hipCorrection: number;
  kneeCorrection: number;
  ankleCorrection: number;
}

export interface LegIk {
  readonly side: 'l' | 'r';
  readonly hipJoint: number;
  readonly kneeJoint: number;
  readonly ankleJoint: number;
  /** Thigh and shin lengths (m). */
  readonly thighLength: number;
  readonly shinLength: number;
  /** Hip joint centre relative to the pelvis body origin at rest (m, rest axes). */
  readonly hipOffset: Float64Array;
  /** Sole centre relative to the ankle joint centre at rest (m, rest axes). */
  readonly soleOffset: Float64Array;
  /** Last solution's joint centres (world): hip, knee (before clamping), ankle (reached). */
  readonly hip: Float64Array;
  readonly knee: Float64Array;
  readonly ankle: Float64Array;
  readonly result: LegIkResult;
  /**
   * Solve and write the three joint targets into `pose`.
   * pelvisPos/pelvisRot: world pose of the pelvis body (its centre of mass and rotation).
   * sole: target sole centre (world). footRot: target world rotation of the foot body.
   * kneeDir: world direction the knee should point (e.g. the foot's forward axis).
   * maxExtension: fraction of the full leg length the hip–ankle distance may reach (default 0.999).
   */
  solve(
    pelvisPos: ArrayLike<number>, po: number,
    pelvisRot: ArrayLike<number>, qo: number,
    sole: ArrayLike<number>, so: number,
    footRot: ArrayLike<number>, fo: number,
    kneeDir: ArrayLike<number>, ko: number,
    pose: PoseArray,
    clamp?: boolean,
    maxExtension?: number,
  ): LegIkResult;
  /** World hip joint centre for a pelvis pose (into out at oo). */
  hipWorld(pelvisPos: ArrayLike<number>, po: number, pelvisRot: ArrayLike<number>, qo: number, out: Float64Array, oo: number): void;
}

function shapeBottom(rig: RigInfo, part: number): number {
  const s = rig.def.parts[part]!.shape;
  switch (s.kind) {
    case 'box': return s.halfExtents[1];
    case 'capsule': return s.halfHeight + s.radius;
    case 'sphere': return s.radius;
    default: return 0;
  }
}

/** Rotate v by unit quaternion q (both flat arrays) into out (out may alias v). */
function rot(q: ArrayLike<number>, qo: number, v: ArrayLike<number>, vo: number, out: Float64Array, oo: number): void {
  const vx = v[vo]!, vy = v[vo + 1]!, vz = v[vo + 2]!;
  const x = q[qo]!, y = q[qo + 1]!, z = q[qo + 2]!, w = q[qo + 3]!;
  const tx = 2 * (y * vz - z * vy), ty = 2 * (z * vx - x * vz), tz = 2 * (x * vy - y * vx);
  out[oo] = vx + w * tx + (y * tz - z * ty);
  out[oo + 1] = vy + w * ty + (z * tx - x * tz);
  out[oo + 2] = vz + w * tz + (x * ty - y * tx);
}

export function createLegIk(rig: RigInfo, side: 'l' | 'r'): LegIk {
  const hipJ = rig.jointIndex(`hip_${side}`);
  const kneeJ = rig.jointIndex(`knee_${side}`);
  const ankleJ = rig.jointIndex(`ankle_${side}`);
  if (hipJ < 0 || kneeJ < 0 || ankleJ < 0) throw new Error(`createLegIk: rig has no hip/knee/ankle_${side}`);
  const thigh = rig.jointChild[hipJ]!, shin = rig.jointChild[kneeJ]!, foot = rig.jointChild[ankleJ]!;
  const pelvis = rig.partParent[thigh]!;
  if (rig.partParent[shin] !== thigh || rig.partParent[foot] !== shin) throw new Error('createLegIk: unexpected leg topology');
  const anchor = (j: number): [number, number, number] => {
    const jd = rig.def.parts[rig.jointChild[j]!]!.joint!;
    return [jd.anchor[0], jd.anchor[1], jd.anchor[2]];
  };
  const hip0 = anchor(hipJ), knee0 = anchor(kneeJ), ankle0 = anchor(ankleJ);
  const rp = rig.partRestPosition, rr = rig.partRestRotation;
  const P0 = [rp[3 * pelvis]!, rp[3 * pelvis + 1]!, rp[3 * pelvis + 2]!];
  // rest rotations
  const Rp0 = Float64Array.from(rr.subarray(4 * pelvis, 4 * pelvis + 4));
  const Rf0 = Float64Array.from(rr.subarray(4 * foot, 4 * foot + 4));
  const Rp0inv = new Float64Array(4); conjInto(Rp0inv, 0, Rp0, 0);
  const Rf0inv = new Float64Array(4); conjInto(Rf0inv, 0, Rf0, 0);
  // hip offset in the pelvis body frame (Rp0⁻¹ (hip0 − P0))
  const hipOffset = new Float64Array(3);
  rot(Rp0inv, 0, [hip0[0] - P0[0]!, hip0[1] - P0[1]!, hip0[2] - P0[2]!], 0, hipOffset, 0);
  // sole centre at rest (world) and relative to the ankle, in the foot body frame
  const fp = [rp[3 * foot]!, rp[3 * foot + 1]!, rp[3 * foot + 2]!];
  const bottom = new Float64Array(3);
  rot(Rf0, 0, [0, -shapeBottom(rig, foot), 0], 0, bottom, 0);
  const sole0 = [fp[0]! + bottom[0]!, fp[1]! + bottom[1]!, fp[2]! + bottom[2]!];
  const soleOffsetWorld0 = [sole0[0]! - ankle0[0], sole0[1]! - ankle0[1], sole0[2]! - ankle0[2]];
  const soleLocal = new Float64Array(3); // in the foot body frame
  rot(Rf0inv, 0, soleOffsetWorld0, 0, soleLocal, 0);
  const L1 = hypot3(knee0[0] - hip0[0], knee0[1] - hip0[1], knee0[2] - hip0[2]);
  const L2 = hypot3(ankle0[0] - knee0[0], ankle0[1] - knee0[1], ankle0[2] - knee0[2]);
  // rest segment frames (y = up along the segment, z ≈ forward, x = hinge axis)
  const Bt0 = new Float64Array(9), Bs0 = new Float64Array(9);
  frameFromYZ([hip0[0] - knee0[0], hip0[1] - knee0[1], hip0[2] - knee0[2]], 0, [0, 0, 1], 0, Bt0);
  frameFromXY(Bt0, 0, [knee0[0] - ankle0[0], knee0[1] - ankle0[1], knee0[2] - ankle0[2]], 0, Bs0);
  // the knee hinge axis must be the thigh frame's x axis
  const kneeAxis = new Float64Array(3);
  const kneeMin = new Float64Array(2); // [min, max] (rad)
  {
    const kd = rig.def.parts[shin]!.joint!;
    if (kd.type !== 'hinge') throw new Error('createLegIk: knee must be a hinge');
    const ax = kd.axis;
    const al = hypot3(ax[0], ax[1], ax[2]);
    const dot = (ax[0] * Bt0[0]! + ax[1] * Bt0[1]! + ax[2] * Bt0[2]!) / al;
    if (Math.abs(dot) < 0.99) throw new Error('createLegIk: knee hinge axis is not perpendicular to the sagittal leg plane');
    kneeAxis[0] = ax[0] / al; kneeAxis[1] = ax[1] / al; kneeAxis[2] = ax[2] / al;
    kneeMin[0] = (kd.range[0] * Math.PI) / 180;
    kneeMin[1] = (kd.range[1] * Math.PI) / 180;
  }

  // scratch
  const H = new Float64Array(3), A = new Float64Array(3), K = new Float64Array(3), Ar = new Float64Array(3);
  const tmp = new Float64Array(3), vy = new Float64Array(3), vz = new Float64Array(3);
  const Bt = new Float64Array(9), Bs = new Float64Array(9), Mt = new Float64Array(9), Ms = new Float64Array(9);
  const Mtmp = new Float64Array(9), Rf = new Float64Array(9), Ma = new Float64Array(9);
  const qa = new Float64Array(4), qb = new Float64Array(4), qc = new Float64Array(4);
  const two: TwoBoneResult = { distance: 0, shortfall: 0, interior: Math.PI };
  const result: LegIkResult = { shortfall: 0, kneeFlexion: 0, hipCorrection: 0, kneeCorrection: 0, ankleCorrection: 0 };

  const ik: LegIk = {
    side, hipJoint: hipJ, kneeJoint: kneeJ, ankleJoint: ankleJ,
    thighLength: L1, shinLength: L2,
    hipOffset, soleOffset: soleLocal,
    hip: H, knee: K, ankle: Ar, result,

    hipWorld(pelvisPos, po, pelvisRot, qo, out, oo) {
      rot(pelvisRot, qo, hipOffset, 0, out, oo);
      out[oo] = out[oo]! + pelvisPos[po]!;
      out[oo + 1] = out[oo + 1]! + pelvisPos[po + 1]!;
      out[oo + 2] = out[oo + 2]! + pelvisPos[po + 2]!;
    },

    solve(pelvisPos, po, pelvisRot, qo, sole, so, footRot, fo, kneeDir, ko, pose, clamp = true, maxExtension = 0.999) {
      // hip joint centre (world)
      ik.hipWorld(pelvisPos, po, pelvisRot, qo, H, 0);
      // ankle target: sole − R_foot · soleLocal
      rot(footRot, fo, soleLocal, 0, tmp, 0);
      A[0] = sole[so]! - tmp[0]!; A[1] = sole[so + 1]! - tmp[1]!; A[2] = sole[so + 2]! - tmp[2]!;
      solveTwoBone(H, 0, A, 0, L1, L2, kneeDir, ko, K, 0, Ar, 0, maxExtension, two);
      result.shortfall = two.shortfall;
      result.kneeFlexion = Math.PI - two.interior;
      // thigh frame: y from knee to hip, z toward the knee bulge (= kneeDir ⊥ thigh)
      vy[0] = H[0]! - K[0]!; vy[1] = H[1]! - K[1]!; vy[2] = H[2]! - K[2]!;
      // bulge direction: knee relative to the hip→ankle line
      let bx = kneeDir[ko]!, by = kneeDir[ko + 1]!, bz = kneeDir[ko + 2]!;
      if (result.kneeFlexion > 1e-4) {
        // exact bulge from the solution (K minus its projection on H→A)
        const dx = Ar[0]! - H[0]!, dy = Ar[1]! - H[1]!, dz = Ar[2]! - H[2]!;
        const dl2 = dx * dx + dy * dy + dz * dz;
        const t = ((K[0]! - H[0]!) * dx + (K[1]! - H[1]!) * dy + (K[2]! - H[2]!) * dz) / dl2;
        bx = K[0]! - H[0]! - t * dx; by = K[1]! - H[1]! - t * dy; bz = K[2]! - H[2]! - t * dz;
      }
      vz[0] = bx; vz[1] = by; vz[2] = bz;
      frameFromYZ(vy, 0, vz, 0, Bt);
      vy[0] = K[0]! - Ar[0]!; vy[1] = K[1]! - Ar[1]!; vy[2] = K[2]! - Ar[2]!;
      frameFromXY(Bt, 0, vy, 0, Bs);
      // M = B · B0ᵀ (maps rest-pose world vectors to the solved pose)
      for (let r = 0; r < 3; r++) {
        for (let c = 0; c < 3; c++) {
          Mt[c * 3 + r] = Bt[r]! * Bt0[c]! + Bt[3 + r]! * Bt0[3 + c]! + Bt[6 + r]! * Bt0[6 + c]!;
          Ms[c * 3 + r] = Bs[r]! * Bs0[c]! + Bs[3 + r]! * Bs0[3 + c]! + Bs[6 + r]! * Bs0[6 + c]!;
        }
      }
      // D_hip = Rp0 · R_pel⁻¹ · Mt
      quatFromMatrix(Mt, qa, 0);
      conjInto(qb, 0, pelvisRot, qo);
      mulInto(qc, 0, qb, 0, qa, 0);
      mulInto(qc, 0, Rp0, 0, qc, 0);
      const oh = 4 * hipJ;
      pose[oh] = qc[0]!; pose[oh + 1] = qc[1]!; pose[oh + 2] = qc[2]!; pose[oh + 3] = qc[3]!;
      // D_knee = Mtᵀ · Ms
      mat3MulTN(Mt, Ms, Mtmp);
      quatFromMatrix(Mtmp, qa, 0);
      const ok = 4 * kneeJ;
      pose[ok] = qa[0]!; pose[ok + 1] = qa[1]!; pose[ok + 2] = qa[2]!; pose[ok + 3] = qa[3]!;
      // D_ankle = Msᵀ · R_foot · Rf0⁻¹
      mulInto(qb, 0, footRot, fo, Rf0inv, 0);
      matrixFromQuat(qb, 0, Rf);
      mat3MulTN(Ms, Rf, Ma);
      quatFromMatrix(Ma, qa, 0);
      const oa = 4 * ankleJ;
      pose[oa] = qa[0]!; pose[oa + 1] = qa[1]!; pose[oa + 2] = qa[2]!; pose[oa + 3] = qa[3]!;
      if (clamp) {
        result.hipCorrection = clampJointToLimits(rig, pose, hipJ);
        // hinge: clamp the angle about the axis here (the generic clamp always returns a fresh double)
        const kp = pose[ok]! * kneeAxis[0]! + pose[ok + 1]! * kneeAxis[1]! + pose[ok + 2]! * kneeAxis[2]!;
        const ka = 2 * Math.atan2(kp, pose[ok + 3]!);
        const kc = ka < kneeMin[0]! ? kneeMin[0]! : ka > kneeMin[1]! ? kneeMin[1]! : ka;
        const hs = Math.sin(kc / 2);
        pose[ok] = kneeAxis[0]! * hs; pose[ok + 1] = kneeAxis[1]! * hs; pose[ok + 2] = kneeAxis[2]! * hs; pose[ok + 3] = Math.cos(kc / 2);
        result.kneeCorrection = kc === ka ? 0 : Math.abs(kc - ka);
        result.ankleCorrection = clampJointToLimits(rig, pose, ankleJ);
      } else {
        result.hipCorrection = 0; result.kneeCorrection = 0; result.ankleCorrection = 0;
      }
      return result;
    },
  };
  return ik;
}

/**
 * World rotation (quaternion at out[o]) of a foot body whose sole lies on a
 * plane with normal normal[no..] and whose forward axis points as close as
 * possible to forward[fo..]. Assumes the foot's rest
 * rotation is identity (true for the standard humanoid); for other rigs multiply
 * by the rest rotation.
 */
export function footRotation(
  normal: ArrayLike<number>, no: number, forward: ArrayLike<number>, fo: number, scratch: Float64Array, out: Float64Array | Float32Array, o: number,
): void {
  frameFromYZ(normal, no, forward, fo, scratch);
  quatFromMatrix(scratch, out, o);
}
