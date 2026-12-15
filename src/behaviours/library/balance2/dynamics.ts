/**
 * Small rigid-body helper layer for feed-forward (virtual model) control with
 * internal joint torques. Allocation-free after creation.
 *
 *  - `BodyKinematics`: reads part states (STATE_STRIDE layout) and computes, per
 *    part, the mass and centre of mass of its subtree (the part and everything
 *    distal to it) and, per joint, the world position of the joint centre.
 *  - `JointTorques`: accumulates desired joint torques (world N·m, "applied to the
 *    child part"), clamps each joint to its own limit and emits them as
 *    momentum-conserving torque PAIRS: +τ on the child, −τ on the parent. Per part
 *    the pairs are summed first, so one assist entry per part is used.
 *  - Gravity compensation of a joint: τ = (c_sub − p_j) × (m_sub·g·ŷ), the torque
 *    that holds the child's subtree static against gravity.
 *  - Jacobian transpose of a world force F at a world point x along a chain: for a
 *    revolute (ball) joint at p_j, τ_j = (x − p_j) × F. For a chain whose ground
 *    end is fixed (a stance leg: foot → pelvis), the joints act on their PARENT
 *    side, so the torque on the child is −(x − p_j) × F (sign = −1).
 */
import { STATE_STRIDE, GRAVITY } from '../../../core/types.js';
import type { RigInfo } from '../../../rig/types.js';
import type { AssistBuffer } from '../../types.js';
import { spineSplitOf } from '../../../rig/variants.js';

const S = STATE_STRIDE;

export interface BodyKinematics {
  /** Subtree mass per part (kg); constant. */
  readonly subMass: Float64Array;
  /** Subtree centre of mass per part (world, 3 per part); refreshed by `update`. */
  readonly subCom: Float64Array;
  /** Joint centre per joint (world, 3 per joint); refreshed by `update`. */
  readonly jointPos: Float64Array;
  /** Whole-body centre of mass (world). */
  readonly com: Float64Array;
  readonly totalMass: number;
  update(states: ArrayLike<number>): void;
}

export function createBodyKinematics(rig: RigInfo): BodyKinematics {
  const P = rig.partCount, J = rig.jointCount;
  const subMass = new Float64Array(P);
  for (let p = 0; p < P; p++) subMass[p] = rig.partMass[p]!;
  // parents precede children: accumulate from the leaves
  for (let p = P - 1; p > 0; p--) {
    const par = rig.partParent[p]!;
    if (par >= 0) subMass[par] = subMass[par]! + subMass[p]!;
  }
  // joint anchor in the child's body frame
  const anchorLocal = new Float64Array(J * 3);
  for (let j = 0; j < J; j++) {
    const c = rig.jointChild[j]!;
    const a = rig.def.parts[c]!.joint!.anchor;
    const dx = a[0] - rig.partRestPosition[3 * c]!, dy = a[1] - rig.partRestPosition[3 * c + 1]!, dz = a[2] - rig.partRestPosition[3 * c + 2]!;
    const qx = -rig.partRestRotation[4 * c]!, qy = -rig.partRestRotation[4 * c + 1]!, qz = -rig.partRestRotation[4 * c + 2]!, qw = rig.partRestRotation[4 * c + 3]!;
    rotate(qx, qy, qz, qw, dx, dy, dz, anchorLocal, 3 * j);
  }
  const subCom = new Float64Array(P * 3);
  const jointPos = new Float64Array(J * 3);
  const com = new Float64Array(3);
  const totalMass = subMass[0]!;
  return {
    subMass, subCom, jointPos, com, totalMass,
    update(st) {
      for (let p = 0; p < P; p++) {
        const m = rig.partMass[p]!, o = p * S;
        subCom[3 * p] = m * st[o]!; subCom[3 * p + 1] = m * st[o + 1]!; subCom[3 * p + 2] = m * st[o + 2]!;
      }
      for (let p = P - 1; p > 0; p--) {
        const par = rig.partParent[p]!;
        if (par < 0) continue;
        subCom[3 * par] = subCom[3 * par]! + subCom[3 * p]!;
        subCom[3 * par + 1] = subCom[3 * par + 1]! + subCom[3 * p + 1]!;
        subCom[3 * par + 2] = subCom[3 * par + 2]! + subCom[3 * p + 2]!;
      }
      for (let p = 0; p < P; p++) {
        const im = 1 / subMass[p]!;
        subCom[3 * p] = subCom[3 * p]! * im; subCom[3 * p + 1] = subCom[3 * p + 1]! * im; subCom[3 * p + 2] = subCom[3 * p + 2]! * im;
      }
      com[0] = subCom[0]!; com[1] = subCom[1]!; com[2] = subCom[2]!;
      for (let j = 0; j < J; j++) {
        const c = rig.jointChild[j]!, o = c * S;
        // (rotate() written out: nine doubles passed to a call V8 does not inline are boxed, ~J x 7 heap numbers per update)
        const x = st[o + 3]!, y = st[o + 4]!, z = st[o + 5]!, w = st[o + 6]!;
        const vx = anchorLocal[3 * j]!, vy = anchorLocal[3 * j + 1]!, vz = anchorLocal[3 * j + 2]!;
        const tx = 2 * (y * vz - z * vy), ty = 2 * (z * vx - x * vz), tz = 2 * (x * vy - y * vx);
        jointPos[3 * j] = vx + w * tx + (y * tz - z * ty) + st[o]!;
        jointPos[3 * j + 1] = vy + w * ty + (z * tx - x * tz) + st[o + 1]!;
        jointPos[3 * j + 2] = vz + w * tz + (x * ty - y * tx) + st[o + 2]!;
      }
    },
  };
}

/** Rotate (vx, vy, vz) by unit quaternion (x, y, z, w) into out[o..o+2]. */
export function rotate(x: number, y: number, z: number, w: number, vx: number, vy: number, vz: number, out: Float64Array, o: number): void {
  const tx = 2 * (y * vz - z * vy), ty = 2 * (z * vx - x * vz), tz = 2 * (x * vy - y * vx);
  out[o] = vx + w * tx + (y * tz - z * ty);
  out[o + 1] = vy + w * ty + (z * tx - x * tz);
  out[o + 2] = vz + w * tz + (x * ty - y * tx);
}

export interface JointTorques {
  /** Desired torque per joint on its child part (world N·m, 3 per joint). */
  readonly joint: Float64Array;
  /** Net torque per part after pairing (world N·m, 3 per part), valid after `emit`. */
  readonly part: Float64Array;
  /** Largest per-joint clamp ratio of the last emit (1 = nothing clamped). */
  lastClamp: number;
  clear(): void;
  add(j: number, x: number, y: number, z: number): void;
  /** τ_j += sign · (x − p_j) × F for every joint in `chain`. */
  addForceAt(kin: BodyKinematics, chain: Int32Array, sign: number, px: number, py: number, pz: number, fx: number, fy: number, fz: number): void;
  /** Gravity compensation of joint j's child subtree (scaled). */
  addGravity(kin: BodyKinematics, j: number, scale: number): void;
  /**
   * Hot-path forms (allocation-free: V8 boxes doubles passed to calls it does not inline):
   * `arg` = [px, py, pz, fx, fy, fz] for addForceArg; `gravityScale` for addGravityS; `gScale[0]` for addGravityA (the scale in an
   * array: a double stored in an object field can be boxed on every store).
   */
  readonly arg: Float64Array;
  gravityScale: number;
  readonly gScale: Float64Array;
  addForceArg(kin: BodyKinematics, chain: Int32Array, sign: number): void;
  addGravityS(kin: BodyKinematics, j: number): void;
  addGravityA(kin: BodyKinematics, j: number): void;
  /**
   * Clamp each joint's torque norm to `limit[j]`, pair the torques (+τ child, −τ parent),
   * sum per part and write one `addTorque` per part with a non-negligible torque.
   * Returns the number of assist entries written.
   */
  emit(assists: AssistBuffer, limit: Float64Array): number;
}

export function createJointTorques(rig: RigInfo): JointTorques {
  const J = rig.jointCount, P = rig.partCount;
  const joint = new Float64Array(J * 3);
  const part = new Float64Array(P * 3);
  const vec: [number, number, number] = [0, 0, 0];
  const arg = new Float64Array(6);
  const gScale = Float64Array.of(0.5);
  // split spine: the follower joint of each split spine pair (-1 elsewhere); null on a rig without the split
  const split = spineSplitOf(rig.def);
  let follower: Int32Array | null = null;
  if (split) {
    follower = new Int32Array(J).fill(-1);
    for (const p of split.pairs) follower[rig.jointIndex(p.leader)] = rig.jointIndex(p.follower);
  }
  const gravityAtS = (kin: BodyKinematics, j: number): void => {
    const c = rig.jointChild[j]!;
    const f = kin.subMass[c]! * GRAVITY * t.gravityScale;
    const rx = kin.subCom[3 * c]! - kin.jointPos[3 * j]!, rz = kin.subCom[3 * c + 2]! - kin.jointPos[3 * j + 2]!;
    joint[3 * j] = joint[3 * j]! - rz * f;
    joint[3 * j + 2] = joint[3 * j + 2]! + rx * f;
  };
  const gravityAtA = (kin: BodyKinematics, j: number): void => {
    const c = rig.jointChild[j]!;
    const f = kin.subMass[c]! * GRAVITY * gScale[0]!;
    const rx = kin.subCom[3 * c]! - kin.jointPos[3 * j]!, rz = kin.subCom[3 * c + 2]! - kin.jointPos[3 * j + 2]!;
    joint[3 * j] = joint[3 * j]! - rz * f;
    joint[3 * j + 2] = joint[3 * j + 2]! + rx * f;
  };
  const t: JointTorques = {
    joint, part, lastClamp: 1, arg, gravityScale: 0.5, gScale,
    clear() { joint.fill(0); },
    add(j, x, y, z) {
      joint[3 * j] = joint[3 * j]! + x; joint[3 * j + 1] = joint[3 * j + 1]! + y; joint[3 * j + 2] = joint[3 * j + 2]! + z;
    },
    addForceAt(kin, chain, sign, px, py, pz, fx, fy, fz) {
      arg[0] = px; arg[1] = py; arg[2] = pz; arg[3] = fx; arg[4] = fy; arg[5] = fz;
      t.addForceArg(kin, chain, sign);
    },
    addForceArg(kin, chain, sign) {
      const px = arg[0]!, py = arg[1]!, pz = arg[2]!, fx = arg[3]!, fy = arg[4]!, fz = arg[5]!;
      const jp = kin.jointPos;
      for (let i = 0; i < chain.length; i++) {
        const j = chain[i]!;
        const rx = px - jp[3 * j]!, ry = py - jp[3 * j + 1]!, rz = pz - jp[3 * j + 2]!;
        joint[3 * j] = joint[3 * j]! + sign * (ry * fz - rz * fy);
        joint[3 * j + 1] = joint[3 * j + 1]! + sign * (rz * fx - rx * fz);
        joint[3 * j + 2] = joint[3 * j + 2]! + sign * (rx * fy - ry * fx);
      }
    },
    addGravity(kin, j, scale) {
      t.gravityScale = scale;
      t.addGravityS(kin, j);
    },
    addGravityS(kin, j) {
      const c = rig.jointChild[j]!;
      const f = kin.subMass[c]! * GRAVITY * t.gravityScale;
      const rx = kin.subCom[3 * c]! - kin.jointPos[3 * j]!, rz = kin.subCom[3 * c + 2]! - kin.jointPos[3 * j + 2]!;
      // r × (0, f, 0) = (−rz f, 0, rx f)
      joint[3 * j] = joint[3 * j]! - rz * f;
      joint[3 * j + 2] = joint[3 * j + 2]! + rx * f;
      // a gravity term "at the lumbar / thoracic joint" also holds the follower joint of the split pair
      if (follower !== null && follower[j]! >= 0) gravityAtS(kin, follower[j]!);
    },
    addGravityA(kin, j) {
      const c = rig.jointChild[j]!;
      const f = kin.subMass[c]! * GRAVITY * gScale[0]!;
      const rx = kin.subCom[3 * c]! - kin.jointPos[3 * j]!, rz = kin.subCom[3 * c + 2]! - kin.jointPos[3 * j + 2]!;
      joint[3 * j] = joint[3 * j]! - rz * f;
      joint[3 * j + 2] = joint[3 * j + 2]! + rx * f;
      if (follower !== null && follower[j]! >= 0) gravityAtA(kin, follower[j]!);
    },
    emit(assists, limit) {
      part.fill(0);
      let worst = 1;
      for (let j = 0; j < J; j++) {
        let x = joint[3 * j]!, y = joint[3 * j + 1]!, z = joint[3 * j + 2]!;
        const n = Math.sqrt(x * x + y * y + z * z);
        if (!(n > 1e-9)) continue;
        const lim = limit[j]!;
        if (n > lim) {
          const s = lim > 0 ? lim / n : 0;
          if (n / Math.max(lim, 1e-9) > worst) worst = n / Math.max(lim, 1e-9);
          x *= s; y *= s; z *= s;
          joint[3 * j] = x; joint[3 * j + 1] = y; joint[3 * j + 2] = z;
        }
        const c = rig.jointChild[j]!, p = rig.partParent[c]!;
        part[3 * c] = part[3 * c]! + x; part[3 * c + 1] = part[3 * c + 1]! + y; part[3 * c + 2] = part[3 * c + 2]! + z;
        part[3 * p] = part[3 * p]! - x; part[3 * p + 1] = part[3 * p + 1]! - y; part[3 * p + 2] = part[3 * p + 2]! - z;
      }
      t.lastClamp = worst;
      let written = 0;
      for (let p = 0; p < P; p++) {
        const x = part[3 * p]!, y = part[3 * p + 1]!, z = part[3 * p + 2]!;
        if (Math.abs(x) + Math.abs(y) + Math.abs(z) < 1e-6) continue;
        vec[0] = x; vec[1] = y; vec[2] = z;
        assists.addTorque(p, vec);
        written++;
      }
      return written;
    },
  };
  return t;
}
