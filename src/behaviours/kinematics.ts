/**
 * Forward kinematics for a pose (planning and tests; no physics).
 */
import { POSE_STRIDE } from '../core/types.js';
import type { PoseArray, RigInfo } from '../rig/types.js';
import { conjInto, mulInto, normalizeAt, rotateInto } from './quat.js';
import { rigCache } from './rigCache.js';

const M = new Float64Array(4);
const T = new Float64Array(4);
const V = new Float64Array(3);
const W = new Float64Array(3);

/**
 * World position + orientation of every part for `pose`, given the root
 * part's (pelvis's) world position (its centre of mass) and world rotation.
 * With the pose convention R_child = R_parent · Rp0⁻¹ · D_j · Rc0, the child's
 * position is anchor_world + R_parent · Rp0⁻¹ · D_j · (c0 − anchor0), where
 * anchor_world = p_parent + R_parent · Rp0⁻¹ · (anchor0 − p0_parent).
 *
 * Output: POSE_STRIDE (7) floats per part in part order: px, py, pz, qx, qy, qz, qw
 * (`stride` > 7 leaves the extra floats untouched, e.g. STATE_STRIDE buffers).
 * Rest pose + root at its rest position/rotation reproduces rig.partRestPosition /
 * partRestRotation. Allocation-free (computes in a cached Float64 buffer).
 */
export function forwardKinematics(
  rig: RigInfo,
  pose: PoseArray,
  rootPosition: ArrayLike<number>,
  rootRotation: ArrayLike<number>,
  outStates: Float32Array | Float64Array,
  stride: number = POSE_STRIDE,
): void {
  const c = rigCache(rig);
  if (pose.length !== c.J * 4) throw new RangeError(`forwardKinematics: pose length ${pose.length}, expected ${c.J * 4}`);
  if (stride < POSE_STRIDE) throw new RangeError(`forwardKinematics: stride must be >= ${POSE_STRIDE}`);
  if (outStates.length < c.P * stride) throw new RangeError(`forwardKinematics: outStates needs ${c.P * stride} floats`);
  const S = c.scratchStates; // 7 per part, float64
  const rp = rig.partRestPosition, rr = rig.partRestRotation;
  for (let i = 0; i < c.P; i++) {
    const s = 7 * i;
    const parent = rig.partParent[i]!;
    if (parent < 0) {
      S[s] = rootPosition[0]!; S[s + 1] = rootPosition[1]!; S[s + 2] = rootPosition[2]!;
      S[s + 3] = rootRotation[0]!; S[s + 4] = rootRotation[1]!; S[s + 5] = rootRotation[2]!; S[s + 6] = rootRotation[3]!;
      normalizeAt(S, s + 3);
    } else {
      const j = rig.partJoint[i]!;
      const ps = 7 * parent;
      // M = R_parent · Rp0⁻¹
      conjInto(T, 0, rr, 4 * parent);
      mulInto(M, 0, S, ps + 3, T, 0);
      // V = (anchor0 − p0_parent) + D · (c0 − anchor0)
      const ax = c.anchor[3 * j]!, ay = c.anchor[3 * j + 1]!, az = c.anchor[3 * j + 2]!;
      W[0] = rp[3 * i]! - ax; W[1] = rp[3 * i + 1]! - ay; W[2] = rp[3 * i + 2]! - az;
      T[0] = pose[4 * j]!; T[1] = pose[4 * j + 1]!; T[2] = pose[4 * j + 2]!; T[3] = pose[4 * j + 3]!;
      normalizeAt(T, 0);
      // split-spine rig: each joint of a leader/follower pair turns by half of D_leader · D_follower (muscles splitSpine)
      const lj = c.splitFollower[j]! >= 0 ? j : c.splitLeader[j]!;
      if (lj >= 0) pairHalf(pose, lj, c.splitFollower[lj]!, T);
      rotateInto(W, 0, T, 0, W, 0);
      V[0] = ax - rp[3 * parent]! + W[0]!;
      V[1] = ay - rp[3 * parent + 1]! + W[1]!;
      V[2] = az - rp[3 * parent + 2]! + W[2]!;
      rotateInto(V, 0, M, 0, V, 0);
      S[s] = S[ps]! + V[0]!; S[s + 1] = S[ps + 1]! + V[1]!; S[s + 2] = S[ps + 2]! + V[2]!;
      // R_child = M · D · Rc0
      mulInto(M, 0, M, 0, T, 0);
      mulInto(S, s + 3, M, 0, rr, 4 * i);
      normalizeAt(S, s + 3);
    }
    const o = stride * i;
    for (let k = 0; k < 7; k++) outStates[o + k] = S[s + k]!;
  }
}

/** T = sqrt(D_l · D_f) (normalised, w ≥ 0): the rotation each joint of a split pair is driven to. Allocation-free. */
function pairHalf(pose: PoseArray, l: number, f: number, out: Float64Array): void {
  const a = 4 * l, b = 4 * f;
  const ax = pose[a]!, ay = pose[a + 1]!, az = pose[a + 2]!, aw = pose[a + 3]!;
  const bx = pose[b]!, by = pose[b + 1]!, bz = pose[b + 2]!, bw = pose[b + 3]!;
  let x = aw * bx + ax * bw + ay * bz - az * by;
  let y = aw * by - ax * bz + ay * bw + az * bx;
  let z = aw * bz + ax * by - ay * bx + az * bw;
  let w = aw * bw - ax * bx - ay * by - az * bz;
  const n = Math.sqrt(x * x + y * y + z * z + w * w);
  if (n > 1e-9) { x /= n; y /= n; z /= n; w /= n; } else { x = 0; y = 0; z = 0; w = 1; }
  if (w < 0) { x = -x; y = -y; z = -z; w = -w; }
  const m = Math.sqrt(x * x + y * y + z * z + (1 + w) * (1 + w));
  out[0] = x / m; out[1] = y / m; out[2] = z / m; out[3] = (1 + w) / m;
}

/**
 * World position of joint `joint`'s centre from part states (e.g. the output of
 * forwardKinematics, or sensors.states with STATE_STRIDE), using the child
 * part's transform: anchor = p_child + R_child · Rc0⁻¹ · (anchor0 − c0).
 * Writes xyz into `out` and returns it. Allocation-free.
 */
export function jointWorldPosition<O extends Float64Array | Float32Array | number[]>(
  rig: RigInfo,
  states: ArrayLike<number>,
  joint: number,
  out: O,
  stride: number = POSE_STRIDE,
): O {
  const c = rigCache(rig);
  if (!(joint >= 0 && joint < c.J)) throw new RangeError(`joint index ${joint} out of range`);
  const i = rig.jointChild[joint]!;
  const s = stride * i;
  conjInto(T, 0, rig.partRestRotation, 4 * i);
  M[0] = states[s + 3]!; M[1] = states[s + 4]!; M[2] = states[s + 5]!; M[3] = states[s + 6]!;
  mulInto(M, 0, M, 0, T, 0);
  const rp = rig.partRestPosition;
  V[0] = c.anchor[3 * joint]! - rp[3 * i]!;
  V[1] = c.anchor[3 * joint + 1]! - rp[3 * i + 1]!;
  V[2] = c.anchor[3 * joint + 2]! - rp[3 * i + 2]!;
  rotateInto(V, 0, M, 0, V, 0);
  out[0] = states[s]! + V[0]!;
  out[1] = states[s + 1]! + V[1]!;
  out[2] = states[s + 2]! + V[2]!;
  return out;
}
