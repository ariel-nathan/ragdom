/**
 * Body-relative coordinates. A part's "rest space" is where a world point
 * would be if the whole body were in its rest pose at the origin (heading 0)
 * and the point moved rigidly with that part: x_rest = A⁻¹·(x − X) + X0, with
 * X / X0 the part's current / rest centre of mass and A = R·R0⁻¹ its rotation
 * away from rest. Directions use A only. Part-attached offsets are given in the
 * part's rest-aligned axes (anatomical: X = left, Y = up, Z = forward at rest),
 * relative to its centre of mass: world = X + A·offset.
 *
 * `states` are part states with `stride` floats per part, position then
 * quaternion (STATE_STRIDE for sensors.states / readStates, POSE_STRIDE for
 * forwardKinematics output). All functions are allocation-free and accept
 * Float32/Float64 inputs and outputs.
 */
import { STATE_STRIDE } from '../core/types.js';
import type { RigInfo } from '../rig/types.js';
import { conjInto, mulInto, rotateInto } from './quat.js';

const Q = new Float64Array(8);
const V = new Float64Array(3);

/** Q[0..3] = A = R·R0⁻¹ of `part`. */
function loadA(rig: RigInfo, states: ArrayLike<number>, stride: number, part: number): void {
  const s = stride * part + 3;
  conjInto(Q, 4, rig.partRestRotation, 4 * part);
  mulInto(Q, 0, states, s, Q, 4);
}

function checkPart(rig: RigInfo, part: number): void {
  if (!(part >= 0 && part < rig.partCount)) throw new RangeError(`part index ${part} out of range [0, ${rig.partCount})`);
}

/** Rotation A = R·R0⁻¹ of `part` (its orientation change from rest), xyzw into out[o..o+3]. */
export function partRestRotationDelta(
  rig: RigInfo, states: ArrayLike<number>, part: number, out: Float64Array | Float32Array, o = 0, stride = STATE_STRIDE,
): void {
  checkPart(rig, part);
  loadA(rig, states, stride, part);
  out[o] = Q[0]!; out[o + 1] = Q[1]!; out[o + 2] = Q[2]!; out[o + 3] = Q[3]!;
}

/** World point → rest space of `part`. */
export function worldToPartRest(
  rig: RigInfo, states: ArrayLike<number>, part: number, world: ArrayLike<number>, out: Float64Array | Float32Array, stride = STATE_STRIDE,
): void {
  checkPart(rig, part);
  loadA(rig, states, stride, part);
  const s = stride * part;
  V[0] = world[0]! - states[s]!; V[1] = world[1]! - states[s + 1]!; V[2] = world[2]! - states[s + 2]!;
  conjInto(Q, 4, Q, 0);
  rotateInto(V, 0, Q, 4, V, 0);
  const rp = rig.partRestPosition;
  out[0] = V[0]! + rp[3 * part]!; out[1] = V[1]! + rp[3 * part + 1]!; out[2] = V[2]! + rp[3 * part + 2]!;
}

/** Rest space of `part` → world point. */
export function partRestToWorld(
  rig: RigInfo, states: ArrayLike<number>, part: number, rest: ArrayLike<number>, out: Float64Array | Float32Array, stride = STATE_STRIDE,
): void {
  checkPart(rig, part);
  loadA(rig, states, stride, part);
  const s = stride * part, rp = rig.partRestPosition;
  V[0] = rest[0]! - rp[3 * part]!; V[1] = rest[1]! - rp[3 * part + 1]!; V[2] = rest[2]! - rp[3 * part + 2]!;
  rotateInto(V, 0, Q, 0, V, 0);
  out[0] = V[0]! + states[s]!; out[1] = V[1]! + states[s + 1]!; out[2] = V[2]! + states[s + 2]!;
}

/** World direction → rest axes of `part` (rotation only). */
export function worldDirToPartRest(
  rig: RigInfo, states: ArrayLike<number>, part: number, dir: ArrayLike<number>, out: Float64Array | Float32Array, stride = STATE_STRIDE,
): void {
  checkPart(rig, part);
  loadA(rig, states, stride, part);
  conjInto(Q, 4, Q, 0);
  V[0] = dir[0]!; V[1] = dir[1]!; V[2] = dir[2]!;
  rotateInto(V, 0, Q, 4, V, 0);
  out[0] = V[0]!; out[1] = V[1]!; out[2] = V[2]!;
}

/** Rest axes of `part` → world direction. */
export function partRestDirToWorld(
  rig: RigInfo, states: ArrayLike<number>, part: number, dir: ArrayLike<number>, out: Float64Array | Float32Array, stride = STATE_STRIDE,
): void {
  checkPart(rig, part);
  loadA(rig, states, stride, part);
  V[0] = dir[0]!; V[1] = dir[1]!; V[2] = dir[2]!;
  rotateInto(V, 0, Q, 0, V, 0);
  out[0] = V[0]!; out[1] = V[1]!; out[2] = V[2]!;
}

/** World position of a point attached to `part`: centre of mass + A·offset (offset in the part's rest axes). */
export function partPointToWorld(
  rig: RigInfo, states: ArrayLike<number>, part: number, offset: ArrayLike<number>, out: Float64Array | Float32Array, stride = STATE_STRIDE,
): void {
  checkPart(rig, part);
  loadA(rig, states, stride, part);
  V[0] = offset[0]!; V[1] = offset[1]!; V[2] = offset[2]!;
  rotateInto(V, 0, Q, 0, V, 0);
  const s = stride * part;
  out[0] = V[0]! + states[s]!; out[1] = V[1]! + states[s + 1]!; out[2] = V[2]! + states[s + 2]!;
}
