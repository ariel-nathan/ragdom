/**
 * Minimal allocation-light vector / quaternion helpers (pure JS, no Jolt).
 * Quaternions are [x, y, z, w]; rotations are right-handed.
 */
export type V3 = [number, number, number];
export type Q4 = [number, number, number, number];

export const DEG = Math.PI / 180;

export const v3 = (x: number, y: number, z: number): V3 => [x, y, z];
export const vAdd = (a: readonly number[], b: readonly number[]): V3 => [a[0]! + b[0]!, a[1]! + b[1]!, a[2]! + b[2]!];
export const vSub = (a: readonly number[], b: readonly number[]): V3 => [a[0]! - b[0]!, a[1]! - b[1]!, a[2]! - b[2]!];
export const vScale = (a: readonly number[], s: number): V3 => [a[0]! * s, a[1]! * s, a[2]! * s];
export const vDot = (a: readonly number[], b: readonly number[]): number => a[0]! * b[0]! + a[1]! * b[1]! + a[2]! * b[2]!;
export const vCross = (a: readonly number[], b: readonly number[]): V3 => [
  a[1]! * b[2]! - a[2]! * b[1]!,
  a[2]! * b[0]! - a[0]! * b[2]!,
  a[0]! * b[1]! - a[1]! * b[0]!,
];
export const vLen = (a: readonly number[]): number => Math.hypot(a[0]!, a[1]!, a[2]!);
export const vNorm = (a: readonly number[]): V3 => {
  const l = vLen(a);
  return l > 0 ? vScale(a, 1 / l) : [0, 0, 0];
};
/** Mirror across the sagittal plane x = 0. */
export const vMirror = (a: readonly number[]): V3 => [-a[0]!, a[1]!, a[2]!];

export const qIdentity = (): Q4 => [0, 0, 0, 1];
export const qAxisAngle = (axis: readonly number[], angle: number): Q4 => {
  const n = vNorm(axis);
  const s = Math.sin(angle / 2);
  return [n[0] * s, n[1] * s, n[2] * s, Math.cos(angle / 2)];
};
export const qAxisAngleDeg = (axis: readonly number[], deg: number): Q4 => qAxisAngle(axis, deg * DEG);
/** Rotation vector (axis * angle, radians) to quaternion. */
export const qFromRotVec = (r: readonly number[]): Q4 => {
  const a = vLen(r);
  return a < 1e-12 ? qIdentity() : qAxisAngle(r, a);
};
export const qMul = (a: readonly number[], b: readonly number[]): Q4 => {
  const ax = a[0]!, ay = a[1]!, az = a[2]!, aw = a[3]!;
  const bx = b[0]!, by = b[1]!, bz = b[2]!, bw = b[3]!;
  return [
    aw * bx + ax * bw + ay * bz - az * by,
    aw * by - ax * bz + ay * bw + az * bx,
    aw * bz + ax * by - ay * bx + az * bw,
    aw * bw - ax * bx - ay * by - az * bz,
  ];
};
export const qConj = (q: readonly number[]): Q4 => [-q[0]!, -q[1]!, -q[2]!, q[3]!];
export const qNormalize = (q: readonly number[]): Q4 => {
  const l = Math.hypot(q[0]!, q[1]!, q[2]!, q[3]!);
  return l > 0 ? [q[0]! / l, q[1]! / l, q[2]! / l, q[3]! / l] : qIdentity();
};
export const qRotate = (q: readonly number[], v: readonly number[]): V3 => {
  // v' = q v q*
  const qx = q[0]!, qy = q[1]!, qz = q[2]!, qw = q[3]!;
  const vx = v[0]!, vy = v[1]!, vz = v[2]!;
  const tx = 2 * (qy * vz - qz * vy);
  const ty = 2 * (qz * vx - qx * vz);
  const tz = 2 * (qx * vy - qy * vx);
  return [vx + qw * tx + (qy * tz - qz * ty), vy + qw * ty + (qz * tx - qx * tz), vz + qw * tz + (qx * ty - qy * tx)];
};
/** Angle (radians, 0..PI) of the rotation taking a to b. */
export const qAngleBetween = (a: readonly number[], b: readonly number[]): number => {
  const d = Math.abs(a[0]! * b[0]! + a[1]! * b[1]! + a[2]! * b[2]! + a[3]! * b[3]!);
  return 2 * Math.acos(Math.min(1, d));
};
/** Quaternion from an orthonormal basis given as the images of the X, Y, Z axes (matrix columns). */
export const qFromBasis = (cx: readonly number[], cy: readonly number[], cz: readonly number[]): Q4 => {
  const m00 = cx[0]!, m10 = cx[1]!, m20 = cx[2]!;
  const m01 = cy[0]!, m11 = cy[1]!, m21 = cy[2]!;
  const m02 = cz[0]!, m12 = cz[1]!, m22 = cz[2]!;
  const tr = m00 + m11 + m22;
  let q: Q4;
  if (tr > 0) {
    const s = Math.sqrt(tr + 1) * 2;
    q = [(m21 - m12) / s, (m02 - m20) / s, (m10 - m01) / s, 0.25 * s];
  } else if (m00 > m11 && m00 > m22) {
    const s = Math.sqrt(1 + m00 - m11 - m22) * 2;
    q = [0.25 * s, (m01 + m10) / s, (m02 + m20) / s, (m21 - m12) / s];
  } else if (m11 > m22) {
    const s = Math.sqrt(1 + m11 - m00 - m22) * 2;
    q = [(m01 + m10) / s, 0.25 * s, (m12 + m21) / s, (m02 - m20) / s];
  } else {
    const s = Math.sqrt(1 + m22 - m00 - m11) * 2;
    q = [(m02 + m20) / s, (m12 + m21) / s, 0.25 * s, (m10 - m01) / s];
  }
  return qNormalize(q);
};
/**
 * Swing-twist decomposition about the X axis, matching Jolt's Quat::GetSwingTwist
 * (q = swing * twist; twist about X; swing has zero X component).
 */
export const qSwingTwistX = (q: readonly number[]): { swing: Q4; twist: Q4 } => {
  const x = q[0]!, w = q[3]!;
  const l = Math.hypot(x, w);
  const twist: Q4 = l > 1e-12 ? [x / l, 0, 0, w / l] : [0, 0, 0, 1];
  const swing = qMul(q, qConj(twist));
  return { swing, twist };
};
/** Signed angle of a rotation about a unit axis (twist component). */
export const qTwistAngle = (q: readonly number[], axis: readonly number[]): number => {
  const p = q[0]! * axis[0]! + q[1]! * axis[1]! + q[2]! * axis[2]!;
  let a = 2 * Math.atan2(p, q[3]!);
  if (a > Math.PI) a -= 2 * Math.PI;
  if (a < -Math.PI) a += 2 * Math.PI;
  return a;
};
