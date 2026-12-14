/**
 * Small allocation-free quaternion / 4x4 helpers for the skeleton mapping (column-major matrices, as Three.js,
 * quaternions xyzw). Kept local so the mapping layer has no engine dependency.
 */
export type Buf = Float64Array | Float32Array | number[];

export function qMul(a: Buf, ao: number, b: Buf, bo: number, out: Buf, o: number): void {
  const ax = a[ao]!, ay = a[ao + 1]!, az = a[ao + 2]!, aw = a[ao + 3]!;
  const bx = b[bo]!, by = b[bo + 1]!, bz = b[bo + 2]!, bw = b[bo + 3]!;
  out[o] = aw * bx + ax * bw + ay * bz - az * by;
  out[o + 1] = aw * by - ax * bz + ay * bw + az * bx;
  out[o + 2] = aw * bz + ax * by - ay * bx + az * bw;
  out[o + 3] = aw * bw - ax * bx - ay * by - az * bz;
}

/** out = a * conj(b) */
export function qMulConj(a: Buf, ao: number, b: Buf, bo: number, out: Buf, o: number): void {
  const ax = a[ao]!, ay = a[ao + 1]!, az = a[ao + 2]!, aw = a[ao + 3]!;
  const bx = -b[bo]!, by = -b[bo + 1]!, bz = -b[bo + 2]!, bw = b[bo + 3]!;
  out[o] = aw * bx + ax * bw + ay * bz - az * by;
  out[o + 1] = aw * by - ax * bz + ay * bw + az * bx;
  out[o + 2] = aw * bz + ax * by - ay * bx + az * bw;
  out[o + 3] = aw * bw - ax * bx - ay * by - az * bz;
}

/** out = q * v (vector rotate). */
export function qRot(q: Buf, qo: number, v: Buf, vo: number, out: Buf, o: number): void {
  const qx = q[qo]!, qy = q[qo + 1]!, qz = q[qo + 2]!, qw = q[qo + 3]!;
  const vx = v[vo]!, vy = v[vo + 1]!, vz = v[vo + 2]!;
  const tx = 2 * (qy * vz - qz * vy), ty = 2 * (qz * vx - qx * vz), tz = 2 * (qx * vy - qy * vx);
  out[o] = vx + qw * tx + (qy * tz - qz * ty);
  out[o + 1] = vy + qw * ty + (qz * tx - qx * tz);
  out[o + 2] = vz + qw * tz + (qx * ty - qy * tx);
}

export function qNormalize(q: Buf, o: number): void {
  const l = Math.hypot(q[o]!, q[o + 1]!, q[o + 2]!, q[o + 3]!) || 1;
  q[o]! /= l; q[o + 1]! /= l; q[o + 2]! /= l; q[o + 3]! /= l;
}

/** Shortest-arc rotation taking unit vector a onto unit vector b. */
export function qFromUnitVectors(a: Buf, ao: number, b: Buf, bo: number, out: Buf, o: number): void {
  const ax = a[ao]!, ay = a[ao + 1]!, az = a[ao + 2]!;
  const bx = b[bo]!, by = b[bo + 1]!, bz = b[bo + 2]!;
  let r = ax * bx + ay * by + az * bz + 1;
  let x: number, y: number, z: number;
  if (r < 1e-8) {
    r = 0;
    if (Math.abs(ax) > Math.abs(az)) { x = -ay; y = ax; z = 0; } else { x = 0; y = -az; z = ay; }
  } else {
    x = ay * bz - az * by; y = az * bx - ax * bz; z = ax * by - ay * bx;
  }
  out[o] = x; out[o + 1] = y; out[o + 2] = z; out[o + 3] = r;
  qNormalize(out, o);
}

export function qSlerp(a: Buf, ao: number, b: Buf, bo: number, t: number, out: Buf, o: number): void {
  const ax = a[ao]!, ay = a[ao + 1]!, az = a[ao + 2]!, aw = a[ao + 3]!;
  let bx = b[bo]!, by = b[bo + 1]!, bz = b[bo + 2]!, bw = b[bo + 3]!;
  let d = ax * bx + ay * by + az * bz + aw * bw;
  if (d < 0) { bx = -bx; by = -by; bz = -bz; bw = -bw; d = -d; }
  let s0 = 1 - t, s1 = t;
  if (d < 0.9995) {
    const th = Math.acos(Math.min(1, d));
    const s = Math.sin(th);
    s0 = Math.sin((1 - t) * th) / s;
    s1 = Math.sin(t * th) / s;
  }
  out[o] = s0 * ax + s1 * bx; out[o + 1] = s0 * ay + s1 * by; out[o + 2] = s0 * az + s1 * bz; out[o + 3] = s0 * aw + s1 * bw;
  qNormalize(out, o);
}

/** Column-major 4x4 from translation p and rotation q. */
export function m4Compose(p: Buf, po: number, q: Buf, qo: number, out: Buf, o: number): void {
  const x = q[qo]!, y = q[qo + 1]!, z = q[qo + 2]!, w = q[qo + 3]!;
  const x2 = x + x, y2 = y + y, z2 = z + z;
  const xx = x * x2, xy = x * y2, xz = x * z2, yy = y * y2, yz = y * z2, zz = z * z2, wx = w * x2, wy = w * y2, wz = w * z2;
  out[o] = 1 - (yy + zz); out[o + 1] = xy + wz; out[o + 2] = xz - wy; out[o + 3] = 0;
  out[o + 4] = xy - wz; out[o + 5] = 1 - (xx + zz); out[o + 6] = yz + wx; out[o + 7] = 0;
  out[o + 8] = xz + wy; out[o + 9] = yz - wx; out[o + 10] = 1 - (xx + yy); out[o + 11] = 0;
  out[o + 12] = p[po]!; out[o + 13] = p[po + 1]!; out[o + 14] = p[po + 2]!; out[o + 15] = 1;
}

/** out = a * b (column-major). out may not alias a or b. */
export function m4Mul(a: Buf, ao: number, b: Buf, bo: number, out: Buf, o: number): void {
  for (let c = 0; c < 4; c++) {
    const b0 = b[bo + c * 4]!, b1 = b[bo + c * 4 + 1]!, b2 = b[bo + c * 4 + 2]!, b3 = b[bo + c * 4 + 3]!;
    for (let r = 0; r < 4; r++) {
      out[o + c * 4 + r] = a[ao + r]! * b0 + a[ao + 4 + r]! * b1 + a[ao + 8 + r]! * b2 + a[ao + 12 + r]! * b3;
    }
  }
}

/** Inverse of a rigid (rotation + translation) matrix. */
export function m4InvertRigid(m: Buf, mo: number, out: Buf, o: number): void {
  const r00 = m[mo]!, r10 = m[mo + 1]!, r20 = m[mo + 2]!;
  const r01 = m[mo + 4]!, r11 = m[mo + 5]!, r21 = m[mo + 6]!;
  const r02 = m[mo + 8]!, r12 = m[mo + 9]!, r22 = m[mo + 10]!;
  const tx = m[mo + 12]!, ty = m[mo + 13]!, tz = m[mo + 14]!;
  out[o] = r00; out[o + 1] = r01; out[o + 2] = r02; out[o + 3] = 0;
  out[o + 4] = r10; out[o + 5] = r11; out[o + 6] = r12; out[o + 7] = 0;
  out[o + 8] = r20; out[o + 9] = r21; out[o + 10] = r22; out[o + 11] = 0;
  out[o + 12] = -(r00 * tx + r10 * ty + r20 * tz);
  out[o + 13] = -(r01 * tx + r11 * ty + r21 * tz);
  out[o + 14] = -(r02 * tx + r12 * ty + r22 * tz);
  out[o + 15] = 1;
}

export function m4Point(m: Buf, mo: number, v: Buf, vo: number, out: Buf, o: number): void {
  const x = v[vo]!, y = v[vo + 1]!, z = v[vo + 2]!;
  out[o] = m[mo]! * x + m[mo + 4]! * y + m[mo + 8]! * z + m[mo + 12]!;
  out[o + 1] = m[mo + 1]! * x + m[mo + 5]! * y + m[mo + 9]! * z + m[mo + 13]!;
  out[o + 2] = m[mo + 2]! * x + m[mo + 6]! * y + m[mo + 10]! * z + m[mo + 14]!;
}

export function m4Dir(m: Buf, mo: number, v: Buf, vo: number, out: Buf, o: number): void {
  const x = v[vo]!, y = v[vo + 1]!, z = v[vo + 2]!;
  out[o] = m[mo]! * x + m[mo + 4]! * y + m[mo + 8]! * z;
  out[o + 1] = m[mo + 1]! * x + m[mo + 5]! * y + m[mo + 9]! * z;
  out[o + 2] = m[mo + 2]! * x + m[mo + 6]! * y + m[mo + 10]! * z;
}

/** General 4x4 inverse (for imported bind matrices that may carry scale). Returns false if singular. */
export function m4Invert(m: Buf, mo: number, out: Buf, o: number): boolean {
  const a = (i: number): number => m[mo + i]!;
  const inv = new Float64Array(16);
  inv[0] = a(5) * a(10) * a(15) - a(5) * a(11) * a(14) - a(9) * a(6) * a(15) + a(9) * a(7) * a(14) + a(13) * a(6) * a(11) - a(13) * a(7) * a(10);
  inv[4] = -a(4) * a(10) * a(15) + a(4) * a(11) * a(14) + a(8) * a(6) * a(15) - a(8) * a(7) * a(14) - a(12) * a(6) * a(11) + a(12) * a(7) * a(10);
  inv[8] = a(4) * a(9) * a(15) - a(4) * a(11) * a(13) - a(8) * a(5) * a(15) + a(8) * a(7) * a(13) + a(12) * a(5) * a(11) - a(12) * a(7) * a(9);
  inv[12] = -a(4) * a(9) * a(14) + a(4) * a(10) * a(13) + a(8) * a(5) * a(14) - a(8) * a(6) * a(13) - a(12) * a(5) * a(10) + a(12) * a(6) * a(9);
  inv[1] = -a(1) * a(10) * a(15) + a(1) * a(11) * a(14) + a(9) * a(2) * a(15) - a(9) * a(3) * a(14) - a(13) * a(2) * a(11) + a(13) * a(3) * a(10);
  inv[5] = a(0) * a(10) * a(15) - a(0) * a(11) * a(14) - a(8) * a(2) * a(15) + a(8) * a(3) * a(14) + a(12) * a(2) * a(11) - a(12) * a(3) * a(10);
  inv[9] = -a(0) * a(9) * a(15) + a(0) * a(11) * a(13) + a(8) * a(1) * a(15) - a(8) * a(3) * a(13) - a(12) * a(1) * a(11) + a(12) * a(3) * a(9);
  inv[13] = a(0) * a(9) * a(14) - a(0) * a(10) * a(13) - a(8) * a(1) * a(14) + a(8) * a(2) * a(13) + a(12) * a(1) * a(10) - a(12) * a(2) * a(9);
  inv[2] = a(1) * a(6) * a(15) - a(1) * a(7) * a(14) - a(5) * a(2) * a(15) + a(5) * a(3) * a(14) + a(13) * a(2) * a(7) - a(13) * a(3) * a(6);
  inv[6] = -a(0) * a(6) * a(15) + a(0) * a(7) * a(14) + a(4) * a(2) * a(15) - a(4) * a(3) * a(14) - a(12) * a(2) * a(7) + a(12) * a(3) * a(6);
  inv[10] = a(0) * a(5) * a(15) - a(0) * a(7) * a(13) - a(4) * a(1) * a(15) + a(4) * a(3) * a(13) + a(12) * a(1) * a(7) - a(12) * a(3) * a(5);
  inv[14] = -a(0) * a(5) * a(14) + a(0) * a(6) * a(13) + a(4) * a(1) * a(14) - a(4) * a(2) * a(13) - a(12) * a(1) * a(6) + a(12) * a(2) * a(5);
  inv[3] = -a(1) * a(6) * a(11) + a(1) * a(7) * a(10) + a(5) * a(2) * a(11) - a(5) * a(3) * a(10) - a(9) * a(2) * a(7) + a(9) * a(3) * a(6);
  inv[7] = a(0) * a(6) * a(11) - a(0) * a(7) * a(10) - a(4) * a(2) * a(11) + a(4) * a(3) * a(10) + a(8) * a(2) * a(7) - a(8) * a(3) * a(6);
  inv[11] = -a(0) * a(5) * a(11) + a(0) * a(7) * a(9) + a(4) * a(1) * a(11) - a(4) * a(3) * a(9) - a(8) * a(1) * a(7) + a(8) * a(3) * a(5);
  inv[15] = a(0) * a(5) * a(10) - a(0) * a(6) * a(9) - a(4) * a(1) * a(10) + a(4) * a(2) * a(9) + a(8) * a(1) * a(6) - a(8) * a(2) * a(5);
  const det = a(0) * inv[0]! + a(1) * inv[4]! + a(2) * inv[8]! + a(3) * inv[12]!;
  if (Math.abs(det) < 1e-20) return false;
  for (let i = 0; i < 16; i++) out[o + i] = inv[i]! / det;
  return true;
}

/** Decompose an affine matrix (possibly uniformly scaled) into position, rotation and mean scale. */
export function m4Decompose(m: Buf, mo: number, pos: Buf, po: number, quat: Buf, qo: number): number {
  const sx = Math.hypot(m[mo]!, m[mo + 1]!, m[mo + 2]!);
  const sy = Math.hypot(m[mo + 4]!, m[mo + 5]!, m[mo + 6]!);
  const sz = Math.hypot(m[mo + 8]!, m[mo + 9]!, m[mo + 10]!);
  const det = m[mo]! * (m[mo + 5]! * m[mo + 10]! - m[mo + 9]! * m[mo + 6]!) - m[mo + 4]! * (m[mo + 1]! * m[mo + 10]! - m[mo + 9]! * m[mo + 2]!) + m[mo + 8]! * (m[mo + 1]! * m[mo + 6]! - m[mo + 5]! * m[mo + 2]!);
  const fx = det < 0 ? -sx : sx;
  const m11 = m[mo]! / fx, m21 = m[mo + 1]! / fx, m31 = m[mo + 2]! / fx;
  const m12 = m[mo + 4]! / sy, m22 = m[mo + 5]! / sy, m32 = m[mo + 6]! / sy;
  const m13 = m[mo + 8]! / sz, m23 = m[mo + 9]! / sz, m33 = m[mo + 10]! / sz;
  const tr = m11 + m22 + m33;
  let x: number, y: number, z: number, w: number;
  if (tr > 0) {
    const s = 0.5 / Math.sqrt(tr + 1); w = 0.25 / s; x = (m32 - m23) * s; y = (m13 - m31) * s; z = (m21 - m12) * s;
  } else if (m11 > m22 && m11 > m33) {
    const s = 2 * Math.sqrt(1 + m11 - m22 - m33); w = (m32 - m23) / s; x = 0.25 * s; y = (m12 + m21) / s; z = (m13 + m31) / s;
  } else if (m22 > m33) {
    const s = 2 * Math.sqrt(1 + m22 - m11 - m33); w = (m13 - m31) / s; x = (m12 + m21) / s; y = 0.25 * s; z = (m23 + m32) / s;
  } else {
    const s = 2 * Math.sqrt(1 + m33 - m11 - m22); w = (m21 - m12) / s; x = (m13 + m31) / s; y = (m23 + m32) / s; z = 0.25 * s;
  }
  pos[po] = m[mo + 12]!; pos[po + 1] = m[mo + 13]!; pos[po + 2] = m[mo + 14]!;
  quat[qo] = x; quat[qo + 1] = y; quat[qo + 2] = z; quat[qo + 3] = w;
  qNormalize(quat, qo);
  return (sx + sy + sz) / 3;
}
