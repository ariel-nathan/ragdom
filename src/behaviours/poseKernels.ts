/**
 * Internal pose kernels shared by pose.ts and anatomy.ts (allocation-free; module
 * scratch, single-threaded). Not part of the public API.
 */
import { mulInto, normalizeAt, wrapAngle } from './quat.js';
import { KIND_HINGE, type RigCache } from './rigCache.js';

const q0 = new Float64Array(4);
const q1 = new Float64Array(4);
/** "Before" value in clampJointInternal; separate from q0/q1, which composeST uses. */
const savedQ = new Float64Array(4);
/** Violations below this (rad, ~Float32 rounding) count as inside, so clamping is idempotent and keeps authored values. */
const LIMIT_TOL = 1e-6;

export function writeAxisAngle(out: Float32Array | Float64Array, o: number, axis: Float64Array, ai: number, angle: number): void {
  const s = Math.sin(angle / 2);
  out[o] = axis[ai]! * s; out[o + 1] = axis[ai + 1]! * s; out[o + 2] = axis[ai + 2]! * s; out[o + 3] = Math.cos(angle / 2);
}

export function twistAngleAbout(q: ArrayLike<number>, o: number, axis: Float64Array, ai: number): number {
  const p = q[o]! * axis[ai]! + q[o + 1]! * axis[ai + 1]! + q[o + 2]! * axis[ai + 2]!;
  return wrapAngle(2 * Math.atan2(p, q[o + 3]!));
}

/**
 * As composeST / writeAxisAngle but reading the raw angles from a[0..2] (hinge: a[0]); avoids passing
 * doubles as call arguments, which V8 boxes when the callee is not inlined.
 */
export function writeRawArr(c: RigCache, j: number, a: Float64Array, out: Float32Array | Float64Array, o: number): void {
  const b = 3 * j;
  if (c.kind[j] === KIND_HINGE) {
    const h = a[0]! / 2, s = Math.sin(h);
    out[o] = c.axis[b]! * s; out[o + 1] = c.axis[b + 1]! * s; out[o + 2] = c.axis[b + 2]! * s; out[o + 3] = Math.cos(h);
    return;
  }
  const a1 = a[0]!, a2 = a[1]!;
  const rx = a1 * c.s1[b]! + a2 * c.s2[b]!;
  const ry = a1 * c.s1[b + 1]! + a2 * c.s2[b + 1]!;
  const rz = a1 * c.s1[b + 2]! + a2 * c.s2[b + 2]!;
  const th = Math.sqrt(rx * rx + ry * ry + rz * rz);
  let sx = 0, sy = 0, sz = 0, sw = 1;
  if (th > 1e-12) {
    const k = Math.sin(th / 2) / th;
    sx = rx * k; sy = ry * k; sz = rz * k; sw = Math.cos(th / 2);
  }
  const ht = a[2]! / 2, st = Math.sin(ht);
  const tx = c.axis[b]! * st, ty = c.axis[b + 1]! * st, tz = c.axis[b + 2]! * st, tw = Math.cos(ht);
  out[o] = sw * tx + sx * tw + sy * tz - sz * ty;
  out[o + 1] = sw * ty - sx * tz + sy * tw + sz * tx;
  out[o + 2] = sw * tz + sx * ty - sy * tx + sz * tw;
  out[o + 3] = sw * tw - sx * tx - sy * ty - sz * tz;
}

/** Raw angles of joint j at q[o] into dst (hinge: dst[0] = angle, dst[1] = dst[2] = 0; swing-twist: decomposeST). */
export function readRawArr(c: RigCache, j: number, q: ArrayLike<number>, o: number, dst: Float64Array): void {
  if (c.kind[j] === KIND_HINGE) {
    const b = 3 * j;
    const p = q[o]! * c.axis[b]! + q[o + 1]! * c.axis[b + 1]! + q[o + 2]! * c.axis[b + 2]!;
    dst[0] = wrapAngle(2 * Math.atan2(p, q[o + 3]!));
    dst[1] = 0;
    dst[2] = 0;
    return;
  }
  decomposeST(c, j, q, o, dst);
}

export function composeST(c: RigCache, j: number, a1: number, a2: number, tw: number, out: Float32Array | Float64Array, o: number): void {
  const b = 3 * j;
  const rx = a1 * c.s1[b]! + a2 * c.s2[b]!;
  const ry = a1 * c.s1[b + 1]! + a2 * c.s2[b + 1]!;
  const rz = a1 * c.s1[b + 2]! + a2 * c.s2[b + 2]!;
  const th = Math.sqrt(rx * rx + ry * ry + rz * rz);
  if (th > 1e-12) {
    const s = Math.sin(th / 2) / th;
    q0[0] = rx * s; q0[1] = ry * s; q0[2] = rz * s; q0[3] = Math.cos(th / 2);
  } else {
    q0[0] = 0; q0[1] = 0; q0[2] = 0; q0[3] = 1;
  }
  writeAxisAngle(q1, 0, c.axis, b, tw);
  mulInto(out, o, q0, 0, q1, 0);
}

/** Decompose q (at qi) into [swing1, swing2, twist] radians (see header). */
export function decomposeST(c: RigCache, j: number, q: ArrayLike<number>, qi: number, out: Float64Array): void {
  const b = 3 * j;
  const tx = c.axis[b]!, ty = c.axis[b + 1]!, tz = c.axis[b + 2]!;
  let qx = q[qi]!, qy = q[qi + 1]!, qz = q[qi + 2]!, qw = q[qi + 3]!;
  const l = Math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw);
  if (l > 1e-12) { qx /= l; qy /= l; qz /= l; qw /= l; } else { qx = 0; qy = 0; qz = 0; qw = 1; }
  const p = qx * tx + qy * ty + qz * tz;
  let tw = 0;
  let Tx = 0, Ty = 0, Tz = 0, Tw = 1;
  if (p * p + qw * qw > 1e-18) {
    tw = wrapAngle(2 * Math.atan2(p, qw));
    const s = Math.sin(tw / 2);
    Tx = tx * s; Ty = ty * s; Tz = tz * s; Tw = Math.cos(tw / 2);
  }
  // S = q · T⁻¹
  const ix = -Tx, iy = -Ty, iz = -Tz, iw = Tw;
  let sx = qw * ix + qx * iw + qy * iz - qz * iy;
  let sy = qw * iy - qx * iz + qy * iw + qz * ix;
  let sz = qw * iz + qx * iy - qy * ix + qz * iw;
  let sw = qw * iw - qx * ix - qy * iy - qz * iz;
  if (sw < 0) { sx = -sx; sy = -sy; sz = -sz; sw = -sw; }
  const sv = Math.sqrt(sx * sx + sy * sy + sz * sz);
  let a1 = 0, a2 = 0;
  if (sv > 1e-12) {
    const angle = 2 * Math.atan2(sv, sw);
    const k = angle / sv;
    const rx = sx * k, ry = sy * k, rz = sz * k;
    a1 = rx * c.s1[b]! + ry * c.s1[b + 1]! + rz * c.s1[b + 2]!;
    a2 = rx * c.s2[b]! + ry * c.s2[b + 1]! + rz * c.s2[b + 2]!;
  }
  out[0] = a1; out[1] = a2; out[2] = tw;
}

/**
 * Clamp the swing-twist D at q[o] in place into joint j's PHYSICS limits, using
 * exactly the model of rig/limits.ts `limitViolation` (= the Jolt constraint):
 * q_cs = CS1⁻¹·D·CS2 is split into swing·twist about the constraint X axis (the
 * segment axis); the twist angle is clamped to [twistMin, twistMax]; the swing is
 * clamped in the range-CENTRED frame, either per axis (pyramid: |2·atan2(s_y, s_w)|
 * ≤ halfPlane, |2·atan2(s_z, s_w)| ≤ halfNormal) or to the ellipse
 * (s_y/sin(halfPlane/2))² + (s_z/sin(halfNormal/2))² ≤ 1 (cone). Only the
 * violating components change. Returns the rotation angle (rad) between the
 * original and the clamped D, 0 (and q untouched) when already inside.
 *
 * Note this is NOT a per-axis clamp of the definition's swing1/swing2 ranges:
 * the ranges are centred first, so for large combined swings (e.g. shoulder
 * flexion 165° with no abduction) the reachable set is smaller than the
 * rectangle of the two ranges.
 */
export function clampSTPhysics(c: RigCache, j: number, q: Float32Array | Float64Array, o: number): number {
  clampSTInto(c, j, q, o);
  return CLAMP_OUT[0]!;
}

/**
 * Hot-path form of the clamps: returns nothing and leaves the correction angle (rad)
 * in CLAMP_OUT[0] (a double returned from a non-inlined call is boxed by V8).
 */
export const CLAMP_OUT = new Float64Array(1);

/** Correction angle between unit q[o] and savedQ (atan2 form, accurate near 0). */
function storeCorrection(q: Float32Array | Float64Array, o: number): void {
  const ax = q[o]!, ay = q[o + 1]!, az = q[o + 2]!, aw = q[o + 3]!;
  const bx = savedQ[0]!, by = savedQ[1]!, bz = savedQ[2]!, bw = savedQ[3]!;
  // r = conj(b)·a
  const rx = bw * ax - bx * aw - by * az + bz * ay;
  const ry = bw * ay + bx * az - by * aw - bz * ax;
  const rz = bw * az - bx * ay + by * ax - bz * aw;
  const rw = bw * aw + bx * ax + by * ay + bz * az;
  CLAMP_OUT[0] = 2 * Math.atan2(Math.sqrt(rx * rx + ry * ry + rz * rz), Math.abs(rw));
}

const halfQ = new Float64Array(4);
/**
 * Split-spine rig, a leader joint (its pair driven as the base's joint; the muscles give each half sqrt(D)): the half rotation
 * is clamped into the halves' own physics limits (both halves share one definition, the follower's) and squared again,
 * which is where the physics stops the pair. D is left as it is (normalised) when the half is inside. Correction in
 * CLAMP_OUT[0]. Allocation-free.
 */
function clampSplitLeader(c: RigCache, pose: Float32Array | Float64Array, o: number, f: number): void {
  normalizeAt(pose, o);
  let x = pose[o]!, y = pose[o + 1]!, z = pose[o + 2]!, w = pose[o + 3]!;
  if (w < 0) { x = -x; y = -y; z = -z; w = -w; }
  const m = Math.sqrt(x * x + y * y + z * z + (1 + w) * (1 + w));
  halfQ[0] = x / m; halfQ[1] = y / m; halfQ[2] = z / m; halfQ[3] = (1 + w) / m;
  clampSTInto(c, f, halfQ, 0);
  if (!(CLAMP_OUT[0]! > 0)) { CLAMP_OUT[0] = 0; return; }
  const hx = halfQ[0]!, hy = halfQ[1]!, hz = halfQ[2]!, hw = halfQ[3]!;
  const nx = 2 * hw * hx, ny = 2 * hw * hy, nz = 2 * hw * hz, nw = hw * hw - hx * hx - hy * hy - hz * hz;
  // correction: angle of conj(D) · D'
  const rx = w * nx - x * nw - y * nz + z * ny, ry = w * ny + x * nz - y * nw - z * nx;
  const rz = w * nz - x * ny + y * nx - z * nw, rw = w * nw + x * nx + y * ny + z * nz;
  pose[o] = nx; pose[o + 1] = ny; pose[o + 2] = nz; pose[o + 3] = nw;
  CLAMP_OUT[0] = 2 * Math.atan2(Math.sqrt(rx * rx + ry * ry + rz * rz), Math.abs(rw));
}

/** As clampSTPhysics; correction in CLAMP_OUT[0]. */
export function clampSTInto(c: RigCache, j: number, q: Float32Array | Float64Array, o: number): void {
  const b = 4 * j;
  const cs1 = c.cs1, cs2 = c.cs2;
  normalizeAt(q, o);
  savedQ[0] = q[o]!; savedQ[1] = q[o + 1]!; savedQ[2] = q[o + 2]!; savedQ[3] = q[o + 3]!;
  const dx = q[o]!, dy = q[o + 1]!, dz = q[o + 2]!, dw = q[o + 3]!;
  // a = CS1⁻¹ · D
  const c1x = -cs1[b]!, c1y = -cs1[b + 1]!, c1z = -cs1[b + 2]!, c1w = cs1[b + 3]!;
  const ax = c1w * dx + c1x * dw + c1y * dz - c1z * dy;
  const ay = c1w * dy - c1x * dz + c1y * dw + c1z * dx;
  const az = c1w * dz + c1x * dy - c1y * dx + c1z * dw;
  const aw = c1w * dw - c1x * dx - c1y * dy - c1z * dz;
  // qc = a · CS2
  const ex = cs2[b]!, ey = cs2[b + 1]!, ez = cs2[b + 2]!, ew = cs2[b + 3]!;
  const qx = aw * ex + ax * ew + ay * ez - az * ey;
  const qy = aw * ey - ax * ez + ay * ew + az * ex;
  const qz = aw * ez + ax * ey - ay * ex + az * ew;
  const qw = aw * ew - ax * ex - ay * ey - az * ez;
  // twist about X, swing = qc · twist⁻¹
  let tx = qx, tw = qw;
  const tl = Math.sqrt(tx * tx + tw * tw);
  if (tl > 1e-12) { tx /= tl; tw /= tl; } else { tx = 0; tw = 1; }
  let sx = qx * tw - qw * tx;
  let sy = qy * tw - qz * tx;
  let sz = qy * tx + qz * tw;
  let sw = qw * tw + qx * tx;
  if (sw < 0) { sx = -sx; sy = -sy; sz = -sz; sw = -sw; tx = -tx; tw = -tw; }
  let changed = false;
  // twist
  // wrapAngle and clamp written out (same arithmetic; a double returned from a call V8 does not inline is boxed)
  let ta = 2 * Math.atan2(tx, tw);
  if (ta > Math.PI || ta <= -Math.PI) {
    ta = ta - 2 * Math.PI * Math.floor((ta + Math.PI) / (2 * Math.PI));
    if (ta <= -Math.PI) ta += 2 * Math.PI;
  }
  const tlo = c.lim[6 * j + 4]!, thi = c.lim[6 * j + 5]!;
  const tc = ta < tlo ? tlo : ta > thi ? thi : ta;
  if (Math.abs(tc - ta) > LIMIT_TOL) {
    tx = Math.sin(tc / 2);
    tw = Math.cos(tc / 2);
    changed = true;
  }
  // swing (centred frame: Y = plane, Z = normal = swing1)
  const hP = c.halfP[j]!, hN = c.halfN[j]!;
  if (c.cone[j] === 1) {
    const ky = Math.sin(hP / 2), kz = Math.sin(hN / 2);
    // a swing component on a zero-range axis makes the ellipse value infinite; flagged instead of merging the Infinity
    // constant into the double (which boxes it). Same branches: an infinite e was > 1 + LIMIT_TOL and === Infinity.
    // (Infinity + NaN is NaN: an infinite part with a NaN other part was no clamp, hence `e === e`.)
    const e = (ky > 1e-12 ? (sy / ky) ** 2 : 0) + (kz > 1e-12 ? (sz / kz) ** 2 : 0);
    const inf = ((!(ky > 1e-12) && sy !== 0) || (!(kz > 1e-12) && sz !== 0)) && e === e;
    if (inf || e > 1 + LIMIT_TOL) {
      if (inf || e === Infinity) {
        if (!(ky > 1e-12)) sy = 0;
        if (!(kz > 1e-12)) sz = 0;
        const e2 = (ky > 1e-12 ? (sy / ky) ** 2 : 0) + (kz > 1e-12 ? (sz / kz) ** 2 : 0);
        if (e2 > 1) { const k = 1 / Math.sqrt(e2); sy *= k; sz *= k; }
      } else {
        const k = 1 / Math.sqrt(e);
        sy *= k;
        sz *= k;
      }
      sx = 0;
      sw = Math.sqrt(Math.max(0, 1 - sy * sy - sz * sz));
      changed = true;
    }
  } else {
    const ty = Math.tan(hP / 2), tz = Math.tan(hN / 2);
    if (Math.abs(2 * Math.atan2(sy, sw)) > hP + LIMIT_TOL) {
      if (sw < 1e-9) sw = 1e-9;
      sy = (sy < 0 ? -ty : ty) * sw;
      changed = true;
    }
    if (Math.abs(2 * Math.atan2(sz, sw)) > hN + LIMIT_TOL) {
      if (sw < 1e-9) sw = 1e-9;
      sz = (sz < 0 ? -tz : tz) * sw;
      changed = true;
    }
    if (changed) {
      // Per-axis: only the exceeding component's angle changes, the other keeps its angle.
      // Measured against the physics (limitBoundary.real test) this is where a motor
      // driven past the limit comes to rest; the rotation-closest boundary point is
      // up to 3° further off on diagonal directions.
      sx = 0;
      const l = Math.sqrt(sy * sy + sz * sz + sw * sw);
      sy /= l; sz /= l; sw /= l;
    }
  }
  if (!changed) { CLAMP_OUT[0] = 0; return; }
  // qc' = swing · twist
  const nx = sw * tx + sx * tw;
  const ny = sy * tw + sz * tx;
  const nz = sz * tw - sy * tx;
  const nw = sw * tw - sx * tx;
  // D' = CS1 · qc' · CS2⁻¹
  const fx = cs1[b]!, fy = cs1[b + 1]!, fz = cs1[b + 2]!, fw = cs1[b + 3]!;
  const gx = fw * nx + fx * nw + fy * nz - fz * ny;
  const gy = fw * ny - fx * nz + fy * nw + fz * nx;
  const gz = fw * nz + fx * ny - fy * nx + fz * nw;
  const gw = fw * nw - fx * nx - fy * ny - fz * nz;
  const ix = -ex, iy = -ey, iz = -ez, iw = ew;
  q[o] = gw * ix + gx * iw + gy * iz - gz * iy;
  q[o + 1] = gw * iy - gx * iz + gy * iw + gz * ix;
  q[o + 2] = gw * iz + gx * iy - gy * ix + gz * iw;
  q[o + 3] = gw * iw - gx * ix - gy * iy - gz * iz;
  normalizeAt(q, o);
  storeCorrection(q, o);
}

/** Clamp joint j of q into its physics limits; returns the correction angle (rad). */
export function clampJointInternal(c: RigCache, pose: Float32Array | Float64Array, joint: number): number {
  clampJointInto(c, pose, joint);
  return CLAMP_OUT[0]!;
}

/** As clampJointInternal; correction in CLAMP_OUT[0]. */
export function clampJointInto(c: RigCache, pose: Float32Array | Float64Array, joint: number): void {
  const o = 4 * joint;
  if (c.splitFollower[joint]! >= 0) { clampSplitLeader(c, pose, o, c.splitFollower[joint]!); return; }
  if (c.kind[joint] === KIND_HINGE) {
    normalizeAt(pose, o);
    savedQ[0] = pose[o]!; savedQ[1] = pose[o + 1]!; savedQ[2] = pose[o + 2]!; savedQ[3] = pose[o + 3]!;
    // twistAngleAbout, wrapAngle and writeAxisAngle written out (same arithmetic): a double passed to or returned from a
    // call V8 does not inline is boxed, which allocated on every clamped hinge
    const axis = c.axis, ai = 3 * joint;
    const p = pose[o]! * axis[ai]! + pose[o + 1]! * axis[ai + 1]! + pose[o + 2]! * axis[ai + 2]!;
    let a = 2 * Math.atan2(p, pose[o + 3]!);
    if (a > Math.PI || a <= -Math.PI) {
      a = a - 2 * Math.PI * Math.floor((a + Math.PI) / (2 * Math.PI));
      if (a <= -Math.PI) a += 2 * Math.PI;
    }
    const lo = c.lim[6 * joint]!, hi = c.lim[6 * joint + 1]!;
    // always rewritten as a pure rotation about the hinge axis (drops off-axis parts)
    const angle = a < lo ? lo : a > hi ? hi : a;
    const s = Math.sin(angle / 2);
    pose[o] = axis[ai]! * s; pose[o + 1] = axis[ai + 1]! * s; pose[o + 2] = axis[ai + 2]! * s; pose[o + 3] = Math.cos(angle / 2);
    storeCorrection(pose, o);
    return;
  }
  clampSTInto(c, joint, pose, o);
}

