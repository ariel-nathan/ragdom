/**
 * Minimal allocation-light vector / quaternion helpers (pure JS, no Jolt).
 * Quaternions are [x, y, z, w]; rotations are right-handed.
 */
export type V3 = [number, number, number];
export type Q4 = [number, number, number, number];

export const DEG = Math.PI / 180;

/*
 * hypot2 / hypot3 / hypot4: bit-identical to Math.hypot with that many arguments, without its cost.
 * V8's Math.hypot is a builtin that boxes its arguments and allocates a FixedDoubleArray on every
 * call (measured 80 B for 3 arguments, 145 B for 4, also from optimised code), which made it the
 * largest allocator of the step. Same algorithm as V8 (src/builtins/math.tq MathHypot): max of the
 * absolute values (NaNs skipped), Infinity wins over NaN, NaN over the rest, 0 when the max is 0,
 * otherwise sqrt(Kahan sum of (|v|/max)^2) * max, summed in argument order.
 * The Infinity / NaN results are returned as computed values (m, a sum containing the NaN), not as
 * the global constants: returning those constants made TurboFan box every inlined result (16 B).
 */
export function hypot2(a: number, b: number): number {
  a = Math.abs(a); b = Math.abs(b);
  let m = 0;
  if (a > m) m = a;
  if (b > m) m = b;
  if (m === Infinity) return m;
  if (a !== a || b !== b) return a + b;
  if (m === 0) return 0;
  let sum = 0, c = 0;
  let n = a / m, t = n * n - c, q = sum + t;
  c = (q - sum) - t; sum = q;
  n = b / m; t = n * n - c; q = sum + t;
  sum = q;
  return Math.sqrt(sum) * m;
}
export function hypot3(a: number, b: number, d: number): number {
  a = Math.abs(a); b = Math.abs(b); d = Math.abs(d);
  let m = 0;
  if (a > m) m = a;
  if (b > m) m = b;
  if (d > m) m = d;
  if (m === Infinity) return m;
  if (a !== a || b !== b || d !== d) return a + b + d;
  if (m === 0) return 0;
  let sum = 0, c = 0;
  let n = a / m, t = n * n - c, q = sum + t;
  c = (q - sum) - t; sum = q;
  n = b / m; t = n * n - c; q = sum + t;
  c = (q - sum) - t; sum = q;
  n = d / m; t = n * n - c; q = sum + t;
  sum = q;
  return Math.sqrt(sum) * m;
}
export function hypot4(a: number, b: number, d: number, e: number): number {
  a = Math.abs(a); b = Math.abs(b); d = Math.abs(d); e = Math.abs(e);
  let m = 0;
  if (a > m) m = a;
  if (b > m) m = b;
  if (d > m) m = d;
  if (e > m) m = e;
  if (m === Infinity) return m;
  if (a !== a || b !== b || d !== d || e !== e) return a + b + d + e;
  if (m === 0) return 0;
  let sum = 0, c = 0;
  let n = a / m, t = n * n - c, q = sum + t;
  c = (q - sum) - t; sum = q;
  n = b / m; t = n * n - c; q = sum + t;
  c = (q - sum) - t; sum = q;
  n = d / m; t = n * n - c; q = sum + t;
  c = (q - sum) - t; sum = q;
  n = e / m; t = n * n - c; q = sum + t;
  sum = q;
  return Math.sqrt(sum) * m;
}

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
export const vLen = (a: readonly number[]): number => hypot3(a[0]!, a[1]!, a[2]!);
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
  const l = hypot4(q[0]!, q[1]!, q[2]!, q[3]!);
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
  const l = hypot2(x, w);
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

// ============================================================================
// Allocation-free helpers (added for the sensor system). These read scalars or
// typed arrays at offsets and write into caller-owned arrays; none of them
// creates objects or arrays, so they are safe in per-step hot paths.
// ============================================================================

/** Any indexable numeric buffer (typed array or plain array). */
export type NumBuf = { [index: number]: number; readonly length: number };

/** Rotate (vx, vy, vz) by the unit quaternion (qx, qy, qz, qw); write xyz to out[o..o+2]. */
export function qRotateXYZ(
  qx: number, qy: number, qz: number, qw: number,
  vx: number, vy: number, vz: number,
  out: NumBuf, o: number,
): void {
  const tx = 2 * (qy * vz - qz * vy);
  const ty = 2 * (qz * vx - qx * vz);
  const tz = 2 * (qx * vy - qy * vx);
  out[o] = vx + qw * tx + (qy * tz - qz * ty);
  out[o + 1] = vy + qw * ty + (qz * tx - qx * tz);
  out[o + 2] = vz + qw * tz + (qx * ty - qy * tx);
}

/** Rotate (vx, vy, vz) by the inverse (conjugate) of the unit quaternion; write xyz to out[o..o+2]. */
export function qInvRotateXYZ(
  qx: number, qy: number, qz: number, qw: number,
  vx: number, vy: number, vz: number,
  out: NumBuf, o: number,
): void {
  qRotateXYZ(-qx, -qy, -qz, qw, vx, vy, vz, out, o);
}

/** out[o..o+3] = a · conj(b) (both xyzw). With b a rest orientation this is "rotation relative to rest". */
export function qMulConjXYZW(
  ax: number, ay: number, az: number, aw: number,
  bx: number, by: number, bz: number, bw: number,
  out: NumBuf, o: number,
): void {
  // a * (-bx, -by, -bz, bw)
  out[o] = -aw * bx + ax * bw - ay * bz + az * by;
  out[o + 1] = -aw * by + ax * bz + ay * bw - az * bx;
  out[o + 2] = -aw * bz - ax * by + ay * bx + az * bw;
  out[o + 3] = aw * bw + ax * bx + ay * by + az * bz;
}

/** out[o..o+3] = a · b (both xyzw, read from arrays at offsets). */
export function qMulAt(a: NumBuf, ao: number, b: NumBuf, bo: number, out: NumBuf, o: number): void {
  const ax = a[ao]!, ay = a[ao + 1]!, az = a[ao + 2]!, aw = a[ao + 3]!;
  const bx = b[bo]!, by = b[bo + 1]!, bz = b[bo + 2]!, bw = b[bo + 3]!;
  out[o] = aw * bx + ax * bw + ay * bz - az * by;
  out[o + 1] = aw * by - ax * bz + ay * bw + az * bx;
  out[o + 2] = aw * bz + ax * by - ay * bx + az * bw;
  out[o + 3] = aw * bw - ax * bx - ay * by - az * bz;
}

/** Clamp to [lo, hi]. */
export const clamp = (v: number, lo: number, hi: number): number => (v < lo ? lo : v > hi ? hi : v);

/** acos with its argument clamped to [-1, 1] (never NaN for finite input). */
export const safeAcos = (c: number): number => Math.acos(c < -1 ? -1 : c > 1 ? 1 : c);

/** Wrap an angle to (-PI, PI]. */
export function wrapAngle(a: number): number {
  const TWO_PI = 2 * Math.PI;
  a = a % TWO_PI;
  if (a > Math.PI) a -= TWO_PI;
  else if (a <= -Math.PI) a += TWO_PI;
  return a;
}

/**
 * Blend factor of a first-order low-pass filter with time constant `tau` for a
 * step of `dt`: y += alpha·(x − y). Exact for any dt (frame-rate independent).
 */
export function expSmoothingFactor(dt: number, tau: number): number {
  if (tau <= 0) return 1;
  if (dt <= 0) return 0;
  return 1 - Math.exp(-dt / tau);
}

/**
 * One step of a critically damped second-order follower (Game Programming Gems 4
 * "SmoothCD" form). Tracks `target` with smoothing time `smoothTime` (≈ time to
 * reach the target); `state[o]` is the value, `state[o+1]` its rate. No overshoot.
 */
export function smoothCriticallyDamped(state: NumBuf, o: number, target: number, smoothTime: number, dt: number): void {
  if (dt <= 0) return;
  if (smoothTime <= 0) {
    state[o] = target;
    state[o + 1] = 0;
    return;
  }
  const omega = 2 / smoothTime;
  const x = omega * dt;
  const exp = 1 / (1 + x + 0.48 * x * x + 0.235 * x * x * x);
  const change = state[o]! - target;
  const temp = (state[o + 1]! + omega * change) * dt;
  state[o + 1] = (state[o + 1]! - omega * temp) * exp;
  state[o] = target + (change + temp) * exp;
}

/*
 * 2D polygon helpers on the horizontal plane. Points are stored as (x, z) pairs
 * (world X, world Z). "Counter-clockwise seen from above" (looking down -Y in a
 * right-handed Y-up frame) is a positive rotation about +Y, which turns +Z
 * toward +X. In (x, z) pairs that is a NEGATIVE shoelace sum
 * Σ(x_i·z_{i+1} − x_{i+1}·z_i); equivalently it is ordinary CCW in the
 * swapped coordinates (u, v) = (z, x). All helpers below work in (u, v) = (z, x)
 * internally so that "CCW from above" == "positive area".
 */

/** Signed area of a polygon of (x, z) pairs: positive when counter-clockwise seen from above (Y up). */
export function polygonAreaFromAbove(poly: NumBuf, n: number): number {
  let s = 0;
  for (let i = 0; i < n; i++) {
    const j = i + 1 === n ? 0 : i + 1;
    // u = z, v = x
    s += poly[2 * i + 1]! * poly[2 * j]! - poly[2 * j + 1]! * poly[2 * i]!;
  }
  return 0.5 * s;
}

/**
 * Convex hull (Andrew's monotone chain) of `n` points given as (x, z) pairs in
 * `pts`. Writes the hull to `out` as (x, z) pairs, counter-clockwise seen from
 * above (Y up), without repeated or collinear points, and returns the vertex
 * count (0..n). `work` is scratch of length >= 6·n. Allocation-free.
 * Degenerate inputs give 1 (all points equal) or 2 (all collinear) vertices.
 * `collinearTol` (length units): a middle vertex closer than this to the line
 * through its neighbours is dropped (absorbs float32 noise in the inputs).
 */
export function convexHull2D(pts: NumBuf, n: number, out: NumBuf, work: NumBuf, collinearTol = 1e-9): number {
  if (n <= 0) return 0;
  // Copy into work[0..2n) as (u, v) = (z, x) and insertion-sort lexicographically.
  for (let i = 0; i < n; i++) {
    const u = pts[2 * i + 1]!, v = pts[2 * i]!;
    let j = i - 1;
    while (j >= 0 && (work[2 * j]! > u || (work[2 * j]! === u && work[2 * j + 1]! > v))) {
      work[2 * j + 2] = work[2 * j]!;
      work[2 * j + 3] = work[2 * j + 1]!;
      j--;
    }
    work[2 * j + 2] = u;
    work[2 * j + 3] = v;
  }
  if (n === 1) {
    out[0] = work[1]!;
    out[1] = work[0]!;
    return 1;
  }
  const S = 2 * n; // stack base in work (capacity 2n points = 4n floats)
  let k = 0;
  // Lower hull.
  for (let i = 0; i < n; i++) {
    const pu = work[2 * i]!, pv = work[2 * i + 1]!;
    while (k >= 2) {
      const au = work[S + 2 * (k - 2)]!, av = work[S + 2 * (k - 2) + 1]!;
      const bu = work[S + 2 * (k - 1)]!, bv = work[S + 2 * (k - 1) + 1]!;
      const cu = pu - au, cv = pv - av;
      if ((bu - au) * cv - (bv - av) * cu > collinearTol * Math.sqrt(cu * cu + cv * cv)) break;
      k--;
    }
    work[S + 2 * k] = pu;
    work[S + 2 * k + 1] = pv;
    k++;
  }
  // Upper hull.
  const t = k + 1;
  for (let i = n - 2; i >= 0; i--) {
    const pu = work[2 * i]!, pv = work[2 * i + 1]!;
    while (k >= t) {
      const au = work[S + 2 * (k - 2)]!, av = work[S + 2 * (k - 2) + 1]!;
      const bu = work[S + 2 * (k - 1)]!, bv = work[S + 2 * (k - 1) + 1]!;
      const cu = pu - au, cv = pv - av;
      if ((bu - au) * cv - (bv - av) * cu > collinearTol * Math.sqrt(cu * cu + cv * cv)) break;
      k--;
    }
    work[S + 2 * k] = pu;
    work[S + 2 * k + 1] = pv;
    k++;
  }
  // The last point repeats the first.
  let m = k - 1;
  if (m < 1) m = 1;
  // All points identical: the chain collapses to the same point twice.
  if (m === 2 && work[S]! === work[S + 2]! && work[S + 1]! === work[S + 3]!) m = 1;
  for (let i = 0; i < m; i++) {
    out[2 * i] = work[S + 2 * i + 1]!; // x = v
    out[2 * i + 1] = work[S + 2 * i]!; // z = u
  }
  return m;
}

/** Distance from (px, pz) to the segment (ax, az)-(bx, bz). */
export function pointSegmentDistance2D(px: number, pz: number, ax: number, az: number, bx: number, bz: number): number {
  const dx = bx - ax, dz = bz - az;
  const l2 = dx * dx + dz * dz;
  let t = l2 > 0 ? ((px - ax) * dx + (pz - az) * dz) / l2 : 0;
  t = t < 0 ? 0 : t > 1 ? 1 : t;
  const ex = px - (ax + t * dx), ez = pz - (az + t * dz);
  return Math.sqrt(ex * ex + ez * ez);
}

/**
 * Signed distance from (px, pz) to the boundary of a convex polygon of (x, z)
 * pairs, counter-clockwise seen from above: positive inside (distance to the
 * nearest edge), negative outside (Euclidean distance to the polygon). With
 * fewer than 3 vertices the "polygon" has no interior and the result is minus
 * the distance to the point / segment. -Infinity when n = 0.
 */
export function signedDistanceToConvexPolygon(px: number, pz: number, poly: NumBuf, n: number): number {
  if (n <= 0) return -Infinity;
  if (n === 1) {
    const dx = px - poly[0]!, dz = pz - poly[1]!;
    return -Math.sqrt(dx * dx + dz * dz);
  }
  if (n === 2) return -pointSegmentDistance2D(px, pz, poly[0]!, poly[1]!, poly[2]!, poly[3]!);
  let inside = true;
  let minEdge = Infinity;
  let minSeg = Infinity;
  for (let i = 0; i < n; i++) {
    const j = i + 1 === n ? 0 : i + 1;
    const ax = poly[2 * i]!, az = poly[2 * i + 1]!;
    const bx = poly[2 * j]!, bz = poly[2 * j + 1]!;
    // (u, v) = (z, x): interior is to the left of a -> b.
    const eu = bz - az, ev = bx - ax;
    const len = Math.sqrt(eu * eu + ev * ev);
    if (len <= 0) continue;
    const cross = (eu * (px - ax) - ev * (pz - az)) / len;
    if (cross < 0) inside = false;
    if (cross < minEdge) minEdge = cross;
    const d = pointSegmentDistance2D(px, pz, ax, az, bx, bz);
    if (d < minSeg) minSeg = d;
  }
  return inside ? minEdge : -minSeg;
}

/** Area centroid of a polygon of (x, z) pairs; writes x to out[o], z to out[o+1]. Vertex mean if degenerate. */
export function polygonCentroid2D(poly: NumBuf, n: number, out: NumBuf, o: number): void {
  if (n <= 0) {
    out[o] = 0;
    out[o + 1] = 0;
    return;
  }
  let mx = 0, mz = 0;
  for (let i = 0; i < n; i++) {
    mx += poly[2 * i]!;
    mz += poly[2 * i + 1]!;
  }
  mx /= n;
  mz /= n;
  if (n >= 3) {
    // Shoelace relative to the vertex mean for precision.
    let a = 0, cx = 0, cz = 0;
    for (let i = 0; i < n; i++) {
      const j = i + 1 === n ? 0 : i + 1;
      const xi = poly[2 * i]! - mx, zi = poly[2 * i + 1]! - mz;
      const xj = poly[2 * j]! - mx, zj = poly[2 * j + 1]! - mz;
      const c = xi * zj - xj * zi;
      a += c;
      cx += (xi + xj) * c;
      cz += (zi + zj) * c;
    }
    if (Math.abs(a) > 1e-14) {
      out[o] = mx + cx / (3 * a);
      out[o + 1] = mz + cz / (3 * a);
      return;
    }
  }
  out[o] = mx;
  out[o + 1] = mz;
}

/*
 * Array-in / array-out variants. In V8, passing a computed double to a function
 * that is not inlined (or returning one from it) allocates a HeapNumber; these
 * variants take only arrays and integer offsets and return nothing, so they stay
 * allocation-free even when the optimizer declines to inline them.
 */

/**
 * out[oo..oo+2] = q ⊗ v (or conj(q) ⊗ v when `inverse`), with the quaternion read
 * from q[qo..qo+3] (xyzw) and the vector from v[vo..vo+2]. `out` may alias `v`.
 */
export function qRotateArr(q: NumBuf, qo: number, v: NumBuf, vo: number, out: NumBuf, oo: number, inverse: boolean): void {
  const s = inverse ? -1 : 1;
  const qx = s * q[qo]!, qy = s * q[qo + 1]!, qz = s * q[qo + 2]!, qw = q[qo + 3]!;
  const vx = v[vo]!, vy = v[vo + 1]!, vz = v[vo + 2]!;
  const tx = 2 * (qy * vz - qz * vy);
  const ty = 2 * (qz * vx - qx * vz);
  const tz = 2 * (qx * vy - qy * vx);
  out[oo] = vx + qw * tx + (qy * tz - qz * ty);
  out[oo + 1] = vy + qw * ty + (qz * tx - qx * tz);
  out[oo + 2] = vz + qw * tz + (qx * ty - qy * tx);
}

/** out[oo..oo+3] = a · conj(b), normalised; a from a[ao..], b from b[bo..] (xyzw). `out` may alias. */
export function qMulConjArr(a: NumBuf, ao: number, b: NumBuf, bo: number, out: NumBuf, oo: number): void {
  const ax = a[ao]!, ay = a[ao + 1]!, az = a[ao + 2]!, aw = a[ao + 3]!;
  const bx = b[bo]!, by = b[bo + 1]!, bz = b[bo + 2]!, bw = b[bo + 3]!;
  let x = -aw * bx + ax * bw - ay * bz + az * by;
  let y = -aw * by + ax * bz + ay * bw - az * bx;
  let z = -aw * bz - ax * by + ay * bx + az * bw;
  let w = aw * bw + ax * bx + ay * by + az * bz;
  const l = Math.sqrt(x * x + y * y + z * z + w * w);
  if (l > 0) {
    x /= l; y /= l; z /= l; w /= l;
  } else {
    x = 0; y = 0; z = 0; w = 1;
  }
  out[oo] = x;
  out[oo + 1] = y;
  out[oo + 2] = z;
  out[oo + 3] = w;
}

/**
 * Array variant of signedDistanceToConvexPolygon: the point is (p[po], p[po+1])
 * as (x, z); the result is written to out[oo].
 */
export function signedDistanceToConvexPolygonArr(p: NumBuf, po: number, poly: NumBuf, n: number, out: NumBuf, oo: number): void {
  const px = p[po]!, pz = p[po + 1]!;
  if (n <= 0) {
    out[oo] = -Infinity;
    return;
  }
  let inside = n >= 3;
  let minEdge = Infinity;
  let minSeg = Infinity;
  const edges = n === 1 ? 1 : n === 2 ? 1 : n;
  for (let i = 0; i < edges; i++) {
    const j = n === 1 ? 0 : i + 1 === n ? 0 : i + 1;
    const ax = poly[2 * i]!, az = poly[2 * i + 1]!;
    const bx = poly[2 * j]!, bz = poly[2 * j + 1]!;
    const dx = bx - ax, dz = bz - az;
    const l2 = dx * dx + dz * dz;
    // Distance to the segment (inline, no call).
    let t = l2 > 0 ? ((px - ax) * dx + (pz - az) * dz) / l2 : 0;
    t = t < 0 ? 0 : t > 1 ? 1 : t;
    const ex = px - (ax + t * dx), ez = pz - (az + t * dz);
    const d = Math.sqrt(ex * ex + ez * ez);
    if (d < minSeg) minSeg = d;
    if (n >= 3 && l2 > 0) {
      // (u, v) = (z, x): interior is to the left of a -> b.
      const cross = (dz * (px - ax) - dx * (pz - az)) / Math.sqrt(l2);
      if (cross < 0) inside = false;
      if (cross < minEdge) minEdge = cross;
    }
  }
  out[oo] = inside ? minEdge : -minSeg;
}

/**
 * Closest point on the boundary of a convex polygon (or point / segment for n = 1 / 2)
 * to p, horizontal (x, z) pairs; writes x, z at out[oo], out[oo + 1]. n <= 0 writes NaN.
 * Allocation-free.
 */
export function closestPointOnPolygonBoundaryArr(p: NumBuf, po: number, poly: NumBuf, n: number, out: NumBuf, oo: number): void {
  if (n <= 0) {
    out[oo] = NaN;
    out[oo + 1] = NaN;
    return;
  }
  const px = p[po]!, pz = p[po + 1]!;
  let best = Infinity, bx = poly[0]!, bz = poly[1]!;
  const edges = n <= 2 ? 1 : n;
  for (let i = 0; i < edges; i++) {
    const j = n === 1 ? 0 : i + 1 === n ? 0 : i + 1;
    const ax = poly[2 * i]!, az = poly[2 * i + 1]!;
    const dx = poly[2 * j]! - ax, dz = poly[2 * j + 1]! - az;
    const l2 = dx * dx + dz * dz;
    let t = l2 > 0 ? ((px - ax) * dx + (pz - az) * dz) / l2 : 0;
    t = t < 0 ? 0 : t > 1 ? 1 : t;
    const qx = ax + t * dx, qz = az + t * dz;
    const d2 = (px - qx) * (px - qx) + (pz - qz) * (pz - qz);
    if (d2 < best) {
      best = d2;
      bx = qx;
      bz = qz;
    }
  }
  out[oo] = bx;
  out[oo + 1] = bz;
}
