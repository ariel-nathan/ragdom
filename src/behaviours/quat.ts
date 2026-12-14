/**
 * Allocation-free quaternion kernels on flat arrays (x, y, z, w at an offset).
 * Internal to the behaviour layer (core/math.ts is owned elsewhere and allocates).
 */

export type NumArray = Float32Array | Float64Array | number[];

/** Above this |dot| two unit quaternions are treated as near-identical and nlerp is used. */
export const SLERP_NLERP_THRESHOLD = 0.9995;

/**
 * out[o] = shortest-arc slerp(a[ai], b[bi], t), renormalised. `out` may alias
 * `a` or `b` (all inputs are read before writing). Inputs need not be unit
 * length; a zero-length input is treated as identity. t is NOT clamped.
 */
export function slerpInto(out: NumArray, o: number, a: ArrayLike<number>, ai: number, b: ArrayLike<number>, bi: number, t: number): void {
  let ax = a[ai]!, ay = a[ai + 1]!, az = a[ai + 2]!, aw = a[ai + 3]!;
  let bx = b[bi]!, by = b[bi + 1]!, bz = b[bi + 2]!, bw = b[bi + 3]!;
  let la = Math.sqrt(ax * ax + ay * ay + az * az + aw * aw);
  if (!(la > 1e-12)) { ax = 0; ay = 0; az = 0; aw = 1; la = 1; }
  let lb = Math.sqrt(bx * bx + by * by + bz * bz + bw * bw);
  if (!(lb > 1e-12)) { bx = 0; by = 0; bz = 0; bw = 1; lb = 1; }
  ax /= la; ay /= la; az /= la; aw /= la;
  bx /= lb; by /= lb; bz /= lb; bw /= lb;
  let dot = ax * bx + ay * by + az * bz + aw * bw;
  if (dot < 0) {
    // q and -q are the same rotation: flip b to take the short way round.
    bx = -bx; by = -by; bz = -bz; bw = -bw; dot = -dot;
  }
  let wa: number, wb: number;
  if (dot > SLERP_NLERP_THRESHOLD) {
    wa = 1 - t;
    wb = t;
  } else {
    const theta = Math.acos(dot);
    const s = Math.sin(theta);
    wa = Math.sin((1 - t) * theta) / s;
    wb = Math.sin(t * theta) / s;
  }
  let x = wa * ax + wb * bx, y = wa * ay + wb * by, z = wa * az + wb * bz, w = wa * aw + wb * bw;
  const l = Math.sqrt(x * x + y * y + z * z + w * w);
  if (l > 1e-12) { x /= l; y /= l; z /= l; w /= l; } else { x = 0; y = 0; z = 0; w = 1; }
  out[o] = x; out[o + 1] = y; out[o + 2] = z; out[o + 3] = w;
}

/**
 * slerpInto of `n` consecutive quaternions (4 numbers each) with one t: out[o + 4k] = slerp(a[ai + 4k], b[bi + 4k], t).
 * Bit-identical to n slerpInto calls; t is boxed once per call, not once per quaternion (a double argument of a call that is
 * not inlined is a heap number).
 */
export function slerpRun(out: NumArray, o: number, a: ArrayLike<number>, ai: number, b: ArrayLike<number>, bi: number, n: number, t: number): void {
  for (let k = 0; k < n; k++) {
    const p = 4 * k;
    let ax = a[ai + p]!, ay = a[ai + p + 1]!, az = a[ai + p + 2]!, aw = a[ai + p + 3]!;
    let bx = b[bi + p]!, by = b[bi + p + 1]!, bz = b[bi + p + 2]!, bw = b[bi + p + 3]!;
    let la = Math.sqrt(ax * ax + ay * ay + az * az + aw * aw);
    if (!(la > 1e-12)) { ax = 0; ay = 0; az = 0; aw = 1; la = 1; }
    let lb = Math.sqrt(bx * bx + by * by + bz * bz + bw * bw);
    if (!(lb > 1e-12)) { bx = 0; by = 0; bz = 0; bw = 1; lb = 1; }
    ax /= la; ay /= la; az /= la; aw /= la;
    bx /= lb; by /= lb; bz /= lb; bw /= lb;
    let dot = ax * bx + ay * by + az * bz + aw * bw;
    if (dot < 0) { bx = -bx; by = -by; bz = -bz; bw = -bw; dot = -dot; }
    let wa: number, wb: number;
    if (dot > SLERP_NLERP_THRESHOLD) {
      wa = 1 - t;
      wb = t;
    } else {
      const theta = Math.acos(dot);
      const s = Math.sin(theta);
      wa = Math.sin((1 - t) * theta) / s;
      wb = Math.sin(t * theta) / s;
    }
    let x = wa * ax + wb * bx, y = wa * ay + wb * by, z = wa * az + wb * bz, w = wa * aw + wb * bw;
    const l = Math.sqrt(x * x + y * y + z * z + w * w);
    if (l > 1e-12) { x /= l; y /= l; z /= l; w /= l; } else { x = 0; y = 0; z = 0; w = 1; }
    out[o + p] = x; out[o + p + 1] = y; out[o + p + 2] = z; out[o + p + 3] = w;
  }
}

/** out[o] = a[ai] · b[bi] (Hamilton product). `out` may alias either input. */
export function mulInto(out: NumArray, o: number, a: ArrayLike<number>, ai: number, b: ArrayLike<number>, bi: number): void {
  const ax = a[ai]!, ay = a[ai + 1]!, az = a[ai + 2]!, aw = a[ai + 3]!;
  const bx = b[bi]!, by = b[bi + 1]!, bz = b[bi + 2]!, bw = b[bi + 3]!;
  out[o] = aw * bx + ax * bw + ay * bz - az * by;
  out[o + 1] = aw * by - ax * bz + ay * bw + az * bx;
  out[o + 2] = aw * bz + ax * by - ay * bx + az * bw;
  out[o + 3] = aw * bw - ax * bx - ay * by - az * bz;
}

/** out[o] = conj(a[ai]) (inverse for unit quaternions). */
export function conjInto(out: NumArray, o: number, a: ArrayLike<number>, ai: number): void {
  const x = a[ai]!, y = a[ai + 1]!, z = a[ai + 2]!, w = a[ai + 3]!;
  out[o] = -x; out[o + 1] = -y; out[o + 2] = -z; out[o + 3] = w;
}

/** out[o..o+2] = rotate vector v[vi] by quaternion q[qi]. `out` may alias `v`. */
export function rotateInto(out: NumArray, o: number, q: ArrayLike<number>, qi: number, v: ArrayLike<number>, vi: number): void {
  const qx = q[qi]!, qy = q[qi + 1]!, qz = q[qi + 2]!, qw = q[qi + 3]!;
  const vx = v[vi]!, vy = v[vi + 1]!, vz = v[vi + 2]!;
  const tx = 2 * (qy * vz - qz * vy);
  const ty = 2 * (qz * vx - qx * vz);
  const tz = 2 * (qx * vy - qy * vx);
  out[o] = vx + qw * tx + (qy * tz - qz * ty);
  out[o + 1] = vy + qw * ty + (qz * tx - qx * tz);
  out[o + 2] = vz + qw * tz + (qx * ty - qy * tx);
}

/** Normalise in place; zero-length (or NaN) becomes identity. Returns nothing: a double returned from a non-inlined call is boxed by V8. */
export function normalizeAt(q: NumArray, o: number): void {
  const x = q[o]!, y = q[o + 1]!, z = q[o + 2]!, w = q[o + 3]!;
  const l = Math.sqrt(x * x + y * y + z * z + w * w);
  if (l > 1e-12) {
    q[o] = x / l; q[o + 1] = y / l; q[o + 2] = z / l; q[o + 3] = w / l;
  } else {
    q[o] = 0; q[o + 1] = 0; q[o + 2] = 0; q[o + 3] = 1;
  }
}

/**
 * Rotation angle (0..PI) between two quaternions (need not be unit length),
 * computed from the relative rotation with atan2, so it stays accurate near 0
 * even for Float32 inputs (acos of a dot product would not).
 */
export function angleBetween(a: ArrayLike<number>, ai: number, b: ArrayLike<number>, bi: number): number {
  const ax = -a[ai]!, ay = -a[ai + 1]!, az = -a[ai + 2]!, aw = a[ai + 3]!;
  const bx = b[bi]!, by = b[bi + 1]!, bz = b[bi + 2]!, bw = b[bi + 3]!;
  const x = aw * bx + ax * bw + ay * bz - az * by;
  const y = aw * by - ax * bz + ay * bw + az * bx;
  const z = aw * bz + ax * by - ay * bx + az * bw;
  const w = aw * bw - ax * bx - ay * by - az * bz;
  return 2 * Math.atan2(Math.sqrt(x * x + y * y + z * z), Math.abs(w));
}

/** Wrap an angle to (-PI, PI]. */
export function wrapAngle(a: number): number {
  if (a > Math.PI || a <= -Math.PI) {
    a = a - 2 * Math.PI * Math.floor((a + Math.PI) / (2 * Math.PI));
    if (a <= -Math.PI) a += 2 * Math.PI;
  }
  return a;
}

/** Smoothstep 3u² − 2u³ on [0, 1] (input clamped). */
export function smoothstep01(u: number): number {
  if (u <= 0) return 0;
  if (u >= 1) return 1;
  return u * u * (3 - 2 * u);
}

export function clamp(x: number, lo: number, hi: number): number {
  return x < lo ? lo : x > hi ? hi : x;
}
