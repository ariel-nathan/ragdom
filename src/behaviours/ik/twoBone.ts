/**
 * Allocation-free two-bone IK core and small 3-D helpers shared by the limb
 * solvers (ik/leg.ts). Vectors and matrices live in caller-owned Float64Arrays;
 * nothing here allocates.
 *
 * Matrices are 3×3, column-major in a Float64Array(9): columns are the images
 * of the local x, y, z axes (m[0..2] = x axis, m[3..5] = y axis, m[6..8] = z axis).
 */

export interface TwoBoneResult {
  /** Distance root → end actually used (clamped into the reachable shell). */
  distance: number;
  /** How far the requested end lies outside the reachable shell (m); 0 when reachable. */
  shortfall: number;
  /** Interior angle at the middle joint (rad); π = straight. */
  interior: number;
}

/**
 * Middle-joint position of a two-bone chain.
 *   root (3 at ro), end (3 at eo): requested end point (may be unreachable)
 *   l1, l2: bone lengths; bend (3 at bo): direction the middle joint should bulge toward
 *   (need not be perpendicular or unit; a fallback is used when it is parallel to the chain)
 *   outMid (3 at mo): middle joint; outEnd (3 at eo2): end point actually reached.
 * `maxExtension` < 1 keeps the chain from locking completely straight.
 */
export function solveTwoBone(
  root: ArrayLike<number>, ro: number,
  end: ArrayLike<number>, eo: number,
  l1: number, l2: number,
  bend: ArrayLike<number>, bo: number,
  outMid: Float64Array, mo: number,
  outEnd: Float64Array, eo2: number,
  maxExtension: number,
  result: TwoBoneResult,
): TwoBoneResult {
  let dx = end[eo]! - root[ro]!, dy = end[eo + 1]! - root[ro + 1]!, dz = end[eo + 2]! - root[ro + 2]!;
  let d = Math.sqrt(dx * dx + dy * dy + dz * dz);
  if (!(d > 1e-9)) {
    // degenerate: point straight down
    dx = 0; dy = -1; dz = 0; d = 1e-9;
  } else {
    dx /= d; dy /= d; dz /= d;
  }
  const dMax = (l1 + l2) * maxExtension;
  const dMin = Math.abs(l1 - l2) + 1e-3;
  const req = d;
  if (d > dMax) d = dMax;
  if (d < dMin) d = dMin;
  result.shortfall = req > dMax ? req - dMax : 0;
  result.distance = d;
  // bend direction perpendicular to the chain
  let bx = bend[bo]!, by = bend[bo + 1]!, bz = bend[bo + 2]!;
  let p = bx * dx + by * dy + bz * dz;
  bx -= p * dx; by -= p * dy; bz -= p * dz;
  let bl = Math.sqrt(bx * bx + by * by + bz * bz);
  if (!(bl > 1e-6)) {
    // bend parallel to the chain: use world forward (or left) projected
    bx = 0; by = 0; bz = 1;
    p = dz;
    bx -= p * dx; by -= p * dy; bz -= p * dz;
    bl = Math.sqrt(bx * bx + by * by + bz * bz);
    if (!(bl > 1e-6)) { bx = 1; by = 0; bz = 0; p = dx; bx -= p * dx; by -= p * dy; bz -= p * dz; bl = Math.sqrt(bx * bx + by * by + bz * bz); }
  }
  bx /= bl; by /= bl; bz /= bl;
  // angle at the root between chain and first bone (law of cosines)
  let ca = (l1 * l1 + d * d - l2 * l2) / (2 * l1 * d);
  if (ca > 1) ca = 1;
  if (ca < -1) ca = -1;
  const sa = Math.sqrt(1 - ca * ca);
  outMid[mo] = root[ro]! + l1 * (ca * dx + sa * bx);
  outMid[mo + 1] = root[ro + 1]! + l1 * (ca * dy + sa * by);
  outMid[mo + 2] = root[ro + 2]! + l1 * (ca * dz + sa * bz);
  outEnd[eo2] = root[ro]! + d * dx;
  outEnd[eo2 + 1] = root[ro + 1]! + d * dy;
  outEnd[eo2 + 2] = root[ro + 2]! + d * dz;
  let ci = (l1 * l1 + l2 * l2 - d * d) / (2 * l1 * l2);
  if (ci > 1) ci = 1;
  if (ci < -1) ci = -1;
  result.interior = Math.acos(ci);
  return result;
}

/**
 * Orthonormal frame from a y axis (exact, y[yo..]) and an approximate z axis (z[zo..], orthogonalised), x = y × z.
 * (Vectors are passed in arrays, not as numbers, so V8 does not box computed doubles at the call.)
 * Writes the column-major matrix into m. Falls back to a perpendicular z when z ∥ y.
 */
export function frameFromYZ(y: ArrayLike<number>, yo: number, z: ArrayLike<number>, zo: number, m: Float64Array): void {
  let yx = y[yo]!, yy = y[yo + 1]!, yz = y[yo + 2]!;
  let zx = z[zo]!, zy = z[zo + 1]!, zz = z[zo + 2]!;
  let l = Math.sqrt(yx * yx + yy * yy + yz * yz);
  if (!(l > 1e-12)) { yx = 0; yy = 1; yz = 0; l = 1; }
  yx /= l; yy /= l; yz /= l;
  let p = zx * yx + zy * yy + zz * yz;
  zx -= p * yx; zy -= p * yy; zz -= p * yz;
  l = Math.sqrt(zx * zx + zy * zy + zz * zz);
  if (!(l > 1e-9)) {
    // any perpendicular
    if (Math.abs(yx) < 0.9) { zx = 1; zy = 0; zz = 0; } else { zx = 0; zy = 0; zz = 1; }
    p = zx * yx + zy * yy + zz * yz;
    zx -= p * yx; zy -= p * yy; zz -= p * yz;
    l = Math.sqrt(zx * zx + zy * zy + zz * zz);
  }
  zx /= l; zy /= l; zz /= l;
  m[0] = yy * zz - yz * zy;
  m[1] = yz * zx - yx * zz;
  m[2] = yx * zy - yy * zx;
  m[3] = yx; m[4] = yy; m[5] = yz;
  m[6] = zx; m[7] = zy; m[8] = zz;
}

/** Same with an exact x axis and an approximate y axis: z = x × y, y re-orthogonalised. */
export function frameFromXY(x: ArrayLike<number>, xo: number, y: ArrayLike<number>, yo: number, m: Float64Array): void {
  let xx = x[xo]!, xy = x[xo + 1]!, xz = x[xo + 2]!;
  let yx = y[yo]!, yy = y[yo + 1]!, yz = y[yo + 2]!;
  let l = Math.sqrt(xx * xx + xy * xy + xz * xz);
  if (!(l > 1e-12)) { xx = 1; xy = 0; xz = 0; l = 1; }
  xx /= l; xy /= l; xz /= l;
  const p = yx * xx + yy * xy + yz * xz;
  yx -= p * xx; yy -= p * xy; yz -= p * xz;
  l = Math.sqrt(yx * yx + yy * yy + yz * yz);
  if (!(l > 1e-9)) {
    if (Math.abs(xy) < 0.9) { yx = 0; yy = 1; yz = 0; } else { yx = 0; yy = 0; yz = 1; }
    const q = yx * xx + yy * xy + yz * xz;
    yx -= q * xx; yy -= q * xy; yz -= q * xz;
    l = Math.sqrt(yx * yx + yy * yy + yz * yz);
  }
  yx /= l; yy /= l; yz /= l;
  m[0] = xx; m[1] = xy; m[2] = xz;
  m[3] = yx; m[4] = yy; m[5] = yz;
  m[6] = xy * yz - xz * yy;
  m[7] = xz * yx - xx * yz;
  m[8] = xx * yy - xy * yx;
}

/** Unit quaternion (x, y, z, w) of a column-major rotation matrix, written at q[o]. */
export function quatFromMatrix(m: ArrayLike<number>, q: Float64Array | Float32Array, o: number): void {
  // m(r, c) = m[c * 3 + r]
  const m00 = m[0]!, m10 = m[1]!, m20 = m[2]!;
  const m01 = m[3]!, m11 = m[4]!, m21 = m[5]!;
  const m02 = m[6]!, m12 = m[7]!, m22 = m[8]!;
  const tr = m00 + m11 + m22;
  let x: number, y: number, z: number, w: number;
  if (tr > 0) {
    const s = Math.sqrt(tr + 1) * 2;
    w = 0.25 * s; x = (m21 - m12) / s; y = (m02 - m20) / s; z = (m10 - m01) / s;
  } else if (m00 > m11 && m00 > m22) {
    const s = Math.sqrt(1 + m00 - m11 - m22) * 2;
    w = (m21 - m12) / s; x = 0.25 * s; y = (m01 + m10) / s; z = (m02 + m20) / s;
  } else if (m11 > m22) {
    const s = Math.sqrt(1 + m11 - m00 - m22) * 2;
    w = (m02 - m20) / s; x = (m01 + m10) / s; y = 0.25 * s; z = (m12 + m21) / s;
  } else {
    const s = Math.sqrt(1 + m22 - m00 - m11) * 2;
    w = (m10 - m01) / s; x = (m02 + m20) / s; y = (m12 + m21) / s; z = 0.25 * s;
  }
  const l = Math.sqrt(x * x + y * y + z * z + w * w);
  if (w < 0) { x = -x; y = -y; z = -z; w = -w; }
  q[o] = x / l; q[o + 1] = y / l; q[o + 2] = z / l; q[o + 3] = w / l;
}

/** Column-major rotation matrix of the unit quaternion at q[o]. */
export function matrixFromQuat(q: ArrayLike<number>, o: number, m: Float64Array): void {
  const x = q[o]!, y = q[o + 1]!, z = q[o + 2]!, w = q[o + 3]!;
  const xx = x * x, yy = y * y, zz = z * z, xy = x * y, xz = x * z, yz = y * z, wx = w * x, wy = w * y, wz = w * z;
  m[0] = 1 - 2 * (yy + zz); m[1] = 2 * (xy + wz); m[2] = 2 * (xz - wy);
  m[3] = 2 * (xy - wz); m[4] = 1 - 2 * (xx + zz); m[5] = 2 * (yz + wx);
  m[6] = 2 * (xz + wy); m[7] = 2 * (yz - wx); m[8] = 1 - 2 * (xx + yy);
}

/** out = a · b for column-major 3×3 (out must not alias a or b). */
export function mat3Mul(a: ArrayLike<number>, b: ArrayLike<number>, out: Float64Array): void {
  for (let c = 0; c < 3; c++) {
    const b0 = b[c * 3]!, b1 = b[c * 3 + 1]!, b2 = b[c * 3 + 2]!;
    out[c * 3] = a[0]! * b0 + a[3]! * b1 + a[6]! * b2;
    out[c * 3 + 1] = a[1]! * b0 + a[4]! * b1 + a[7]! * b2;
    out[c * 3 + 2] = a[2]! * b0 + a[5]! * b1 + a[8]! * b2;
  }
}

/** out = aᵀ · b (out must not alias a or b). */
export function mat3MulTN(a: ArrayLike<number>, b: ArrayLike<number>, out: Float64Array): void {
  for (let c = 0; c < 3; c++) {
    const b0 = b[c * 3]!, b1 = b[c * 3 + 1]!, b2 = b[c * 3 + 2]!;
    out[c * 3] = a[0]! * b0 + a[1]! * b1 + a[2]! * b2;
    out[c * 3 + 1] = a[3]! * b0 + a[4]! * b1 + a[5]! * b2;
    out[c * 3 + 2] = a[6]! * b0 + a[7]! * b1 + a[8]! * b2;
  }
}
