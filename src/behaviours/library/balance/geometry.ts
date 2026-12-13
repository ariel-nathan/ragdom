/**
 * Horizontal-plane geometry for the balance controller (x, z pairs; y is up).
 * Allocation-free: results go into caller-owned Float64Arrays. Points and
 * directions are passed in arrays (not as loose numbers) wherever the callers
 * compute them, so V8 does not box doubles at non-inlined calls.
 */

/** Oriented foot rectangle: centre (cx, cz), forward unit (fx, fz), half extents (hx lateral, hz along forward). */
export interface FootRect {
  cx: number;
  cz: number;
  fx: number;
  fz: number;
  hx: number;
  hz: number;
}

export function makeRect(): FootRect {
  return { cx: 0, cz: 0, fx: 0, fz: 1, hx: 0.045, hz: 0.13 };
}

/**
 * Signed distance from point p (xz in p[po], p[po+1]) to the rectangle shrunk by
 * `margin`: positive inside. Exact outside (Euclidean), exact inside (distance to the nearest edge).
 */
export function rectSignedDistance(r: FootRect, p: ArrayLike<number>, po: number, margin: number): number {
  const dx = p[po]! - r.cx, dz = p[po + 1]! - r.cz;
  // local: lateral = (−fz, fx)·d (left of forward when looking from above with y up: left = up × forward = (fz, 0, −fx))
  const lat = dx * r.fz - dz * r.fx;
  const lon = dx * r.fx + dz * r.fz;
  const hx = Math.max(0, r.hx - margin), hz = Math.max(0, r.hz - margin);
  const ox = Math.abs(lat) - hx, oz = Math.abs(lon) - hz;
  if (ox <= 0 && oz <= 0) return -Math.max(ox, oz);
  const ex = ox > 0 ? ox : 0, ez = oz > 0 ? oz : 0;
  return -Math.sqrt(ex * ex + ez * ez);
}

/** Closest point to p inside the rectangle shrunk by `margin`, written to out[oo], out[oo+1]. */
export function rectClamp(r: FootRect, p: ArrayLike<number>, po: number, margin: number, out: Float64Array, oo: number): void {
  const dx = p[po]! - r.cx, dz = p[po + 1]! - r.cz;
  let lat = dx * r.fz - dz * r.fx;
  let lon = dx * r.fx + dz * r.fz;
  const hx = Math.max(0, r.hx - margin), hz = Math.max(0, r.hz - margin);
  if (lat > hx) lat = hx; else if (lat < -hx) lat = -hx;
  if (lon > hz) lon = hz; else if (lon < -hz) lon = -hz;
  // back: d = lat·(fz, −fx) + lon·(fx, fz)
  out[oo] = r.cx + lat * r.fz + lon * r.fx;
  out[oo + 1] = r.cz - lat * r.fx + lon * r.fz;
}

/**
 * Signed distance from p to a convex polygon (n vertices as x,z pairs in `poly`,
 * either winding): positive inside (distance to the nearest edge line), negative
 * outside (Euclidean distance to the polygon). n < 3 degenerates gracefully:
 * n = 2 → negative distance to the segment, n = 1 → to the point, n = 0 → -Infinity.
 */
export function polygonSignedDistance(poly: ArrayLike<number>, n: number, p: ArrayLike<number>, po: number): number {
  polygonSignedDistanceW(poly, n, p, po);
  return GEOM[0]!;
}

/**
 * Scalar results of the allocation-free variants (a double returned from a call that is not
 * inlined is boxed on the heap; the per-frame code reads results from here instead).
 */
export const GEOM = new Float64Array(2);

/** polygonSignedDistance writing its result to GEOM[0]. */
export function polygonSignedDistanceW(poly: ArrayLike<number>, n: number, p: ArrayLike<number>, po: number): void {
  const px = p[po]!, pz = p[po + 1]!;
  if (n <= 0) { GEOM[0] = -Infinity; return; }
  if (n === 1) { const dx = px - poly[0]!, dz = pz - poly[1]!; GEOM[0] = -Math.sqrt(dx * dx + dz * dz); return; }
  // orientation
  let area = 0;
  for (let i = 0; i < n; i++) {
    const j = i + 1 === n ? 0 : i + 1;
    area += poly[2 * i]! * poly[2 * j + 1]! - poly[2 * j]! * poly[2 * i + 1]!;
  }
  const s = area >= 0 ? 1 : -1;
  let inside = n >= 3;
  let minIn = Infinity;
  let minSeg = Infinity;
  for (let i = 0; i < n; i++) {
    const j = i + 1 === n ? 0 : i + 1;
    const ax = poly[2 * i]!, az = poly[2 * i + 1]!;
    const ex = poly[2 * j]! - ax, ez = poly[2 * j + 1]! - az;
    const len = Math.sqrt(ex * ex + ez * ez);
    if (len < 1e-9) continue;
    const wx = px - ax, wz = pz - az;
    // signed distance to the edge line, positive toward the interior
    const d = (s * (ex * wz - ez * wx)) / len;
    if (d < 0) inside = false;
    if (d < minIn) minIn = d;
    let t = (wx * ex + wz * ez) / (len * len);
    if (t < 0) t = 0; else if (t > 1) t = 1;
    const qx = ax + t * ex - px, qz = az + t * ez - pz;
    const ds = Math.sqrt(qx * qx + qz * qz);
    if (ds < minSeg) minSeg = ds;
  }
  GEOM[0] = inside ? minIn : -minSeg;
}

/**
 * A point inside the polygon at least `margin` from its edges, close to p:
 * p itself if it already is; otherwise the nearest boundary point moved toward
 * the centroid by `margin` (approximate, adequate for small margins). out[oo..oo+1].
 */
export function polygonClampInside(poly: ArrayLike<number>, n: number, p: ArrayLike<number>, po: number, margin: number, out: Float64Array, oo: number): void {
  const px = p[po]!, pz = p[po + 1]!;
  if (n <= 0) { out[oo] = px; out[oo + 1] = pz; return; }
  let cx = 0, cz = 0;
  for (let i = 0; i < n; i++) { cx += poly[2 * i]!; cz += poly[2 * i + 1]!; }
  cx /= n; cz /= n;
  if (n >= 3) polygonSignedDistanceW(poly, n, p, po);
  if (n >= 3 && GEOM[0]! >= margin) { out[oo] = px; out[oo + 1] = pz; return; }
  // nearest boundary point
  let bx = poly[0]!, bz = poly[1]!, best = Infinity;
  for (let i = 0; i < n; i++) {
    const j = i + 1 === n ? 0 : i + 1;
    const ax = poly[2 * i]!, az = poly[2 * i + 1]!;
    const ex = poly[2 * j]! - ax, ez = poly[2 * j + 1]! - az;
    const l2 = ex * ex + ez * ez;
    let t = l2 > 1e-18 ? ((px - ax) * ex + (pz - az) * ez) / l2 : 0;
    if (t < 0) t = 0; else if (t > 1) t = 1;
    const qx = ax + t * ex, qz = az + t * ez;
    const d = (qx - px) * (qx - px) + (qz - pz) * (qz - pz);
    if (d < best) { best = d; bx = qx; bz = qz; }
  }
  const tx = cx - bx, tz = cz - bz;
  const tl = Math.sqrt(tx * tx + tz * tz);
  const k = tl > 1e-9 ? Math.min(margin, tl) / tl : 0;
  out[oo] = bx + tx * k;
  out[oo + 1] = bz + tz * k;
}

/** Signed angle (rad) from horizontal direction a to b (both x,z unit vectors), positive toward +X from +Z (heading sense). */
export function yawOf(fx: number, fz: number): number {
  return Math.atan2(fx, fz);
}

/** Wrap an angle to (−π, π]. */
export function wrapPi(a: number): number {
  while (a > Math.PI) a -= 2 * Math.PI;
  while (a <= -Math.PI) a += 2 * Math.PI;
  return a;
}

export function clamp(x: number, lo: number, hi: number): number {
  return x < lo ? lo : x > hi ? hi : x;
}

/** Minimum-jerk interpolation 10s³ − 15s⁴ + 6s⁵ on [0, 1]. */
export function minJerk(s: number): number {
  if (s <= 0) return 0;
  if (s >= 1) return 1;
  return s * s * s * (10 + s * (-15 + 6 * s));
}

/** Smoothstep on [0, 1]. */
export function smooth01(s: number): number {
  if (s <= 0) return 0;
  if (s >= 1) return 1;
  return s * s * (3 - 2 * s);
}

/** The 4 corners of a rectangle (x,z pairs) into out starting at pair index `k` (8 floats). */
export function rectCorners(r: FootRect, out: Float64Array, k: number): void {
  // left = (fz, −fx)
  const lx = r.fz * r.hx, lz = -r.fx * r.hx;
  const fx = r.fx * r.hz, fz = r.fz * r.hz;
  const o = 2 * k;
  out[o] = r.cx + fx + lx; out[o + 1] = r.cz + fz + lz;
  out[o + 2] = r.cx + fx - lx; out[o + 3] = r.cz + fz - lz;
  out[o + 4] = r.cx - fx - lx; out[o + 5] = r.cz - fz - lz;
  out[o + 6] = r.cx - fx + lx; out[o + 7] = r.cz - fz + lz;
}

/**
 * Convex hull (gift wrapping) of n points (x,z pairs in pts) into hull; returns the
 * vertex count (counter-clockwise in the x-z plane by the cross-product sign used).
 * `used` is scratch of length ≥ n. Collinear points are dropped. Allocation-free.
 */
export function convexHull(pts: Float64Array, n: number, hull: Float64Array, used: Uint8Array): number {
  if (n <= 0) return 0;
  // leftmost (min x, then min z)
  let start = 0;
  for (let i = 1; i < n; i++) {
    if (pts[2 * i]! < pts[2 * start]! || (pts[2 * i] === pts[2 * start] && pts[2 * i + 1]! < pts[2 * start + 1]!)) start = i;
  }
  for (let i = 0; i < n; i++) used[i] = 0;
  let count = 0;
  let cur = start;
  for (let guard = 0; guard <= n; guard++) {
    hull[2 * count] = pts[2 * cur]!;
    hull[2 * count + 1] = pts[2 * cur + 1]!;
    count++;
    used[cur] = 1;
    let next = cur === 0 ? 1 : 0;
    for (let i = 0; i < n; i++) {
      if (i === cur) continue;
      const ax = pts[2 * next]! - pts[2 * cur]!, az = pts[2 * next + 1]! - pts[2 * cur + 1]!;
      const bx = pts[2 * i]! - pts[2 * cur]!, bz = pts[2 * i + 1]! - pts[2 * cur + 1]!;
      const cr = ax * bz - az * bx;
      // pick the most clockwise candidate (keeps the hull on one side); farther wins on ties
      if (cr < -1e-12 || (Math.abs(cr) <= 1e-12 && bx * bx + bz * bz > ax * ax + az * az)) next = i;
    }
    cur = next;
    if (cur === start || count >= n) break;
  }
  return count;
}
