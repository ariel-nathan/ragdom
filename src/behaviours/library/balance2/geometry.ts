/**
 * Planar geometry for bodyBalanceB (x, z pairs; allocation-free).
 * Polygons are convex, counter-clockwise seen from above (+Y), stored as x,z pairs.
 */

export interface Rect {
  /** Centre and forward unit direction (x, z); half extents across (hx) and along (hz). */
  cx: number;
  cz: number;
  fx: number;
  fz: number;
  hx: number;
  hz: number;
}

export function makeRect(hx: number, hz: number): Rect {
  return { cx: 0, cz: 0, fx: 0, fz: 1, hx, hz };
}

export function clamp(x: number, lo: number, hi: number): number {
  return x < lo ? lo : x > hi ? hi : x;
}

export function smooth01(u: number): number {
  const t = u < 0 ? 0 : u > 1 ? 1 : u;
  return t * t * (3 - 2 * t);
}

export function minJerk(u: number): number {
  const t = u < 0 ? 0 : u > 1 ? 1 : u;
  return t * t * t * (10 + t * (-15 + 6 * t));
}

export function minJerkVel(u: number): number {
  const t = u < 0 ? 0 : u > 1 ? 1 : u;
  return 30 * t * t * (1 - t) * (1 - t);
}

export function minJerkAcc(u: number): number {
  const t = u < 0 ? 0 : u > 1 ? 1 : u;
  return 60 * t * (1 - t) * (1 - 2 * t);
}

/**
 * One frame of the controller's shaped single-support descent (BALANCE_B_TUNING.descA): the new descent speed (m/s, >= 0, downward)
 * for remaining drop `d` (m, profile height minus goal), current speed `v`, acceleration bound `a` (m/s^2) and frame `dt` (s).
 * Bang-bang: accelerate while the stopping distance v^2/2a is short of d, brake otherwise, never faster than sqrt(2ad) + a dt.
 * The caller then lowers the profile height by (new speed) * dt. Pure; the controller and descentTime both use it.
 */
export function descentStepV(d: number, v: number, a: number, dt: number): number {
  let nv = d > 0 && v * v < 2 * a * d ? v + a * dt : Math.max(0, v - a * dt);
  if (d > 0) nv = Math.min(nv, Math.sqrt(2 * a * d) + a * dt);
  return nv;
}

/** Arrival tolerance of descentTime (m): the profile counts as arrived within this of the goal. */
export const DESCENT_ARRIVE = 0.002;

/**
 * Time (s) for the controller's supported descent to lower the pelvis height command by `dh` (m) from the current state, replaying the
 * controller's per-frame integration (descentStepV) exactly: no side effects, no allocation.
 *   pelvisY  measured pelvis height (m)
 *   descY    current descent profile height (m); NaN when no descent is running (it then starts at pelvisY, as the controller does with
 *            descRef > 0, at speed 0)
 *   descV    current descent speed (m/s, downward >= 0; ignored when descY is NaN)
 *   dh       drop of the goal below pelvisY (m): goal = pelvisY - dh
 *   descA    acceleration bound (m/s^2; BALANCE_B_TUNING.descA, or the step-down value from descentAccel)
 *   descRef  BALANCE_B_TUNING.descRef: the command is max(profile, pelvisY - descRef), so with descRef > 0 the command never leads the
 *            measured pelvis by more than descRef; the time returned is the profile's (the command's) arrival, which the measured pelvis
 *            reaches about descRef / (arrival speed) later at most when it lags
 *   dt       controller frame (s)
 * Returns 0 when the goal is already reached, Infinity when descA <= 0 or it would take longer than maxT seconds.
 */
export function descentTime(pelvisY: number, descY: number, descV: number, dh: number, descA: number, descRef: number, dt: number, maxT = 3): number {
  const goal = pelvisY - dh;
  let y = descY === descY ? descY : pelvisY;
  let v = descY === descY ? Math.max(0, descV) : 0;
  // with descRef = 0 the controller starts a new profile at the pose-target height, not the measured one: pass that as descY (descV 0)
  void descRef;
  if (y - goal <= DESCENT_ARRIVE) return 0;
  if (!(descA > 0) || !(dt > 0)) return Infinity;
  const n = Math.ceil(maxT / dt);
  for (let i = 1; i <= n; i++) {
    v = descentStepV(y - goal, v, descA, dt);
    y -= v * dt;
    if (y - goal <= DESCENT_ARRIVE) return i * dt;
  }
  return Infinity;
}

export function wrapPi(a: number): number {
  while (a > Math.PI) a -= 2 * Math.PI;
  while (a < -Math.PI) a += 2 * Math.PI;
  return a;
}

/** Closest point of the rect shrunk by `margin` to (px, pz), into out[0..1]. */
export function clampToRect(r: Rect, px: number, pz: number, margin: number, out: Float64Array): void {
  ARG[0] = px; ARG[1] = pz; ARG[2] = margin;
  clampToRectA(r, ARG, out);
}

/**
 * Hot-path variants take their numeric inputs in a Float64Array (`a`) and write results to `out`:
 * V8 boxes doubles passed as call arguments or returned from calls it does not inline (allocation-free update).
 */
const ARG = new Float64Array(8);

/** clampToRect with a = [px, pz, margin]. */
export function clampToRectA(r: Rect, args: Float64Array, out: Float64Array): void {
  // rect axes: forward f, left l = (fz, −fx)
  const dx = args[0]! - r.cx, dz = args[1]! - r.cz;
  let a = dx * r.fx + dz * r.fz;
  let b = dx * r.fz - dz * r.fx;
  const hz = Math.max(0, r.hz - args[2]!), hx = Math.max(0, r.hx - args[2]!);
  a = Math.min(Math.max(a, -hz), hz);
  b = Math.min(Math.max(b, -hx), hx);
  out[0] = r.cx + r.fx * a + r.fz * b;
  out[1] = r.cz + r.fz * a - r.fx * b;
}

/** The 4 corners of a rect into pts at offset o (8 floats). */
export function rectCorners(r: Rect, pts: Float64Array, o: number): void {
  const lx = r.fz, lz = -r.fx;
  let k = o;
  for (let i = 0; i < 4; i++) {
    const sa = i === 0 || i === 1 ? 1 : -1;
    const sb = i === 0 || i === 3 ? 1 : -1;
    pts[k++] = r.cx + r.fx * r.hz * sa + lx * r.hx * sb;
    pts[k++] = r.cz + r.fz * r.hz * sa + lz * r.hx * sb;
  }
}

/** Convex hull (CCW seen from +Y, i.e. in the x–z plane with +x → −z turning) of 1–2 rects into out; returns the vertex count. */
export function hullOfRects(a: Rect, b: Rect | null, out: Float64Array, pts: Float64Array, used: Uint8Array): number {
  rectCorners(a, pts, 0);
  let n = 4;
  if (b) { rectCorners(b, pts, 8); n = 8; }
  return convexHull(pts, n, out, used);
}

/**
 * Gift-wrapping hull of n points (x,z pairs). Orientation: counter-clockwise when seen from
 * above (+Y looking down), which in (x, z) coordinates means cross((b−a),(c−a)) = dx1·dz2 − dz1·dx2 < 0
 * for a left turn. Collinear points are dropped.
 */
export function convexHull(pts: Float64Array, n: number, out: Float64Array, used: Uint8Array): number {
  for (let i = 0; i < n; i++) used[i] = 0;
  // start: smallest x (then smallest z)
  let start = 0;
  for (let i = 1; i < n; i++) {
    if (pts[2 * i]! < pts[2 * start]! || (pts[2 * i] === pts[2 * start] && pts[2 * i + 1]! < pts[2 * start + 1]!)) start = i;
  }
  let m = 0;
  let cur = start;
  for (let guard = 0; guard <= n; guard++) {
    out[2 * m] = pts[2 * cur]!; out[2 * m + 1] = pts[2 * cur + 1]!; m++;
    let next = cur === 0 ? 1 : 0;
    for (let i = 0; i < n; i++) {
      if (i === cur) continue;
      const ax = pts[2 * next]! - pts[2 * cur]!, az = pts[2 * next + 1]! - pts[2 * cur + 1]!;
      const bx = pts[2 * i]! - pts[2 * cur]!, bz = pts[2 * i + 1]! - pts[2 * cur + 1]!;
      const c = ax * bz - az * bx;
      // keep the most "clockwise in x-z" candidate so the walk is CCW seen from above
      if (c > 1e-12 || (Math.abs(c) <= 1e-12 && bx * bx + bz * bz > ax * ax + az * az)) next = i;
    }
    cur = next;
    if (cur === start || m >= 8) break;
  }
  return m;
}

/**
 * Signed distance from (px, pz) to the boundary of a convex polygon (positive inside).
 * Works for either orientation.
 */
export function polygonDistance(poly: Float64Array, n: number, px: number, pz: number): number {
  ARG[0] = px; ARG[1] = pz;
  polygonDistanceA(poly, n, ARG, ARG, 2);
  return ARG[2]!;
}

/** polygonDistance with args = [px, pz]; result written to out[o]. */
export function polygonDistanceA(poly: Float64Array, n: number, args: Float64Array, out: Float64Array, o: number): void {
  const px = args[0]!, pz = args[1]!;
  if (n < 3) { out[o] = -Infinity; return; }
  // orientation sign from the area
  let area = 0;
  for (let i = 0; i < n; i++) {
    const j = (i + 1) % n;
    area += poly[2 * i]! * poly[2 * j + 1]! - poly[2 * j]! * poly[2 * i + 1]!;
  }
  const sgn = area > 0 ? 1 : -1;
  let inside = true;
  let best = Infinity;
  for (let i = 0; i < n; i++) {
    const j = (i + 1) % n;
    const ax = poly[2 * i]!, az = poly[2 * i + 1]!;
    const ex = poly[2 * j]! - ax, ez = poly[2 * j + 1]! - az;
    const len = Math.sqrt(ex * ex + ez * ez);
    if (len < 1e-9) continue;
    // inward normal distance
    const d = sgn * (ex * (pz - az) - ez * (px - ax)) / len;
    if (d < 0) inside = false;
    // distance to the segment
    let t = ((px - ax) * ex + (pz - az) * ez) / (len * len);
    t = t < 0 ? 0 : t > 1 ? 1 : t;
    const qx = ax + ex * t - px, qz = az + ez * t - pz;
    const ds = Math.sqrt(qx * qx + qz * qz);
    if (ds < best) best = ds;
  }
  out[o] = inside ? best : -best;
}

/** Closest point to (px, pz) inside the polygon shrunk by `margin` (approximate for margins), into out. */
export function polygonClamp(poly: Float64Array, n: number, px: number, pz: number, margin: number, out: Float64Array): void {
  ARG[0] = px; ARG[1] = pz; ARG[2] = margin;
  polygonClampA(poly, n, ARG, out);
}

/** polygonClamp with args = [px, pz, margin]. */
export function polygonClampA(poly: Float64Array, n: number, args: Float64Array, out: Float64Array): void {
  const px = args[0]!, pz = args[1]!, margin = args[2]!;
  if (n < 3) { out[0] = px; out[1] = pz; return; }
  let cx = 0, cz = 0;
  for (let i = 0; i < n; i++) { cx += poly[2 * i]!; cz += poly[2 * i + 1]!; }
  cx /= n; cz /= n;
  let x = px, z = pz;
  // project onto each shrunk half-plane, a few passes (exact for points near one edge)
  let area = 0;
  for (let i = 0; i < n; i++) {
    const j = (i + 1) % n;
    area += poly[2 * i]! * poly[2 * j + 1]! - poly[2 * j]! * poly[2 * i + 1]!;
  }
  const sgn = area > 0 ? 1 : -1;
  for (let pass = 0; pass < 3; pass++) {
    for (let i = 0; i < n; i++) {
      const j = (i + 1) % n;
      const ax = poly[2 * i]!, az = poly[2 * i + 1]!;
      const ex = poly[2 * j]! - ax, ez = poly[2 * j + 1]! - az;
      const len = Math.sqrt(ex * ex + ez * ez);
      if (len < 1e-9) continue;
      const nx = -sgn * ez / len, nz = sgn * ex / len; // inward normal
      const cd = (cx - ax) * nx + (cz - az) * nz;
      const m = Math.min(margin, cd * 0.9);
      const d = (x - ax) * nx + (z - az) * nz - m;
      if (d < 0) { x -= d * nx; z -= d * nz; }
    }
  }
  out[0] = x; out[1] = z;
}

/**
 * Linear-inverted-pendulum capture point after T seconds with the COP held at (cx, cz):
 * xi(T) = c + (xi0 - c) * e^(omega T). Writes (x, z) to out.
 */
export function capturePointAt(cx: number, cz: number, xix: number, xiz: number, omega: number, T: number, out: Float64Array): void {
  ARG[0] = cx; ARG[1] = cz; ARG[2] = xix; ARG[3] = xiz; ARG[4] = omega; ARG[5] = T;
  capturePointAtA(ARG, out);
}

/** capturePointAt with args = [cx, cz, xix, xiz, omega, T]. */
export function capturePointAtA(args: Float64Array, out: Float64Array): void {
  const cx = args[0]!, cz = args[1]!;
  const e = Math.exp(args[4]! * args[5]!);
  out[0] = cx + (args[2]! - cx) * e;
  out[1] = cz + (args[3]! - cz) * e;
}
