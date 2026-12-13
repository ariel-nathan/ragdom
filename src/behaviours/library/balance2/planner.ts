/**
 * bodyBalanceB step planner: pure functions on preallocated inputs (no allocation, no controller state).
 *
 * Conventions as in controller.ts: horizontal vectors are (x, z); heading frame forward (fx, fz),
 * left (fz, −fx). `side` is +1 when the left foot swings (it lands to the left of the stance foot), −1 for the right.
 */
import { makeRect, type Rect } from './geometry.js';

/** Everything the foothold planner reads. Create once with createStepPlanInput and overwrite the fields. */
export interface StepPlanInput {
  /** Stance sole rectangle (centre, forward direction, half extents). */
  readonly stance: Rect;
  /** Stance sole centre (x, z) the step is measured from. */
  sx: number;
  sz: number;
  /** Planning capture point (x, z). */
  xix: number;
  xiz: number;
  /** LIP natural frequency sqrt(g / h), 1/s. */
  omega: number;
  /** Swing time left, s. */
  T: number;
  /** Heading forward unit vector (x, z). */
  hfx: number;
  hfz: number;
  /** +1: left foot swings, −1: right foot swings. */
  side: number;
  /** Horizontal COM speed (m/s) and strength factor (1 = full strength). */
  speed: number;
  weakness: number;
  /** COP margin inside the sole along it and across it (m) for the prediction. */
  copMargin: number;
  predMargin: number;
  /** Touchdown at this fraction of the swing time, plus `delay` s (sensor delay). */
  tdFrac: number;
  delay: number;
  /** Overshoot beyond the capture point: along the heading (plus 0.02 per m/s of speed, to 1.5 m/s) and across. */
  overshoot: number;
  overLat: number;
  /** Stance width limits and the longest step (scaled by 0.6 + 0.4·weakness). */
  minWidth: number;
  maxWidth: number;
  maxStepLength: number;
}

/** Planner result: the landing point, the predicted capture point at touchdown and how far the landing falls short. */
export interface StepPlan {
  x: number;
  z: number;
  /** Capture point at touchdown with the COP held on the stance foot (x, z). */
  tdx: number;
  tdz: number;
  /** COP the prediction holds on the stance sole (x, z). */
  copx: number;
  copz: number;
  /** Distance from the reachable landing point to the ideal one (capture point plus overshoot), m. */
  shortfall: number;
}

export function createStepPlanInput(hx: number, hz: number): StepPlanInput {
  // the 0.5 literals give V8 double field representations (writes stay unboxed)
  return {
    stance: makeRect(hx, hz), sx: 0.5, sz: 0.5, xix: 0.5, xiz: 0.5, omega: 3.2, T: 0.36, hfx: 0.5, hfz: 0.5, side: 1,
    speed: 0.5, weakness: 1.5, copMargin: 0.02, predMargin: 0.035, tdFrac: 0.88, delay: 1 / 60, overshoot: 0.02, overLat: 0.07,
    minWidth: 0.14, maxWidth: 0.7, maxStepLength: 0.75,
  };
}

export function createStepPlan(): StepPlan {
  return { x: 0.5, z: 0.5, tdx: 0.5, tdz: 0.5, copx: 0.5, copz: 0.5, shortfall: 0.5 };
}

/**
 * Foothold from the capture point at touchdown. The centre of pressure is held on the stance sole as close to
 * ξ as the sole allows (with a margin), ξ is extrapolated over the time to touchdown, an overshoot is added
 * (larger across: the narrow sole must end up with the capture point between the feet), and the result is
 * constrained in the heading frame: no crossing (at least minWidth to the side), at most maxWidth, and the
 * reach limit (backward steps 0.7 of it).
 */
export function planFoothold(p: StepPlanInput, out: StepPlan): void {
  const fx = p.hfx, fz = p.hfz, lx = fz, lz = -fx;
  const r = p.stance;
  {
    const dx0 = p.xix - r.cx, dz0 = p.xiz - r.cz;
    const a = Math.min(Math.max(dx0 * r.fx + dz0 * r.fz, -(r.hz - p.copMargin)), r.hz - p.copMargin);
    const b = Math.min(Math.max(dx0 * r.fz - dz0 * r.fx, -(r.hx - p.predMargin)), r.hx - p.predMargin);
    out.copx = r.cx + r.fx * a + r.fz * b; out.copz = r.cz + r.fz * a - r.fx * b;
  }
  const ttd = p.T * p.tdFrac + p.delay;
  const e = Math.exp(p.omega * ttd);
  const tx = out.copx + (p.xix - out.copx) * e, tz = out.copz + (p.xiz - out.copz) * e;
  out.tdx = tx; out.tdz = tz;
  let ux = tx - out.copx, uz = tz - out.copz;
  const ul = Math.sqrt(ux * ux + uz * uz);
  if (ul > 1e-6) { ux /= ul; uz /= ul; } else { ux = fx; uz = fz; }
  const ulat = ux * lx + uz * lz, ulon = ux * fx + uz * fz;
  const oLon = p.overshoot + 0.02 * Math.min(1.5, p.speed), oLat = p.overLat;
  const ox = ulat * oLat * lx + ulon * oLon * fx, oz = ulat * oLat * lz + ulon * oLon * fz;
  const dx = tx + ox, dz = tz + oz;
  const sg = p.side;
  let lat = ((dx - p.sx) * lx + (dz - p.sz) * lz) * sg;
  let lon = (dx - p.sx) * fx + (dz - p.sz) * fz;
  if (lat < p.minWidth) lat = p.minWidth;
  if (lat > p.maxWidth) lat = p.maxWidth;
  const maxL = p.maxStepLength * (0.6 + 0.4 * p.weakness);
  if (lon > maxL) lon = maxL;
  if (lon < -0.7 * maxL) lon = -0.7 * maxL;
  const len = Math.sqrt(lat * lat + lon * lon);
  if (len > maxL) { const k = maxL / len; lat *= k; lon *= k; if (lat < p.minWidth) lat = p.minWidth; }
  out.x = p.sx + sg * lx * lat + fx * lon;
  out.z = p.sz + sg * lz * lat + fz * lon;
  out.shortfall = Math.sqrt((out.x - dx) * (out.x - dx) + (out.z - dz) * (out.z - dz));
}
