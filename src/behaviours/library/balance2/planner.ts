/**
 * bodyBalanceB step planner: pure functions on preallocated inputs (no allocation, no controller state).
 *
 * Conventions as in controller.ts: horizontal vectors are (x, z); heading frame forward (fx, fz),
 * left (fz, −fx). `side` is +1 when the left foot swings (it lands to the left of the stance foot), −1 for the right.
 *
 * Interface for the execution layer, swing over uneven ground (ledges, steps down, boxes) — proposed, not yet
 * implemented: the planner (or planTarget's caller) fills a ground profile along the straight swing path from
 * lift-off (wx, wz) to the landing point (x, z) by raycasting down at PROFILE_N evenly spaced points
 * (s = 0 at lift-off … 1 at landing), using the same probe as probeGround:
 *
 *   interface SwingGroundProfile {
 *     n: number;                 // samples used (≤ PROFILE_N = 8)
 *     s: Float64Array;           // path parameter of each sample, 0..1
 *     y: Float64Array;           // ground height at each sample (world y; NaN where the ray found nothing)
 *     maxY: number;              // highest ground strictly between lift-off and landing
 *     maxS: number;              // where that is (path parameter)
 *     landY: number;             // ground height at the landing point (= swingTarget[1] today)
 *   }
 *
 * The execution layer then sets the swing apex to clear max(maxY, landY, lift-off height) + clearance, with the apex
 * placed at maxS rather than mid-swing, and descends to landY only after passing the last sample above landY
 * (so a foot stepping down off a ledge does not clip the ledge's edge). For a crossover (plan.cross = 1) the
 * profile is taken along the via point path. Preallocated once; no allocation per update.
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
  /** Swing foot position at lift-off (x, z): the reach model measures the step from here. */
  wx: number;
  wz: number;
  /** Commanded swing duration (s) for the reach model; 0 disables the reach model. */
  Tswing: number;
  /** Scale on the reach model, and which table: 0 REACH_TABLE (toe-strike swing), 1 REACH_TABLE_ACC (accurate swing). */
  reachScale: number;
  reachTable: number;
  /**
   * Crossover: when the capture point needs the foot at least crossNeed beyond the stance foot's line on the
   * stance side (lateral offset below −crossNeed), the swing foot may cross in front of the stance foot, landing up
   * to crossMax beyond that line and at least crossLon ahead of the stance foot so the soles do not overlap.
   * crossMax 0 disables it (the default). The swing path must clear the stance leg: see plan.cross.
   */
  crossMax: number;
  crossNeed: number;
  crossLon: number;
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
  /**
   * 1 when the step is a crossover (the swing foot passes in front of the stance foot and lands beyond it),
   * else 0. The execution layer must route the swing around the stance leg (a via point ahead of the stance
   * foot, at least crossLon ahead and outside the stance shin) instead of the straight line.
   */
  cross: number;
}

export function createStepPlanInput(hx: number, hz: number): StepPlanInput {
  // the 0.5 literals give V8 double field representations (writes stay unboxed)
  return {
    stance: makeRect(hx, hz), sx: 0.5, sz: 0.5, xix: 0.5, xiz: 0.5, omega: 3.2, T: 0.36, hfx: 0.5, hfz: 0.5, side: 1,
    speed: 0.5, weakness: 1.5, copMargin: 0.02, predMargin: 0.035, tdFrac: 0.88, delay: 1 / 60, overshoot: 0.02, overLat: 0.07,
    wx: 0.5, wz: 0.5, Tswing: 0, reachScale: 1, reachTable: 0, crossMax: 0, crossNeed: 0.05, crossLon: 0.2, minWidth: 0.14, maxWidth: 0.7, maxStepLength: 0.75,
  };
}

export function createStepPlan(): StepPlan {
  return { x: 0.5, z: 0.5, tdx: 0.5, tdz: 0.5, copx: 0.5, copz: 0.5, shortfall: 0.5, cross: 0 };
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
  out.shortfall = place(p, out, dx, dz, false);
  out.cross = 0;
  // crossover only when the capture point is beyond the stance foot's line and the follower step gains little
  if (p.crossMax > 0 && out.shortfall > p.crossNeed) {
    const lat = ((dx - p.sx) * fz - (dz - p.sz) * fx) * p.side;
    if (lat < -p.crossNeed) {
      const px = out.x, pz = out.z, ps = out.shortfall;
      const cs = place(p, out, dx, dz, true);
      if (out.cross !== 0 && cs < ps - p.crossNeed) out.shortfall = cs;
      else { out.x = px; out.z = pz; out.cross = 0; }
    }
  }
}

/** Constrained landing point for the ideal point (dx, dz) into out.x/z (and out.cross); returns the shortfall. */
function place(p: StepPlanInput, out: StepPlan, dx: number, dz: number, cross: boolean): number {
  const fx = p.hfx, fz = p.hfz, lx = fz, lz = -fx;
  const sg = p.side;
  let lat = ((dx - p.sx) * lx + (dz - p.sz) * lz) * sg;
  let lon = (dx - p.sx) * fx + (dz - p.sz) * fz;
  out.cross = 0;
  if (cross) {
    // crossover in front of the stance foot
    out.cross = 1;
    if (lat < -p.crossMax) lat = -p.crossMax;
    if (lon < p.crossLon) lon = p.crossLon;
  } else if (lat < p.minWidth) lat = p.minWidth;
  if (lat > p.maxWidth) lat = p.maxWidth;
  const maxL = p.maxStepLength * (0.6 + 0.4 * p.weakness);
  if (lon > maxL) lon = maxL;
  if (lon < -0.7 * maxL) lon = -0.7 * maxL;
  const len = Math.sqrt(lat * lat + lon * lon);
  if (len > maxL) { const k = maxL / len; lat *= k; lon *= k; if (out.cross === 0 && lat < p.minWidth) lat = p.minWidth; }
  out.x = p.sx + sg * lx * lat + fx * lon;
  out.z = p.sz + sg * lz * lat + fz * lon;
  // what the body can do: the step from the swing foot's lift-off point stays within the reach model
  if (p.Tswing > 0) {
    const wx = out.x - p.wx, wz = out.z - p.wz, wl = Math.sqrt(wx * wx + wz * wz);
    if (wl > 1e-6) {
      const rl = p.reachScale * reachLimit((wx * lx + wz * lz) * sg, wx * fx + wz * fz, p.Tswing, p.weakness, p.reachTable);
      if (wl > rl) {
        out.x = p.wx + wx * rl / wl; out.z = p.wz + wz * rl / wl;
        // never cross: keep the minimum width beside the stance foot
        const la = ((out.x - p.sx) * lx + (out.z - p.sz) * lz) * sg;
        if (out.cross !== 0) {
          // a shortened crossover that no longer gets past the stance foot is no crossover
          const lo = (out.x - p.sx) * fx + (out.z - p.sz) * fz;
          if (la > -0.02 || lo < p.crossLon - 0.02) { out.cross = 0; if (la < p.minWidth) { out.x += sg * lx * (p.minWidth - la); out.z += sg * lz * (p.minWidth - la); } }
        } else if (la < p.minWidth) { out.x += sg * lx * (p.minWidth - la); out.z += sg * lz * (p.minWidth - la); }
      }
    }
  }
  return Math.sqrt((out.x - dx) * (out.x - dx) + (out.z - dz) * (out.z - dz));
}

/**
 * Reach model: the longest step (m, from the swing foot's lift-off point) the body actually makes, by step
 * direction (0° forward, 90° outward to the swing foot's side, 180° backward; heading frame) and commanded swing
 * duration: 90th percentile of the distance travelled toward the target on bodyBalanceB recovery steps (pushes
 * 30–75 N·s, hits 60, shoves and double pushes, seeds 1–5, about 1000 steps). Longer commands land no further
 * (a 0.8 m backward command travels about 0.5 m), they only miss their target.
 * Interpolated linearly; scaled by 0.6 + 0.4·weakness like the reach limit.
 */
export const REACH_DIRS = Float64Array.of(0, 45, 90, 135, 180);
export const REACH_T = Float64Array.of(0.27, 0.31, 0.36);
/** Row per direction, column per duration. */
export const REACH_TABLE = Float64Array.of(
  0.63, 0.63, 0.63, // forward
  0.57, 0.57, 0.57, // forward-outward
  0.54, 0.54, 0.54, // outward
  0.5, 0.5, 0.51, // backward-outward
  0.6, 0.6, 0.6, // backward
);

/**
 * Reach model for the accurate swing (toeRef, swingPelvisLead, swingOuter 1.2, swingPeak 0.55): the longest commanded
 * step that lands within 5 cm and 40 ms of the plan in every state of the landing map (landmap.ts, push45 and push60,
 * seed 1), by direction (rows as REACH_TABLE) and duration REACH_T_ACC.
 */
export const REACH_T_ACC = Float64Array.of(0.2, 0.23, 0.27, 0.31);
export const REACH_TABLE_ACC = Float64Array.of(
  0.3, 0.4, 0.5, 0.5, // forward
  0.4, 0.4, 0.5, 0.5, // forward-outward
  0.3, 0.4, 0.5, 0.5, // outward
  0.2, 0.3, 0.4, 0.4, // backward-outward
  0.2, 0.3, 0.4, 0.4, // backward
);

export function reachLimit(latOut: number, lon: number, T: number, weakness: number, table = 0): number {
  const tab = table === 1 ? REACH_TABLE_ACC : REACH_TABLE, ts = table === 1 ? REACH_T_ACC : REACH_T;
  // direction: inward steps (latOut < 0) use the forward/backward rows
  const ang = Math.atan2(Math.max(0, latOut), lon) * 180 / Math.PI;
  let i = 0;
  while (i < REACH_DIRS.length - 2 && ang > REACH_DIRS[i + 1]!) i++;
  const a = Math.min(Math.max((ang - REACH_DIRS[i]!) / (REACH_DIRS[i + 1]! - REACH_DIRS[i]!), 0), 1);
  let j = 0;
  while (j < ts.length - 2 && T > ts[j + 1]!) j++;
  const b = Math.min(Math.max((T - ts[j]!) / (ts[j + 1]! - ts[j]!), 0), 1);
  const n = ts.length;
  const r0 = tab[i * n + j]! + (tab[i * n + j + 1]! - tab[i * n + j]!) * b;
  const r1 = tab[(i + 1) * n + j]! + (tab[(i + 1) * n + j + 1]! - tab[(i + 1) * n + j]!) * b;
  return (r0 + (r1 - r0) * a) * (0.6 + 0.4 * weakness);
}

/**
 * Touchdown time model: the foot meets the ground before the commanded end of the swing (it is planted from the
 * first touch); measured mean real swing times 0.21 / 0.26 / 0.31 s for commanded 0.27 / 0.31 / 0.36 s.
 */
export function touchdownTime(T: number, lead: number): number {
  return Math.max(0.1, T - lead);
}
