/**
 * bodyBalanceB step planner: pure functions on preallocated inputs (no allocation, no controller state).
 *
 * Capturability (for the execution layer's give-up logic): when StepPlanInput.capSteps > 0, planFoothold also
 * simulates the step sequence that would follow this one — the linear inverted pendulum, every later step planned
 * by this same function with the same reach caps, swing time capT, alternating feet — and reports
 *
 *   plan.notCapturable  1 when no sequence of at most capSteps reach-capped steps (this one included) brings the
 *                       capture point back inside the support foot (sole half extents + CAPTURE_TOL), 0 otherwise
 *                       (and always 0 when capSteps is 0);
 *   plan.capSteps       the number of steps that do catch it (1 = this step alone), 0 when not capturable;
 *   plan.capResidual    when the sequence does not catch it: how far the capture point stays outside the last
 *                       foot; notCapturable is 1 only when this exceeds StepPlanInput.capMargin (the model is
 *                       pessimistic: recovered pushes at 60-75 N·s often miss by a little).
 *
 * notCapturable = 1 means: take this step (it is still the best achievable one, and its target is truthful), but do
 * not chain further recovery steps after it in the hope of catching the fall; the fall cannot be caught by stepping.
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
  /** Backward limit applied by place() (set by the capturability simulation from capBack; 0 = none). */
  backLim: number;
  /** Longest backward step (m behind the stance foot along the heading) in the capturability simulation's later steps (0 = 0.7 maxStepLength). */
  capBack: number;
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
  /** Capturability test: longest step sequence considered (0 disables it) and the swing time of the later steps (s). */
  capSteps: number;
  capT: number;
  /** notCapturable only when the sequence misses by more than this (m). */
  capMargin: number;
  /**
   * 1: a step also catches the capture point when it lies inside the hull of the landed sole and the sole it stepped
   * from (double support: the trailing foot is still loaded at touchdown); the residual is then measured to that hull.
   * 0: inside the landed sole only (the default).
   */
  capHull: number;
  /**
   * Double support in the simulated later steps (s): after each simulated touchdown the capture point moves for capDS
   * with the centre of pressure at the point of that hull nearest to it (sole margins as for the stance sole) before
   * the next swing of capT starts (0 = the trailing foot lifts at touchdown, the default).
   */
  capDS: number;
  /** The simulated later steps' centre of pressure may lie this far (m) beyond the sole margins (angular momentum; 0 = default). */
  capCmp: number;
  /**
   * Sustained external horizontal acceleration (m/s², x and z; e.g. a shove), assumed to persist: the capture
   * point then diverges from the COP shifted against it by a/ω², and the landing point that holds it is a/ω²
   * beyond the predicted capture point.
   */
  exAx: number;
  exAz: number;
  /**
   * How much of the force is assumed to remain after touchdown (1: it persists, the landing point is a/ω² beyond the
   * predicted capture point; 0: it acts for the rest of the swing and is then released, the landing point is the
   * capture point predicted under the force at touchdown).
   */
  exHold: number;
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
  /** Capturability (see the top of this file): 1 when not capturable within input.capSteps steps. */
  notCapturable: number;
  /** Steps that catch the capture point (1 = this one), 0 when not capturable or the test is off. */
  capSteps: number;
  /** When not caught within input.capSteps steps: how far (m) the capture point is outside the last foot, else 0. */
  capResidual: number;
}

export function createStepPlanInput(hx: number, hz: number): StepPlanInput {
  // the 0.5 literals give V8 double field representations (writes stay unboxed)
  return {
    stance: makeRect(hx, hz), sx: 0.5, sz: 0.5, xix: 0.5, xiz: 0.5, omega: 3.2, T: 0.36, hfx: 0.5, hfz: 0.5, side: 1,
    speed: 0.5, weakness: 1.5, copMargin: 0.02, predMargin: 0.035, tdFrac: 0.88, delay: 1 / 60, overshoot: 0.02, overLat: 0.07,
    wx: 0.5, wz: 0.5, Tswing: 0, reachScale: 1, reachTable: 0, crossMax: 0, crossNeed: 0.05, crossLon: 0.2, minWidth: 0.14, maxWidth: 0.7, maxStepLength: 0.75,
    capSteps: 0, capT: 0.27, capMargin: 0, capHull: 0, capDS: 0, capCmp: 0, exAx: 0, exAz: 0, exHold: 1, capBack: 0, backLim: 0,
  };
}

export function createStepPlan(): StepPlan {
  return { x: 0.5, z: 0.5, tdx: 0.5, tdz: 0.5, copx: 0.5, copz: 0.5, shortfall: 0.5, cross: 0, notCapturable: 0, capSteps: 0, capResidual: 0 };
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
  const w2 = p.omega * p.omega, ddx = p.exAx / w2, ddz = p.exAz / w2;
  const pcx = out.copx - ddx, pcz = out.copz - ddz;
  const tx = pcx + (p.xix - pcx) * e + ddx * p.exHold, tz = pcz + (p.xiz - pcz) * e + ddz * p.exHold;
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
  out.notCapturable = 0; out.capSteps = 0; out.capResidual = 0;
  if (p.capSteps > 0) capturability(p, out);
}

/** Capture point inside the support sole within its half extents plus this (m) counts as caught. */
export const CAPTURE_TOL = 0.03;
const simIn = createStepPlanInput(0.05, 0.1);
const simOut: StepPlan = { x: 0.5, z: 0.5, tdx: 0.5, tdz: 0.5, copx: 0.5, copz: 0.5, shortfall: 0.5, cross: 0, notCapturable: 0, capSteps: 0, capResidual: 0 };

/** How far (m) the capture point lies outside the sole (half extents hx across, hz along the heading). */
function excess(xix: number, xiz: number, sx: number, sz: number, fx: number, fz: number, hx: number, hz: number): number {
  const dx = xix - sx, dz = xiz - sz;
  const lon = Math.abs(dx * fx + dz * fz) - hz, lat = Math.abs(dx * fz - dz * fx) - hx;
  return Math.max(lon, lat, 0);
}
/**
 * How far (m) the capture point lies outside the hull of two soles of the same size and heading, centred at (ax, az)
 * and (bx, bz): the sole swept along the segment between them, so the smallest excess over the segment (convex in
 * the segment parameter: ternary search).
 */
function excessHull(xix: number, xiz: number, ax: number, az: number, bx: number, bz: number, fx: number, fz: number, hx: number, hz: number): number {
  let lo = 0, hi = 1;
  for (let i = 0; i < 24; i++) {
    const m1 = lo + (hi - lo) / 3, m2 = hi - (hi - lo) / 3;
    const e1 = excess(xix, xiz, ax + (bx - ax) * m1, az + (bz - az) * m1, fx, fz, hx, hz);
    const e2 = excess(xix, xiz, ax + (bx - ax) * m2, az + (bz - az) * m2, fx, fz, hx, hz);
    if (e1 <= e2) hi = m2; else lo = m1;
  }
  const t = (lo + hi) / 2;
  return excess(xix, xiz, ax + (bx - ax) * t, az + (bz - az) * t, fx, fz, hx, hz);
}
/** Double support (see StepPlanInput.capDS): the capture point after capDS with the CoP at the hull point nearest it; into dsOut. */
const dsOut = new Float64Array(2), nearC = new Float64Array(2);
/** Squared distance from (xix, xiz) to the rectangle (half extents ea along fx/fz, eb across) centred at a + (b - a) t; the point in nearC. */
function nearSole(t: number, xix: number, xiz: number, ax: number, az: number, bx: number, bz: number, fx: number, fz: number, ea: number, eb: number): number {
  const ox = ax + (bx - ax) * t, oz = az + (bz - az) * t, dx = xix - ox, dz = xiz - oz;
  const a = Math.min(Math.max(dx * fx + dz * fz, -ea), ea), b = Math.min(Math.max(dx * fz - dz * fx, -eb), eb);
  const cx = ox + fx * a + fz * b, cz = oz + fz * a - fx * b;
  nearC[0] = cx; nearC[1] = cz;
  return (xix - cx) * (xix - cx) + (xiz - cz) * (xiz - cz);
}
function doubleSupport(p: StepPlanInput, xix: number, xiz: number, ax: number, az: number, bx: number, bz: number, fx: number, fz: number, hx: number, hz: number): void {
  const ea = Math.max(0, hz - p.copMargin + p.capCmp), eb = Math.max(0, hx - p.predMargin + p.capCmp);
  // the distance to the sole swept along the segment is convex in the segment parameter: ternary search
  let lo = 0, hi = 1;
  for (let i = 0; i < 24; i++) {
    const m1 = lo + (hi - lo) / 3, m2 = hi - (hi - lo) / 3;
    if (nearSole(m1, xix, xiz, ax, az, bx, bz, fx, fz, ea, eb) <= nearSole(m2, xix, xiz, ax, az, bx, bz, fx, fz, ea, eb)) hi = m2; else lo = m1;
  }
  nearSole((lo + hi) / 2, xix, xiz, ax, az, bx, bz, fx, fz, ea, eb);
  const e = Math.exp(p.omega * p.capDS), cx = nearC[0]!, cz = nearC[1]!;
  dsOut[0] = cx + (xix - cx) * e; dsOut[1] = cz + (xiz - cz) * e;
}
/** The capturability test's miss for a landed sole at (sx, sz) stepped from (px, pz): see StepPlanInput.capHull. */
function missAt(p: StepPlanInput, xix: number, xiz: number, sx: number, sz: number, px: number, pz: number, fx: number, fz: number, hx: number, hz: number): number {
  const e = excess(xix, xiz, sx, sz, fx, fz, hx, hz);
  return p.capHull > 0 && e > CAPTURE_TOL ? Math.min(e, excessHull(xix, xiz, sx, sz, px, pz, fx, fz, hx, hz)) : e;
}

/** Recompute the capturability fields for out's landing point (e.g. after the caller moved it); see the top of the file. */
export function planCapturability(p: StepPlanInput, out: StepPlan): void {
  out.notCapturable = 0; out.capSteps = 0; out.capResidual = 0;
  if (p.capSteps > 0) capturability(p, out);
}

function capturability(p: StepPlanInput, out: StepPlan): void {
  const r = p.stance;
  // the landed foot's sole: the stance sole's size, along the heading
  const hx = r.hx, hz = r.hz, fx = p.hfx, fz = p.hfz;
  if (missAt(p, out.tdx, out.tdz, out.x, out.z, p.sx, p.sz, fx, fz, hx, hz) <= CAPTURE_TOL) { out.capSteps = 1; return; }
  const q = simIn;
  q.stance.hx = hx; q.stance.hz = hz; q.stance.fx = fx; q.stance.fz = fz;
  q.omega = p.omega; q.hfx = fx; q.hfz = fz; q.speed = p.speed; q.weakness = p.weakness;
  q.copMargin = p.copMargin - p.capCmp; q.predMargin = p.predMargin - p.capCmp; q.tdFrac = 1; q.delay = 0;
  q.overshoot = p.overshoot; q.overLat = p.overLat; q.reachScale = p.reachScale; q.backLim = p.capBack; q.capBack = 0; q.reachTable = p.reachTable;
  q.crossMax = p.crossMax; q.exAx = p.exAx; q.exAz = p.exAz; q.exHold = p.exHold; q.crossNeed = p.crossNeed; q.crossLon = p.crossLon;
  q.minWidth = p.minWidth; q.maxWidth = p.maxWidth; q.maxStepLength = p.maxStepLength;
  q.T = p.capT; q.Tswing = p.Tswing > 0 ? p.capT + 0.05 : 0; q.capSteps = 0;
  let sx = out.x, sz = out.z, wx = p.sx, wz = p.sz, side = -p.side, xix = out.tdx, xiz = out.tdz;
  for (let n = 2; n <= p.capSteps; n++) {
    if (p.capDS > 0) { doubleSupport(p, xix, xiz, sx, sz, wx, wz, fx, fz, hx, hz); xix = dsOut[0]!; xiz = dsOut[1]!; }
    q.sx = sx; q.sz = sz; q.stance.cx = sx; q.stance.cz = sz; q.wx = wx; q.wz = wz; q.side = side; q.xix = xix; q.xiz = xiz;
    planFoothold(q, simOut);
    xix = simOut.tdx; xiz = simOut.tdz; wx = sx; wz = sz; sx = simOut.x; sz = simOut.z; side = -side;
    if (missAt(p, xix, xiz, sx, sz, wx, wz, fx, fz, hx, hz) <= CAPTURE_TOL) { out.capSteps = n; return; }
  }
  // beyond the model's margin only: the body also catches some of what the stepping model cannot (measured)
  out.capResidual = missAt(p, xix, xiz, sx, sz, wx, wz, fx, fz, hx, hz);
  out.notCapturable = out.capResidual > p.capMargin ? 1 : 0;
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
  if (p.backLim > 0 && lon < -p.backLim) lon = -p.backLim;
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
 * Reach model with the pelvis pitch reach assist (reachPitch 1, reachTable 2): REACH_TABLE with the backward row re-measured.
 * Measure: the distance travelled toward the target on recovery swings commanded at least 0.6 m (reach cap off,
 * reachModel 0; pushes 30-75 in 8 directions, hits 60, shoves, double pushes, seeds 1-5, the round-14 candidate) -- the
 * level where the travel saturates; a percentile over all swings is diluted by the short commands. Backward at <= 0.29 s:
 * median 0.66 m, mean 0.65 (38 swings) with the assist against 0.57 / 0.55 (56) without it, a ratio of 1.16 (reachBack
 * 1.15 on REACH_TABLE, since removed, was that ratio); 0.69 = 1.15 x 0.6 is used. At about 0.31 s the travel is 0.74-0.77 (9 swings), but
 * a time-dependent row (0.66 / 0.75 / 0.75) cost push 100 backward pass 30 -> 20 of 30, so the row is flat. Backward-outward
 * long commands are too few (5, median 0.38) to re-measure: kept at 0.5. Other rows as REACH_TABLE.
 * Re-measure (one command; prints the rows, cells with fewer than 8 long swings keep the current value):
 *   npx tsx tests/integration/balance2/reachtable.ts --tune '<candidate JSON>'
 * (round-15 candidate: backward 0.66 (38 swings) at 0.27 s, 0.74 (9) at 0.31 s; forward 0.81 (10) at 0.27 s, not adopted.)
 */
export const REACH_TABLE_PITCH = Float64Array.of(
  0.63, 0.63, 0.63, // forward
  0.57, 0.57, 0.57, // forward-outward
  0.54, 0.54, 0.54, // outward
  0.5, 0.5, 0.51, // backward-outward
  0.69, 0.69, 0.69, // backward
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
  const tab = table === 1 ? REACH_TABLE_ACC : table === 2 ? REACH_TABLE_PITCH : REACH_TABLE, ts = table === 1 ? REACH_T_ACC : REACH_T;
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
