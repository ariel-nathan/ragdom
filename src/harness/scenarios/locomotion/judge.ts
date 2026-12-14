/**
 * Locomotion judge: per-run checks from the sampled tracks of runLocomotion(). Thresholds and where they come from:
 *
 * - speedErr: mean |v − v_cmd| in the steady windows ≤ 15 % of v_cmd. Humans hold a treadmill-free walking speed
 *   to ~3–5 % stride to stride (Hausdorff 1995); 15 % leaves room for the rig's within-stride surge (a human's
 *   COM speed itself swings ±~10 % within a stride, so this is on the mean, not per sample).
 * - headingErr: mean angle between the COM displacement over each stride (same-foot touchdown to touchdown) and the
 *   command ≤ 10° (the within-stride lateral sway averages out over a stride; it is judged separately as sway). Old note: (within-stride lateral sway of the COM
 *   velocity is ±~5° at 1.4 m/s for a 0.1 m step width).
 * - cadence / step length at walk, as functions of speed: the Grieve & Gear (1966) / Dean (2007) power law
 *   f = 1.85·(v/1.4)^0.42 steps/s (L = v/f), ±20 % (between-subject spread at a given speed is ~±10 %, 2 SD);
 *   v floored at 0.5 m/s, below which free-walking data are sparse. Step length is the fore-aft component along
 *   the command. (Earlier fixed ranges: at 0.8–1.4 m/s, cadence 85–125 steps/min
 *   and step length 0.5–0.85 m; at 3 m/s run (Cavanagh & Kram 1989) 150–185 steps/min, at 5.5 m/s 165–200.
 * - footSlide: net travel of the contact point (lowest sole corner) of a foot carrying > 30 % of the weight ≤ 3 cm
 *   in the worst stance, ≤ 2 cm on average (a human stance foot does not slide; rolling heel-to-toe is excluded).
 * - symmetry: mean left step time / mean right step time in [0.85, 1.18] (healthy gait asymmetry < 5–10 %).
 * - pitch: mean chest pitch in steady windows ≤ 12° (humans lean 2–5° walking, 5–10° running); roll range ≤ 12°.
 * - endStill: standing (|v| < 0.15 m/s) in the last 0.5 s when the scenario ends with no command.
 * - msPerStep: wall time per simulated step for one character ≤ 4 ms (budget: 60 Hz with headroom on one core
 *   for the whole world; informational on slow machines).
 */
import { expectAtLeast, expectAtMost, expectTrue } from '../../checks.js';
import type { Check } from '../../types.js';
import { COLS, type LocoRun, type LocoSpec } from './scenarios.js';
import { createGaitParams, gaitAt, GAIT_WALK } from '../../../behaviours/library/locomotion/gait.js';

export const TARGETS = {
  speedErrFrac: 0.15,
  headingErrDeg: 10,
  /** Walk cadence / step length band around the speed-dependent human relation (fraction). */
  walkBand: 0.2,
  runCadence: [150, 200] as const,
  footSlide: 0.03,
  /** Mean loaded slide per stance (m): the DCM model assumes a fixed stance foot; 2 cm is ~10 % of a 0.2 m capture-point offset. */
  slideMean: 0.02,
  /** Lateral COM velocity amplitude (m/s): human ~±0.1 at 1–1.4 m/s (e.g. Orendurff 2004 COM lateral excursion ~±2 cm at a ~1 Hz step rate). */
  sway: 0.12,
  symmetry: [0.85, 1.18] as const,
  pitchDeg: 12,
  rollRangeDeg: 12,
  endStillSpeed: 0.15,
  msPerStep: 4,
} as const;

/** A foot counts as loaded (for slide) above this fraction of the body weight: an unloading foot dragged at lift-off is not stance slide. */
const SLIDE_LOAD = 0.3;
const info = (name: string, value: number, unit = ''): Check => ({ name: `info: ${name}`, pass: true, value, limit: Number.NaN, unit, op: '==' });
const D = 180 / Math.PI;

export function judgeLocomotion(run: LocoRun, spec: LocoSpec): Check[] {
  const out: Check[] = [];
  const { data, n } = run;
  const col = (i: number, c: number): number => data[i * COLS + c]!;
  let fellAt = -1;
  for (let i = 0; i < n; i++) if (col(i, 17) > 0 || col(i, 7) < 0.6) { fellAt = col(i, 0); break; }
  out.push(expectTrue('no fall', fellAt < 0));
  if (fellAt >= 0) out.push(info('fell at', fellAt, 's'));
  const inSteady = (t: number): boolean => spec.steady.some(([a, b]) => t >= a && t < b) && (fellAt < 0 || t < fellAt);
  // speed, heading, pitch, roll over the steady windows
  let m = 0, sErr = 0, hErr = 0, pitch = 0, rMin = Infinity, rMax = -Infinity, vSum = 0;
  for (let i = 0; i < n; i++) {
    const t = col(i, 0);
    if (!inSteady(t)) continue;
    const cx = col(i, 1), cz = col(i, 2), vx = col(i, 5), vz = col(i, 6);
    const cv = Math.hypot(cx, cz), v = Math.hypot(vx, vz);
    sErr += Math.abs(v - cv); vSum += v;
    if (cv > 0.1 && v > 0.05) hErr += Math.acos(Math.max(-1, Math.min(1, (cx * vx + cz * vz) / (cv * v))));
    pitch += col(i, 8);
    rMin = Math.min(rMin, col(i, 9)); rMax = Math.max(rMax, col(i, 9));
    m++;
  }
  if (spec.steady.length > 0) {
    out.push(expectAtLeast('steady window reached', m, 1, 'samples'));
    if (m > 0) {
      out.push(info('mean speed', vSum / m, 'm/s'));
      out.push(expectAtMost('speed tracking error / commanded', sErr / m / spec.speed, TARGETS.speedErrFrac));
      out.push(expectAtMost('heading error (per stride)', strideHeadingErr(run, spec, inSteady) * D, TARGETS.headingErrDeg, 'deg'));
      void hErr;
      out.push(expectAtMost('mean chest pitch', Math.abs(pitch / m) * D, TARGETS.pitchDeg, 'deg'));
      out.push(expectAtMost('pelvis roll range', (rMax - rMin) * D, TARGETS.rollRangeDeg, 'deg'));
    }
    // cadence, step length, symmetry from footsteps in the steady windows
    const fs = run.footsteps.filter((f) => inSteady(f.t));
    if (fs.length >= 3) {
      const span = fs[fs.length - 1]!.t - fs[0]!.t;
      const cad = ((fs.length - 1) / span) * 60;
      let len = 0;
      const tl: number[] = [], tr: number[] = [];
      for (let k = 1; k < fs.length; k++) {
        const i = Math.min(n - 1, Math.round(fs[k]!.t / run.dt)), cx = col(i, 1), cz = col(i, 2), cl = Math.hypot(cx, cz) || 1;
        len += Math.abs((fs[k]!.x - fs[k - 1]!.x) * cx + (fs[k]!.z - fs[k - 1]!.z) * cz) / cl;
        (fs[k]!.foot === 'l' ? tl : tr).push(fs[k]!.t - fs[k - 1]!.t);
      }
      const stepLen = len / (fs.length - 1);
      const run_ = spec.speed > 2.1;
      if (!run_) {
        const fm = 1.85 * Math.pow(Math.max(spec.speed, 0.5) / 1.4, 0.42), b = TARGETS.walkBand;
        out.push(expectAtLeast('cadence >= human min (speed law)', cad, fm * 60 * (1 - b), 'steps/min'));
        out.push(expectAtMost('cadence <= human max (speed law)', cad, fm * 60 * (1 + b), 'steps/min'));
        out.push(expectAtLeast('step length >= human min (speed law)', stepLen, (spec.speed / fm) * (1 - b), 'm'));
        out.push(expectAtMost('step length <= human max (speed law)', stepLen, (spec.speed / fm) * (1 + b), 'm'));
      } else {
        out.push(expectAtLeast('cadence >= human min', cad, TARGETS.runCadence[0], 'steps/min'));
        out.push(expectAtMost('cadence <= human max', cad, TARGETS.runCadence[1], 'steps/min'));
        out.push(info('step length', stepLen, 'm'));
      }
      if (tl.length && tr.length) {
        const r = tl.reduce((a, b) => a + b, 0) / tl.length / (tr.reduce((a, b) => a + b, 0) / tr.length);
        out.push(expectAtLeast('left/right step time ratio >= min', r, TARGETS.symmetry[0]));
        out.push(expectAtMost('left/right step time ratio <= max', r, TARGETS.symmetry[1]));
      }
    } else out.push(expectAtLeast('footsteps in steady windows', fs.length, 3, 'steps'));
  }
  // stance slide (loaded contact point) and lateral sway over the walking part
  const row = staircaseRow(run, spec);
  if (Number.isFinite(row.slideMax)) {
    out.push(expectAtMost('stance slide, mean per stance (loaded contact point)', row.slideMean, TARGETS.slideMean, 'm'));
    out.push(expectAtMost('stance slide, worst stance (loaded contact point)', row.slideMax, TARGETS.footSlide, 'm'));
  }
  if (Number.isFinite(row.sway) && spec.speed > 0) out.push(expectAtMost('lateral COM sway amplitude', row.sway, TARGETS.sway, 'm/s'));
  if (spec.endStill && fellAt < 0) {
    let v = 0;
    for (let i = n - 30; i < n; i++) v = Math.max(v, Math.hypot(col(i, 5), col(i, 6)));
    out.push(expectAtMost('standing still at the end', v, TARGETS.endStillSpeed, 'm/s'));
  }
  out.push(info('footsteps', run.footsteps.length));
  out.push(info('recover hand-overs', run.modes.filter((x) => x.mode === 'recovering').length));
  out.push(expectAtMost('wall time per step', run.msPerStep, TARGETS.msPerStep, 'ms'));
  return out;
}

/** One row of the speed-staircase table (measured over the walking part: 2 s after the command until a fall or the command ends). */
export interface StairRow {
  scenario: string; seed: number; commanded: number; survived: number; steps: number;
  speed: number; stepLength: number; stepLengthModel: number; dsTime: number; dsModel: number;
  pelvisY: number; chestPitchDeg: number; ankleSatSingle: number; ankleSatDouble: number; hipSat: number;
  /** Fall direction relative to the heading: 'fwd' | 'back' | 'side' | '-' (no fall). */
  fall: string;
  /** RMS |ξ − ξ_ref| in single support (m) and mean |actual − predicted| ξ at touchdown (m). */
  xiRms: number;
  predErr: number;
  /** Lateral COM velocity amplitude (√2 · RMS of the velocity across the heading; m/s). */
  sway: number;
  /** Stance foot slide: mean and max over stances of the largest horizontal travel of a foot in continuous contact,
   *  measured from 0.05 s after its touchdown (m). */
  slideMean: number;
  slideMax: number;
  /** Mean lateral distance between consecutive footholds (step width, m). */
  width: number;
  /** Mean horizontal / downward foot speed at touchdown (m/s). */
  tdVh: number;
  tdVy: number;
  /** Mean swing tracking error (position m / velocity m/s) at 80 %, 90 %, 100 % of the swing; swing-hip saturation fraction. */
  sw: [number, number, number, number, number, number];
  swHipSat: number;
  /** Capture point inward of the stance foot at lift-off (mean, 10th percentile; m) and fore-aft reach headroom (mean, min; m). */
  latMargin: number; latMarginP10: number; reach: number; reachMin: number;
  /** Assist force applied in the window (mean, max; fraction of body weight). 0 = pure physics. */
  assistMean: number; assistMax: number;
}

export function staircaseRow(run: LocoRun, spec: LocoSpec): StairRow {
  const { data, n } = run;
  const col = (i: number, c: number): number => data[i * COLS + c]!;
  let fellAt = Infinity, fallIdx = -1;
  for (let i = 0; i < n; i++) if (col(i, 17) > 0 || col(i, 7) < 0.6) { fellAt = col(i, 0); fallIdx = i; break; }
  let cmdEnd = 0;
  for (let i = 0; i < n; i++) if (Math.hypot(col(i, 1), col(i, 2)) > 0.05) cmdEnd = col(i, 0);
  if ((spec.params?.stepInPlace ?? 0) > 0) cmdEnd = spec.duration;
  const t0 = (spec.params?.stepInPlace ?? 0) > 0 ? 2 : 3, t1 = Math.min(cmdEnd, fellAt - 0.5);
  let xr = 0, xn = 0, sw2 = 0, asSum = 0, asMax = 0;
  let m = 0, v = 0, py = 0, pitch = 0, ds = 0, ssN = 0, ssSat = 0, dsN = 0, dsSat = 0, hip = 0;
  for (let i = 0; i < n; i++) {
    const t = col(i, 0);
    if (t < t0 || t >= t1) continue;
    m++; v += Math.hypot(col(i, 5), col(i, 6)); py += col(i, 7); pitch += col(i, 8);
    const ph = col(i, 18);
    if (ph === 0) { ds++; dsN++; dsSat += col(i, 19) > 0 || col(i, 20) > 0 ? 1 : 0; }
    else if (ph === 1) { ssN++; const stanceL = col(i, 10) > 0 && col(i, 11) === 0; ssSat += (stanceL ? col(i, 19) : col(i, 20)) > 0 ? 1 : 0; }
    hip += col(i, 21) > 0 || col(i, 22) > 0 ? 1 : 0;
    const as = col(i, 31); asSum += as; if (as > asMax) asMax = as;
    const xe = col(i, 24); if (xe === xe) { xr += xe * xe; xn++; }
    // lateral velocity relative to the commanded direction (straight scenarios: +z)
    const cx = col(i, 1), cz = col(i, 2), cl = Math.hypot(cx, cz);
    const lat = cl > 0.05 ? (col(i, 5) * cz - col(i, 6) * cx) / cl : col(i, 5);
    sw2 += lat * lat;
  }
  // stance slides (while the foot carries more than SLIDE_LOAD of the weight): largest net displacement of the contact point (lowest sole corner velocity integrated) over each continuous contact, from 0.05 s
  // after touchdown (rolling heel-to-toe is not slide)
  let slN = 0, slSum = 0, slMax = 0;
  for (let k = 0; k < 2; k++) {
    const cc = 10 + k;
    let start = -1, ax = 0, az = 0, acc = 0;
    for (let i = 0; i < n; i++) {
      const t = col(i, 0);
      const on = col(i, cc) > 0 && col(i, 29 + k) > SLIDE_LOAD && t >= t0 && t < t1;
      if (on) {
        if (start < 0) { start = i; ax = 0; az = 0; acc = 0; }
        if (i - start > 3) { ax += col(i, 25 + 2 * k) * run.dt; az += col(i, 26 + 2 * k) * run.dt; acc = Math.max(acc, Math.hypot(ax, az)); }
      } else if (start >= 0) { if (i - start > 6) { slN++; slSum += acc; slMax = Math.max(slMax, acc); } start = -1; }
    }
  }
  const fs = run.footsteps.filter((f) => f.t >= t0 && f.t < t1);
  let len = 0;
  for (let k = 1; k < fs.length; k++) len += Math.hypot(fs[k]!.x - fs[k - 1]!.x, fs[k]!.z - fs[k - 1]!.z);
  const g = gaitAt(GAIT_WALK, spec.speed, createGaitParams());
  let fall = '-';
  if (fallIdx >= 0) {
    const j = Math.max(0, fallIdx - 6), along = col(j, 23), tilt = Math.max(Math.abs(along), 1e-6);
    // tilt magnitude from pitch/roll is not stored; classify by the signed along-heading tilt against the total
    fall = Math.abs(col(j, 9)) > Math.abs(along) ? 'side' : along > 0 ? 'fwd' : 'back';
    void tilt;
  }
  const dt = run.dt;
  return {
    scenario: run.scenario, seed: run.seed, commanded: spec.speed,
    survived: Math.min(fellAt, cmdEnd) - ((spec.params?.stepInPlace ?? 0) > 0 ? 0 : 1), steps: run.footsteps.length,
    speed: m ? v / m : NaN, stepLength: fs.length > 1 ? len / (fs.length - 1) : NaN, stepLengthModel: g.stepLength,
    dsTime: fs.length > 1 ? (ds * dt) / (fs.length - 1) : NaN, dsModel: g.doubleSupport,
    pelvisY: m ? py / m : NaN, chestPitchDeg: m ? (pitch / m) * D : NaN,
    ankleSatSingle: ssN ? ssSat / ssN : NaN, ankleSatDouble: dsN ? dsSat / dsN : NaN, hipSat: m ? hip / m : NaN, fall,
    sway: m ? Math.SQRT2 * Math.sqrt(sw2 / m) : NaN, slideMean: slN ? slSum / slN : NaN, slideMax: slN ? slMax : NaN,
    width: fs.length > 1 ? widthOf(fs) : NaN,
    sw: (['sw80p', 'sw80v', 'sw90p', 'sw90v', 'sw100p', 'sw100v'] as const).map((k) => meanOf(fs.map((f) => f[k]))) as StairRow['sw'],
    swHipSat: meanOf(fs.map((f) => f.swHipSat)),
    latMargin: meanOf(fs.map((f) => f.latMargin)), latMarginP10: pct(fs.map((f) => f.latMargin), 0.1),
    reach: meanOf(fs.map((f) => f.reach)), reachMin: pct(fs.map((f) => f.reach), 0),
    assistMean: m ? asSum / m : 0, assistMax: asMax,
    tdVh: fs.length ? fs.reduce((a, f) => a + f.tdVh, 0) / fs.length : NaN, tdVy: fs.length ? fs.reduce((a, f) => a + f.tdVy, 0) / fs.length : NaN,
    xiRms: xn ? Math.sqrt(xr / xn) : NaN, predErr: fs.length ? fs.reduce((a, f) => a + (f.predErr === f.predErr ? f.predErr : 0), 0) / fs.length : NaN,
  };
}

function widthOf(fs: readonly { x: number; z: number }[]): number {
  // lateral distance across the line joining the steps before and after (robust to heading)
  let w = 0, n = 0;
  for (let k = 1; k + 1 < fs.length; k++) {
    const a = fs[k - 1]!, b = fs[k]!, c = fs[k + 1]!;
    const dx = c.x - a.x, dz = c.z - a.z, l = Math.hypot(dx, dz);
    if (l < 0.05) { w += Math.hypot(b.x - a.x, b.z - a.z); n++; continue; }
    w += Math.abs((b.x - a.x) * dz - (b.z - a.z) * dx) / l; n++;
  }
  return n ? w / n : NaN;
}

/** Mean angle between the COM displacement over each stride (same-foot touchdowns) in the steady windows and the command (rad). */
function strideHeadingErr(run: LocoRun, _spec: LocoSpec, inSteady: (t: number) => boolean): number {
  const col = (i: number, c: number): number => run.data[i * COLS + c]!;
  const fs = run.footsteps.filter((f) => inSteady(f.t));
  let e = 0, m = 0;
  for (let k = 2; k < fs.length; k++) {
    const a = Math.min(run.n - 1, Math.round(fs[k - 2]!.t / run.dt)), b = Math.min(run.n - 1, Math.round(fs[k]!.t / run.dt));
    const dx = col(b, 3) - col(a, 3), dz = col(b, 4) - col(a, 4), cx = col(b, 1), cz = col(b, 2);
    const dl = Math.hypot(dx, dz), cl = Math.hypot(cx, cz);
    if (dl < 0.02 || cl < 0.05) continue;
    e += Math.acos(Math.max(-1, Math.min(1, (dx * cx + dz * cz) / (dl * cl)))); m++;
  }
  return m ? e / m : 0;
}

function meanOf(a: readonly number[]): number { const v = a.filter(Number.isFinite); return v.length ? v.reduce((p, q) => p + q, 0) / v.length : NaN; }
function pct(a: readonly number[], q: number): number { const v = a.filter(Number.isFinite).sort((x, y) => x - y); return v.length ? v[Math.min(v.length - 1, Math.floor(q * v.length))]! : NaN; }
