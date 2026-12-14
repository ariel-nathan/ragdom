/**
 * Locomotion judge: per-run checks from the sampled tracks of runLocomotion(). Thresholds and where they come from:
 *
 * - speedErr: mean |v − v_cmd| in the steady windows ≤ 15 % of v_cmd. Humans hold a treadmill-free walking speed
 *   to ~3–5 % stride to stride (Hausdorff 1995); 15 % leaves room for the rig's within-stride surge (a human's
 *   COM speed itself swings ±~10 % within a stride, so this is on the mean, not per sample).
 * - headingErr: mean angle between COM velocity and the command ≤ 10° (within-stride lateral sway of the COM
 *   velocity is ±~5° at 1.4 m/s for a 0.1 m step width).
 * - cadence / step length at walk: Grieve & Gear (1966) and Dean (2007): at 0.8–1.4 m/s, cadence 85–125 steps/min
 *   and step length 0.5–0.85 m; at 3 m/s run (Cavanagh & Kram 1989) 150–185 steps/min, at 5.5 m/s 165–200.
 * - footSlide: horizontal travel of a foot while it is in contact and the other foot is in the air ≤ 3 cm per
 *   stance (a human stance foot does not slide; 3 cm is the sole-contact noise of the rig at rest).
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
  walkCadence: [85, 125] as const,
  walkStepLength: [0.5, 0.85] as const,
  runCadence: [150, 200] as const,
  footSlide: 0.03,
  symmetry: [0.85, 1.18] as const,
  pitchDeg: 12,
  rollRangeDeg: 12,
  endStillSpeed: 0.15,
  msPerStep: 4,
} as const;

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
      out.push(expectAtMost('heading error', (hErr / m) * D, TARGETS.headingErrDeg, 'deg'));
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
        len += Math.hypot(fs[k]!.x - fs[k - 1]!.x, fs[k]!.z - fs[k - 1]!.z);
        (fs[k]!.foot === 'l' ? tl : tr).push(fs[k]!.t - fs[k - 1]!.t);
      }
      const stepLen = len / (fs.length - 1);
      const run_ = spec.speed > 2.1;
      const [c0, c1] = run_ ? TARGETS.runCadence : TARGETS.walkCadence;
      out.push(expectAtLeast('cadence >= human min', cad, c0, 'steps/min'));
      out.push(expectAtMost('cadence <= human max', cad, c1, 'steps/min'));
      if (!run_) {
        out.push(expectAtLeast('step length >= human min', stepLen, TARGETS.walkStepLength[0], 'm'));
        out.push(expectAtMost('step length <= human max', stepLen, TARGETS.walkStepLength[1], 'm'));
      } else out.push(info('step length', stepLen, 'm'));
      if (tl.length && tr.length) {
        const r = tl.reduce((a, b) => a + b, 0) / tl.length / (tr.reduce((a, b) => a + b, 0) / tr.length);
        out.push(expectAtLeast('left/right step time ratio >= min', r, TARGETS.symmetry[0]));
        out.push(expectAtMost('left/right step time ratio <= max', r, TARGETS.symmetry[1]));
      }
    } else out.push(expectAtLeast('footsteps in steady windows', fs.length, 3, 'steps'));
  }
  // foot slide while it is the only loaded foot
  let slide = 0;
  for (let k = 0; k < 2; k++) {
    const cc = 10 + k, oc = 11 - k, px = 12 + 2 * k, pz = 13 + 2 * k;
    let x0 = Number.NaN, z0 = 0;
    for (let i = 0; i < n; i++) {
      if (fellAt >= 0 && col(i, 0) >= fellAt - 0.3) break;
      const single = col(i, cc) > 0 && col(i, oc) === 0 && col(i, 16) > 0;
      if (single) { if (x0 !== x0) { x0 = col(i, px); z0 = col(i, pz); } else slide = Math.max(slide, Math.hypot(col(i, px) - x0, col(i, pz) - z0)); }
      else x0 = Number.NaN;
    }
  }
  out.push(expectAtMost('foot slide in single support', slide, TARGETS.footSlide, 'm'));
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
  let xr = 0, xn = 0;
  let m = 0, v = 0, py = 0, pitch = 0, ds = 0, ssN = 0, ssSat = 0, dsN = 0, dsSat = 0, hip = 0;
  for (let i = 0; i < n; i++) {
    const t = col(i, 0);
    if (t < t0 || t >= t1) continue;
    m++; v += Math.hypot(col(i, 5), col(i, 6)); py += col(i, 7); pitch += col(i, 8);
    const ph = col(i, 18);
    if (ph === 0) { ds++; dsN++; dsSat += col(i, 19) > 0 || col(i, 20) > 0 ? 1 : 0; }
    else if (ph === 1) { ssN++; const stanceL = col(i, 10) > 0 && col(i, 11) === 0; ssSat += (stanceL ? col(i, 19) : col(i, 20)) > 0 ? 1 : 0; }
    hip += col(i, 21) > 0 || col(i, 22) > 0 ? 1 : 0;
    const xe = col(i, 24); if (xe === xe) { xr += xe * xe; xn++; }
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
    xiRms: xn ? Math.sqrt(xr / xn) : NaN, predErr: fs.length ? fs.reduce((a, f) => a + (f.predErr === f.predErr ? f.predErr : 0), 0) / fs.length : NaN,
  };
}
