/**
 * Ground reaction / centre of pressure scenarios on real physics (world foot-load estimate from
 * the ankle joint reactions). Ground truth: statics / momentum balance from body states.
 */
import { createHoldPose, definePose } from '../../../src/behaviours/index.js';
import { STATE_STRIDE } from '../../../src/core/types.js';
import { BODY_EXTERNALS_STRIDE } from '../../../src/backend/types.js';
import type { CompleteSensorFrame } from '../../../src/sensors/types.js';
import type { Character, World } from '../../../src/world/types.js';
import { DT, G, hfNoise, lowestPoint, makeWorld, mean, placeRotated, startLimp, std } from './scenarios.js';
import * as T from './terrain.js';

export interface GrfRec {
  t: number;
  F: number;
  FL: number;
  FR: number;
  wf: number;
  cop: [number, number, number];
  copL: [number, number, number];
  copMarginL: number;
  copMargin: number;
  com: [number, number, number];
  comAcc: [number, number, number];
  ph: number;
  airborne: boolean;
  contactL: boolean;
  contactR: boolean;
  /** COM vertical velocity from the body states. */
  vy: number;
  /** COM velocity (frame value) and its raw per-step derivative (unsmoothed, unlike comAcc; NaN on the first frame). */
  comVel: [number, number, number];
  accRaw: [number, number, number];
  /** Net unclamped CoP: normal-impulse-weighted mean of the parts' copRaw (feet: FootSensor.copRaw). */
  copRaw: [number, number, number];
  /** Angular momentum about the COM (frame value). */
  L: [number, number, number];
  /**
   * Newton–Euler CoP prediction (x, z) from kinematics only: ground force F = M(a + g·ŷ) − D acting
   * at p with (p − com) × F = dL/dt − τ_D and p.y = the measured CoP height; NaN on the first frame.
   * D / τ_D = the backend's velocity damping (an external force like air drag; Jolt: 0.05/s on every
   * part, ≈ 3.5 N per m/s of body speed), see `damp`.
   */
  ne: [number, number];
  /**
   * Velocity damping the backend applied to the whole body this step, as a mean force (N, world xyz)
   * and its moment about the COM (N·m), from the part states and PhysicsBackend.readBodyExternals.
   */
  damp: [number, number, number, number, number, number];
}

const EXT = BODY_EXTERNALS_STRIDE;
const extBuf = new Float32Array(EXT * 64);
/** Damping force / moment about the COM over the last step (see GrfRec.damp). */
export function dampingWrench(w: World, c: Character): [number, number, number, number, number, number] {
  const st = c.sensors.states, rig = c.rig, P = rig.partCount;
  const be = w.backend;
  if (be.readBodyExternals) be.readBodyExternals(c.bodies, extBuf);
  else for (let i = 0; i < P; i++) extBuf.set([0.05, 0.05], EXT * i);
  const I = rig.partInertiaDiag!;
  let M = 0, cx = 0, cy = 0, cz = 0;
  for (let i = 0; i < P; i++) {
    const m = rig.partMass[i]!, o = i * STATE_STRIDE;
    M += m; cx += m * st[o]!; cy += m * st[o + 1]!; cz += m * st[o + 2]!;
  }
  cx /= M; cy /= M; cz /= M;
  const out: [number, number, number, number, number, number] = [0, 0, 0, 0, 0, 0];
  for (let i = 0; i < P; i++) {
    const m = rig.partMass[i]!, o = i * STATE_STRIDE, cl = extBuf[EXT * i]!, ca = extBuf[EXT * i + 1]!;
    const fx = -m * cl * st[o + 7]!, fy = -m * cl * st[o + 8]!, fz = -m * cl * st[o + 9]!;
    const rx = st[o]! - cx, ry = st[o + 1]! - cy, rz = st[o + 2]! - cz;
    out[0] += fx; out[1] += fy; out[2] += fz;
    out[3] += ry * fz - rz * fy; out[4] += rz * fx - rx * fz; out[5] += rx * fy - ry * fx;
    // angular: −c_a · I_world ω, I_world = R diag(I) Rᵀ
    const qx = st[o + 3]!, qy = st[o + 4]!, qz = st[o + 5]!, qw = st[o + 6]!;
    const h = rotInv(qx, qy, qz, qw, st[o + 10]!, st[o + 11]!, st[o + 12]!);
    const hw = rot(qx, qy, qz, qw, I[3 * i]! * h[0], I[3 * i + 1]! * h[1], I[3 * i + 2]! * h[2]);
    out[3] -= ca * hw[0]; out[4] -= ca * hw[1]; out[5] -= ca * hw[2];
  }
  return out;
}
function rot(qx: number, qy: number, qz: number, qw: number, vx: number, vy: number, vz: number): [number, number, number] {
  const tx = 2 * (qy * vz - qz * vy), ty = 2 * (qz * vx - qx * vz), tz = 2 * (qx * vy - qy * vx);
  return [vx + qw * tx + (qy * tz - qz * ty), vy + qw * ty + (qz * tx - qx * tz), vz + qw * tz + (qx * ty - qy * tx)];
}
const rotInv = (qx: number, qy: number, qz: number, qw: number, vx: number, vy: number, vz: number): [number, number, number] => rot(-qx, -qy, -qz, qw, vx, vy, vz);

const fr = (c: Character): CompleteSensorFrame => c.sensors as unknown as CompleteSensorFrame;
export function rec(w: World, c: Character): GrfRec {
  const f = fr(c);
  return {
    t: w.time - DT,
    F: f.groundForce,
    FL: f.footL.force,
    FR: f.footR.force,
    wf: f.weightFraction,
    cop: [f.cop[0]!, f.cop[1]!, f.cop[2]!],
    copL: [f.footL.cop[0]!, f.footL.cop[1]!, f.footL.cop[2]!],
    copMarginL: f.footL.copMargin,
    copMargin: f.copMargin,
    com: [f.com[0]!, f.com[1]!, f.com[2]!],
    comAcc: [f.comAcc[0]!, f.comAcc[1]!, f.comAcc[2]!],
    ph: f.pendulumHeight,
    airborne: f.airborne,
    contactL: f.footL.contact,
    contactR: f.footR.contact,
    vy: f.comVel[1]!,
    comVel: [f.comVel[0]!, f.comVel[1]!, f.comVel[2]!],
    accRaw: [NaN, NaN, NaN],
    copRaw: netCopRaw(f),
    L: [f.angularMomentum[0]!, f.angularMomentum[1]!, f.angularMomentum[2]!],
    ne: [NaN, NaN],
    damp: dampingWrench(w, c),
  };
}
function netCopRaw(f: CompleteSensorFrame): [number, number, number] {
  const a = f.footL.copRaw ?? f.footL.cop, b = f.footR.copRaw ?? f.footR.cop, fa = f.footL.force, fb = f.footR.force;
  const ok = (v: Float64Array, F: number): boolean => F > 0 && Number.isFinite(v[0]!);
  if (ok(a, fa) && ok(b, fb)) return [0, 1, 2].map((k) => (fa * a[k]! + fb * b[k]!) / (fa + fb)) as [number, number, number];
  if (ok(a, fa)) return [a[0]!, a[1]!, a[2]!];
  if (ok(b, fb)) return [b[0]!, b[1]!, b[2]!];
  return [NaN, NaN, NaN];
}

/**
 * Fill r.accRaw and r.ne from the previous record (call in step order; null resets). The reference
 * uses the raw per-step COM acceleration Δv/dt (the frame's comAcc is smoothed over ~25 ms and lags
 * behind the per-step force estimate in fast motion).
 */
function newtonEuler(c: Character, r: GrfRec, prev: GrfRec | null): void {
  if (!prev) return;
  const M = c.rig.totalMass;
  const D = r.damp;
  r.accRaw = [0, 1, 2].map((k) => (r.comVel[k]! - prev.comVel[k]!) / DT) as [number, number, number];
  const Fx = M * r.accRaw[0] - D[0], Fy = M * (r.accRaw[1] + G) - D[1], Fz = M * r.accRaw[2] - D[2];
  const dLx = (r.L[0] - prev.L[0]) / DT - D[3], dLz = (r.L[2] - prev.L[2]) / DT - D[5];
  const ry = (Number.isFinite(r.cop[1]) ? r.cop[1] : r.com[1] - r.ph) - r.com[1];
  r.ne = [r.com[0] + (dLz + ry * Fx) / Fy, r.com[2] + (ry * Fz - dLx) / Fy];
}

function runRec(w: World, c: Character, steps: number, each?: (i: number) => void): GrfRec[] {
  const out: GrfRec[] = [];
  for (let i = 0; i < steps; i++) {
    each?.(i);
    w.step();
    const r = rec(w, c);
    newtonEuler(c, r, out.length ? out[out.length - 1]! : null);
    out.push(r);
  }
  return out;
}
/** Statics / LIPM prediction of the CoP: com − pendulumHeight · comAcc / g (horizontal). */
const copPred = (r: GrfRec): [number, number] => [r.com[0] - (r.ph * r.comAcc[0]) / G, r.com[2] - (r.ph * r.comAcc[2]) / G];
const dxz = (a: [number, number], b: [number, number]): number => Math.hypot(a[0] - b[0], a[1] - b[1]);
const neErr = (r: GrfRec[]): number[] => r.filter((x) => Number.isFinite(x.ne[0])).map((x) => dxz([x.cop[0], x.cop[2]], x.ne) * 1000);
const neRawErr = (r: GrfRec[]): number[] => r.filter((x) => Number.isFinite(x.ne[0]) && Number.isFinite(x.copRaw[0])).map((x) => dxz([x.copRaw[0], x.copRaw[2]], x.ne) * 1000);

export interface StandingGrf {
  label: string;
  /** mean / max |weightFraction − expected| over the window. */
  wfErrMean: number;
  wfErrMax: number;
  /** groundForce std (N) and step-to-step noise (N). */
  forceStd: number;
  forceStepNoise: number;
  /** Max |FL + FR − F| (N). */
  feetSumErr: number;
  /** |CoP − COM| horizontal (mm): mean / max; vs the statics prediction com − h·a/g. */
  copComMeanMm: number;
  copComMaxMm: number;
  copPredMeanMm: number;
  copPredMaxMm: number;
  /** |CoP − Newton–Euler prediction| (mm) mean / max (includes dL/dt). */
  copNeMeanMm: number;
  copNeMaxMm: number;
  /** Same for the unclamped CoP (feet copRaw, force-weighted). */
  copRawNeMeanMm: number;
  copNoiseMm: number;
  copMarginMin: number;
  frames: number;
}
function evalStanding(label: string, r: GrfRec[], expectedWf: number): StandingGrf {
  const wfE = r.map((x) => Math.abs(x.wf - expectedWf));
  const cc = r.map((x) => dxz([x.cop[0], x.cop[2]], [x.com[0], x.com[2]]) * 1000);
  const cp = r.map((x) => dxz([x.cop[0], x.cop[2]], copPred(x)) * 1000);
  return {
    label,
    wfErrMean: mean(wfE),
    wfErrMax: Math.max(...wfE),
    forceStd: std(r.map((x) => x.F)),
    forceStepNoise: hfNoise(r.map((x) => x.F)),
    feetSumErr: Math.max(...r.map((x) => Math.abs(x.FL + x.FR - x.F))),
    copComMeanMm: mean(cc),
    copComMaxMm: Math.max(...cc),
    copPredMeanMm: mean(cp),
    copPredMaxMm: Math.max(...cp),
    copNeMeanMm: mean(neErr(r)),
    copNeMaxMm: Math.max(...neErr(r)),
    copRawNeMeanMm: mean(neRawErr(r)),
    copNoiseMm: Math.hypot(hfNoise(r.map((x) => x.cop[0])), hfNoise(r.map((x) => x.cop[2]))) * 1000,
    copMarginMin: Math.min(...r.map((x) => x.copMargin)),
    frames: r.length,
  };
}

export async function standing(): Promise<StandingGrf> {
  const w = await makeWorld(1);
  const c = w.spawnCharacter({ position: [0, 0, 0], heading: 0.4 });
  runRec(w, c, Math.round(0.5 / DT));
  const r = runRec(w, c, Math.round(2 / DT));
  w.dispose();
  return evalStanding('standing, flat', r, 1);
}

export async function slope(deg = 10): Promise<StandingGrf> {
  const ter = await T.slope(deg);
  const c = T.spawnOn(ter.w, ter.surface, 0, 0, Math.PI);
  T.holdAnkles(c, deg);
  runRec(ter.w, c, Math.round(0.5 / DT));
  const r = runRec(ter.w, c, Math.round(1 / DT));
  ter.w.dispose();
  // Normal reaction on a slope: M·g·cos(θ) (friction carries the tangential part).
  return evalStanding(`slope ${deg}° (expect cos θ = ${Math.cos((deg * Math.PI) / 180).toFixed(4)})`, r, Math.cos((deg * Math.PI) / 180));
}

export async function platform(speed = 1): Promise<StandingGrf> {
  let id = -1;
  const ter = await T.flatWith((w) => {
    id = w.addProp({ name: 'platform', shape: { kind: 'box', halfExtents: [3, 0.05, 3] }, position: [0, 0.05, 0], mass: 100, kinematic: true, friction: 1 });
  }, 'platform');
  ter.surface = () => 0.1;
  const c = T.spawnOn(ter.w, ter.surface, 0, 0, 0);
  for (const b of c.bodies) ter.w.backend.setBodyVelocity(b, [speed, 0, 0], [0, 0, 0]);
  let x = 0;
  const move = (): void => {
    x += speed * DT;
    ter.w.moveProp(id, [x, 0.05, 0], [0, 0, 0, 1]);
  };
  runRec(ter.w, c, Math.round(0.5 / DT), move);
  const r = runRec(ter.w, c, Math.round(1 / DT), move);
  ter.w.dispose();
  return evalStanding(`kinematic platform ${speed} m/s`, r, 1);
}

export interface LeanGrf {
  label: string;
  /** Settled COM and CoP shift from neutral standing (mm, horizontal x/z). */
  comShift: [number, number];
  copShift: [number, number];
  /** |copShift − comShift| (mm) and the angle between them (deg). */
  shiftErrMm: number;
  angleDeg: number;
  /** Settled |CoP − statics prediction| (mm), and vs the Newton–Euler prediction. */
  copPredMm: number;
  copNeMm: number;
  wfErr: number;
}
/** Lean by bending the spine (degrees: flexion > 0 forward, lateralBend > 0 toward +X = left). */
export async function lean(label: string, flexion: number, lateralBend: number): Promise<LeanGrf> {
  const settle = async (pose: boolean): Promise<GrfRec[]> => {
    const w = await makeWorld(1);
    const c = w.spawnCharacter({ position: [0, 0, 0], heading: 0 });
    if (pose) {
      const def = createHoldPose({
        id: `grfLean${flexion}_${lateralBend}`,
        pose: (rig) => definePose(rig, { lumbar: { flexion, lateralBend }, thoracic: { flexion, lateralBend } }, { limits: 'clamp' }),
      });
      c.behaviours.start(def, { tone: 3 }, { fadeIn: 0.5 });
    }
    // Steady state: the pose's 0.5 s fade-in starts a whole-body sway (about 1.3 Hz) that the default
    // solver (2 substeps x 40 velocity iterations) damps only slowly with stiff drives (tone 3: COM x
    // 31 mm peak-to-peak in the first second, 6 mm at 5 s; at 2 x 80 or 4 x 40 it is gone by 3-4 s).
    // A 0.5 s mean taken at 2 s sampled that transient (angle error up to ~100 degrees); 4 s of settling and
    // a 2 s mean (about 2.6 sway periods) measure the statics this check is about.
    // No solver change for it: a balancing character damps the sway itself; only a held pose without a
    // balancer shows it.
    runRec(w, c, Math.round(4 / DT));
    const r = runRec(w, c, Math.round(2 / DT));
    w.dispose();
    return r;
  };
  const n = await settle(false), p = await settle(true);
  const m = (r: GrfRec[], k: (x: GrfRec) => number): number => mean(r.map(k));
  const comShift: [number, number] = [(m(p, (x) => x.com[0]) - m(n, (x) => x.com[0])) * 1000, (m(p, (x) => x.com[2]) - m(n, (x) => x.com[2])) * 1000];
  const copShift: [number, number] = [(m(p, (x) => x.cop[0]) - m(n, (x) => x.cop[0])) * 1000, (m(p, (x) => x.cop[2]) - m(n, (x) => x.cop[2])) * 1000];
  const ang = (Math.acos(Math.max(-1, Math.min(1, (comShift[0] * copShift[0] + comShift[1] * copShift[1]) / (Math.hypot(...comShift) * Math.hypot(...copShift))))) * 180) / Math.PI;
  return {
    label,
    comShift,
    copShift,
    shiftErrMm: dxz(copShift, comShift),
    angleDeg: ang,
    copPredMm: mean(p.map((x) => dxz([x.cop[0], x.cop[2]], copPred(x)) * 1000)),
    copNeMm: mean(neErr(p)),
    wfErr: mean(p.map((x) => Math.abs(x.wf - 1))),
  };
}

export interface OneFootGrf {
  frames: number;
  /** Mean right (hanging) foot force (N) and left share of the total. */
  rightForceMean: number;
  leftShareMin: number;
  /** Left-foot CoP margin min (m) and CoP vs statics prediction (mm). */
  copMarginLMin: number;
  copPredMeanMm: number;
  wfErrMean: number;
}
/** Left foot on a 10 cm box, right foot hanging: all weight on the left foot. */
export async function oneFoot(): Promise<OneFootGrf> {
  const ter = await T.flatWith((w) => w.addStatic({ name: 'box', shape: { kind: 'box', halfExtents: [0.15, 0.05, 0.25] }, position: [0.12, 0.05, 0.05], friction: 1 }), 'box');
  ter.surface = (x, z) => (Math.abs(x - 0.12) <= 0.15 && Math.abs(z - 0.05) <= 0.25 ? 0.1 : 0);
  const c = T.spawnOn(ter.w, ter.surface, 0, 0, 0);
  const all = runRec(ter.w, c, Math.round(0.4 / DT));
  ter.w.dispose();
  const r = all.slice(5).filter((x) => x.contactL && !x.contactR);
  return {
    frames: r.length,
    rightForceMean: mean(r.map((x) => x.FR)),
    leftShareMin: Math.min(...r.map((x) => x.FL / x.F)),
    copMarginLMin: Math.min(...r.map((x) => x.copMarginL)),
    copPredMeanMm: mean(r.map((x) => dxz([x.cop[0], x.cop[2]], copPred(x)) * 1000)),
    wfErrMean: mean(r.map((x) => Math.abs(x.wf - 1))),
  };
}

export interface DropGrf {
  height: number;
  /** State time of the first frame with force > 0, and its expected touchdown (free fall). */
  firstForceT: number;
  analyticT: number;
  peakWf: number;
  peakT: number;
  /**
   * Momentum check over the landing (first force until the COM stops descending): ∫(F − M·g + D_y)dt
   * vs M·Δv_y (D = the backend's velocity damping on the body, GrfRec.damp; ≈ 0.1 % here).
   */
  impulseNs: number;
  momentumNs: number;
  /**
   * Same over the whole run (release to settled, 1.5 s): residual (N·s) and relative to M·g·T. Record i
   * describes physics step i (its force) and the state after it; record 0 is the initial state (the
   * world's first update precedes the first physics step), so the sums start at record 1.
   */
  wholeRunResidualNs: number;
  wholeRunRel: number;
  /** Whole-run residual without the damping term. */
  wholeRunRelNoDamping: number;
  /** The definition used before (sums from record 0, no damping): includes a phantom −M·g·dt (≈ −1.1 %). */
  wholeRunRelOld: number;
  airborneWf: number;
  settledWf: number;
}
/** Feet-first drop from `h` (sole height above the floor). */
export async function drop(h = 0.3): Promise<DropGrf> {
  const w = await makeWorld(1);
  const c = w.spawnCharacter({ position: [0, h, 0], heading: 0 });
  const M = c.rig.totalMass;
  const r = runRec(w, c, Math.round(1.5 / DT));
  w.dispose();
  const t0 = r[0]!.t;
  const i0 = r.findIndex((x) => x.F > 1);
  let iStop = i0;
  while (iStop < r.length - 1 && r[iStop]!.vy < 0) iStop++;
  let J = 0;
  for (let i = i0; i <= iStop; i++) J += (r[i]!.F - M * G + r[i]!.damp[1]) * DT;
  const vImpact = i0 > 0 ? -r[i0 - 1]!.vy : NaN;
  let peak = 0, peakI = i0;
  for (let i = i0; i < r.length; i++) if (r[i]!.wf > peak) [peak, peakI] = [r[i]!.wf, i];
  let Jall = 0, Jnd = 0;
  for (let i = 1; i < r.length; i++) {
    Jall += (r[i]!.F - M * G + r[i]!.damp[1]) * DT;
    Jnd += (r[i]!.F - M * G) * DT;
  }
  const T = (r.length - 1) * DT;
  const dP = M * (r[r.length - 1]!.vy - r[0]!.vy);
  const resid = Jall - dP;
  return {
    wholeRunResidualNs: resid,
    wholeRunRel: resid / (M * G * T),
    wholeRunRelNoDamping: (Jnd - dP) / (M * G * T),
    wholeRunRelOld: (Jnd + (r[0]!.F - M * G) * DT - M * r[r.length - 1]!.vy) / (M * G * r.length * DT),
    height: h,
    firstForceT: r[i0]!.t - t0,
    analyticT: Math.sqrt((2 * h) / G),
    peakWf: peak,
    peakT: r[peakI]!.t - t0,
    impulseNs: J,
    momentumNs: M * (r[iStop]!.vy + vImpact),
    airborneWf: Math.max(...r.slice(1, Math.max(2, i0)).map((x) => x.wf)),
    settledWf: mean(r.slice(-20).map((x) => x.wf)),
  };
}

export interface UnweightGrf {
  impulse: number;
  /** weightFraction just before, its minimum after the impulse and the frame offset of the minimum (1 = the first frame after the impulse). */
  before: number;
  min: number;
  minOffset: number;
  /** Momentum balance over 0.5 s after the impulse: J + ∫(F − M·g + D_y)dt − M·Δv_y (N·s; D = damping, see GrfRec.damp). */
  residualNs: number;
  /** Same without the damping term. */
  residualNoDampingNs: number;
  airborneFrames: number;
  /** COM vertical velocity right after the impulse (m/s). */
  vyAfter: number;
  /** weightFraction of the first 8 frames after the impulse. */
  profile: number[];
}
/** Quick upward impulse on the pelvis of a standing character. */
export async function unweight(J = 40): Promise<UnweightGrf> {
  const w = await makeWorld(1);
  const c = w.spawnCharacter({ position: [0, 0, 0], heading: 0 });
  const M = c.rig.totalMass;
  const pre = runRec(w, c, Math.round(0.5 / DT));
  const st = c.sensors.states, o = c.rig.pelvis * STATE_STRIDE;
  c.applyImpulse(c.rig.pelvis, [0, J, 0], [st[o]!, st[o + 1]!, st[o + 2]!]);
  const r = runRec(w, c, Math.round(1 / DT));
  w.dispose();
  let mn = Infinity, mi = -1;
  for (let i = 0; i < 20; i++) if (r[i]!.wf < mn) [mn, mi] = [r[i]!.wf, i];
  let acc = 0, accNd = 0;
  const K = Math.round(0.5 / DT);
  for (let i = 0; i < K; i++) {
    acc += (r[i]!.F - M * G + r[i]!.damp[1]) * DT;
    accNd += (r[i]!.F - M * G) * DT;
  }
  const dv = M * (r[K - 1]!.vy - pre[pre.length - 1]!.vy);
  const resid = J + acc - dv;
  return {
    impulse: J,
    before: pre[pre.length - 1]!.wf,
    min: mn,
    minOffset: mi + 1,
    residualNs: resid,
    residualNoDampingNs: J + accNd - dv,
    airborneFrames: r.filter((x) => x.airborne).length,
    vyAfter: r[0]!.vy,
    profile: r.slice(0, 8).map((x) => x.wf),
  };
}

export interface OneFootLiftGrf {
  /** Single-support frames (right foot loaded, left foot force 0). */
  frames: number;
  liftedForceMax: number;
  stanceShareMin: number;
  /** |net CoP − stance-foot CoP| max (mm) and stance-foot CoP margin min (m). */
  netVsStanceCopMm: number;
  stanceCopMarginMin: number;
  /**
   * Mean |CoP − (com − h·a/g)| (mm); mean |CoP − Newton–Euler| (mm) for the reported (clamped) and the
   * unclamped (copRaw) CoP; mean |groundForce − (M(a_y + g) − D_y)| / (M·g) (dynamic vertical balance,
   * raw per-step a_y and damping D, see newtonEuler).
   */
  copPredMeanMm: number;
  copNeMeanMm: number;
  copRawNeMeanMm: number;
  wfDynErrMean: number;
  /** Stance-foot copRaw margin min (m): negative = the raw CoP is outside the sole (rolling over an edge). */
  stanceCopRawMarginMin: number;
}
/** Standing, then the left leg is lifted (hip 45°, knee 90°): single support on the right foot until it tips. */
export async function oneFootLift(): Promise<OneFootLiftGrf> {
  const w = await makeWorld(1);
  const c = w.spawnCharacter({ position: [0, 0, 0], heading: 0 });
  runRec(w, c, Math.round(0.4 / DT));
  c.behaviours.start(createHoldPose({ id: 'grfLiftLeft', pose: { hip_l: { swing1: -45 }, knee_l: 90 } }), { tone: 2 }, { fadeIn: 0.15 });
  const r: { FL: number; FR: number; F: number; d: number; m: number; mr: number; pred: number; ne: number; neRaw: number; wfDyn: number; ok: boolean }[] = [];
  const M = c.rig.totalMass;
  let prev: GrfRec | null = null;
  for (let i = 0; i < Math.round(0.8 / DT); i++) {
    w.step();
    const f = fr(c);
    const x = rec(w, c);
    newtonEuler(c, x, prev);
    prev = x;
    r.push({
      FL: f.footL.force,
      FR: f.footR.force,
      F: f.groundForce,
      d: Math.hypot(f.cop[0]! - f.footR.cop[0]!, f.cop[2]! - f.footR.cop[2]!) * 1000,
      m: f.footR.copMargin,
      pred: dxz([x.cop[0], x.cop[2]], copPred(x)) * 1000,
      ne: Number.isFinite(x.ne[0]) ? dxz([x.cop[0], x.cop[2]], x.ne) * 1000 : NaN,
      neRaw: Number.isFinite(x.ne[0]) && Number.isFinite(x.copRaw[0]) ? dxz([x.copRaw[0], x.copRaw[2]], x.ne) * 1000 : NaN,
      mr: f.footR.copRawMargin ?? f.footR.copMargin,
      wfDyn: Number.isFinite(x.accRaw[1]) ? Math.abs(x.F - (M * (x.accRaw[1] + G) - x.damp[1])) / (M * G) : NaN,
      ok: f.footL.force === 0 && f.footR.force > 0 && !f.footL.touching && f.uprightness > 0.95,
    });
  }
  w.dispose();
  const s1 = r.filter((x) => x.ok);
  return {
    frames: s1.length,
    liftedForceMax: Math.max(0, ...s1.map((x) => x.FL)),
    stanceShareMin: Math.min(...s1.map((x) => x.FR / x.F)),
    netVsStanceCopMm: Math.max(...s1.map((x) => x.d)),
    stanceCopMarginMin: Math.min(...s1.map((x) => x.m)),
    copPredMeanMm: mean(s1.map((x) => x.pred)),
    copNeMeanMm: mean(s1.filter((x) => Number.isFinite(x.ne)).map((x) => x.ne)),
    copRawNeMeanMm: mean(s1.filter((x) => Number.isFinite(x.neRaw)).map((x) => x.neRaw)),
    stanceCopRawMarginMin: Math.min(...s1.map((x) => x.mr)),
    wfDynErrMean: mean(s1.filter((x) => Number.isFinite(x.wfDyn)).map((x) => x.wfDyn)),
  };
}

export interface RestingGrf {
  label: string;
  posture: string;
  /** Settled (last 0.5 s of 3 s) weightFraction: mean and max |wf − 1|. */
  wfMean: number;
  wfErrMax: number;
  /** Share of the total normal force per part (parts carrying > 1 %), settled means. */
  shares: Record<string, number>;
  frames: number;
}
/**
 * Resting on other parts than the feet: 'supine' / 'prone' (limp, lying flat) or 'allFours'
 * (face down, then held with hips / knees / shoulders flexed 90° so it lands on hands, forearms,
 * shins — the arms are too weak to keep the head off the ground). Σ normal force should be M·g.
 */
export async function resting(kind: 'supine' | 'prone' | 'allFours'): Promise<RestingGrf> {
  const w = await makeWorld(1);
  const c = w.spawnCharacter({ position: [0, 0, 0], heading: 0 });
  const a = (kind === 'supine' ? -1 : 1) * Math.PI / 4;
  const pelvisY = c.rig.partRestPosition[c.rig.pelvis * 3 + 1]!;
  placeRotated(w, c, [0, 0, 0], 0, [Math.sin(a), 0, 0, Math.cos(a)], [0, pelvisY, 0]);
  const lift = kind === 'allFours' ? 0.55 : 0.01;
  const P = c.rig.partCount, st = new Float32Array(P * STATE_STRIDE);
  w.backend.readStates(c.bodies, st);
  const low = lowestPoint(w, c);
  for (let i = 0; i < P; i++) {
    const o = i * STATE_STRIDE;
    w.backend.setBodyPose(c.bodies[i]!, [st[o]!, st[o + 1]! - low + lift, st[o + 2]!], [st[o + 3]!, st[o + 4]!, st[o + 5]!, st[o + 6]!]);
  }
  if (kind === 'allFours') {
    const pose = createHoldPose({
      id: 'grfAllFours',
      pose: (rig) => definePose(rig, {
        hip_l: { flexion: 90 }, hip_r: { flexion: 90 }, knee_l: 90, knee_r: 90, shoulder_l: { flexion: 90 }, shoulder_r: { flexion: 90 },
        elbow_l: 0, elbow_r: 0, neck: { flexion: -30 }, head: { flexion: -20 },
      }, { limits: 'clamp' }),
    });
    c.behaviours.start(pose, { tone: 3 }, { fadeIn: 0 });
  } else startLimp(c);
  runRec(w, c, Math.round(2.5 / DT));
  const sums = new Float64Array(P);
  const r: GrfRec[] = [];
  for (let i = 0; i < Math.round(0.5 / DT); i++) {
    w.step();
    r.push(rec(w, c));
    const pf = fr(c).partForce;
    for (let p = 0; p < P; p++) sums[p] = sums[p]! + (pf ? pf[p]! : 0);
  }
  const posture = fr(c).posture;
  w.dispose();
  const tot = sums.reduce((x, y) => x + y, 0);
  const shares: Record<string, number> = {};
  for (let p = 0; p < P; p++) if (sums[p]! / tot > 0.01) shares[c.rig.partNames[p]!] = sums[p]! / tot;
  return {
    label: kind,
    posture,
    wfMean: mean(r.map((x) => x.wf)),
    wfErrMax: Math.max(...r.map((x) => Math.abs(x.wf - 1))),
    shares,
    frames: r.length,
  };
}
