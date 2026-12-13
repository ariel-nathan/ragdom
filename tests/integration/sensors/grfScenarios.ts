/**
 * Ground reaction / centre of pressure scenarios on real physics (world foot-load estimate from
 * the ankle joint reactions). Ground truth: statics / momentum balance from body states.
 */
import { createHoldPose, definePose } from '../../../src/behaviours/index.js';
import { STATE_STRIDE } from '../../../src/core/types.js';
import type { CompleteSensorFrame } from '../../../src/sensors/types.js';
import type { Character, World } from '../../../src/world/types.js';
import { DT, G, hfNoise, makeWorld, mean, std } from './scenarios.js';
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
  /** Angular momentum about the COM (frame value). */
  L: [number, number, number];
  /**
   * Newton–Euler CoP prediction (x, z) from kinematics only: ground force F = M(a + g·ŷ) acting at
   * p with (p − com) × F = dL/dt and p.y = the measured CoP height; NaN on the first frame.
   */
  ne: [number, number];
}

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
    L: [f.angularMomentum[0]!, f.angularMomentum[1]!, f.angularMomentum[2]!],
    ne: [NaN, NaN],
  };
}
/** Fill r.ne from the previous record's angular momentum (call in step order; null resets). */
function newtonEuler(c: Character, r: GrfRec, prev: GrfRec | null): void {
  if (!prev) return;
  const M = c.rig.totalMass;
  const Fx = M * r.comAcc[0], Fy = M * (r.comAcc[1] + G), Fz = M * r.comAcc[2];
  const dLx = (r.L[0] - prev.L[0]) / DT, dLz = (r.L[2] - prev.L[2]) / DT;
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

export async function platform(): Promise<StandingGrf> {
  let id = -1;
  const ter = await T.flatWith((w) => {
    id = w.addProp({ name: 'platform', shape: { kind: 'box', halfExtents: [3, 0.05, 3] }, position: [0, 0.05, 0], mass: 100, kinematic: true, friction: 1 });
  }, 'platform');
  ter.surface = () => 0.1;
  const c = T.spawnOn(ter.w, ter.surface, 0, 0, 0);
  for (const b of c.bodies) ter.w.backend.setBodyVelocity(b, [1, 0, 0], [0, 0, 0]);
  let x = 0;
  const move = (): void => {
    x += DT;
    ter.w.moveProp(id, [x, 0.05, 0], [0, 0, 0, 1]);
  };
  runRec(ter.w, c, Math.round(0.5 / DT), move);
  const r = runRec(ter.w, c, Math.round(1 / DT), move);
  ter.w.dispose();
  return evalStanding('kinematic platform 1 m/s', r, 1);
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
    runRec(w, c, Math.round(2 / DT));
    const r = runRec(w, c, Math.round(0.5 / DT));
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
  /** Momentum check over the landing (first force until the COM stops descending): ∫(F − M·g)dt vs M·Δv_y. */
  impulseNs: number;
  momentumNs: number;
  /** Same over the whole run (release to settled, 1.5 s): residual (N·s) and relative to M·g·T. */
  wholeRunResidualNs: number;
  wholeRunRel: number;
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
  for (let i = i0; i <= iStop; i++) J += (r[i]!.F - M * G) * DT;
  const vImpact = i0 > 0 ? -r[i0 - 1]!.vy : NaN;
  let peak = 0, peakI = i0;
  for (let i = i0; i < r.length; i++) if (r[i]!.wf > peak) [peak, peakI] = [r[i]!.wf, i];
  let Jall = 0;
  for (let i = 0; i < r.length; i++) Jall += (r[i]!.F - M * G) * DT;
  const resid = Jall - M * (r[r.length - 1]!.vy - 0);
  return {
    wholeRunResidualNs: resid,
    wholeRunRel: resid / (M * G * r.length * DT),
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
  /** Momentum balance over 0.5 s after the impulse: J + ∫(F − M·g)dt − M·Δv_y (N·s). */
  residualNs: number;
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
  let acc = 0;
  const K = Math.round(0.5 / DT);
  for (let i = 0; i < K; i++) acc += (r[i]!.F - M * G) * DT;
  const resid = J + acc - M * (r[K - 1]!.vy - pre[pre.length - 1]!.vy);
  return {
    impulse: J,
    before: pre[pre.length - 1]!.wf,
    min: mn,
    minOffset: mi + 1,
    residualNs: resid,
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
  /** Mean |CoP − (com − h·a/g)| (mm) and mean |weightFraction − 1 − a_y/g| (dynamic vertical balance). */
  copPredMeanMm: number;
  copNeMeanMm: number;
  wfDynErrMean: number;
}
/** Standing, then the left leg is lifted (hip 45°, knee 90°): single support on the right foot until it tips. */
export async function oneFootLift(): Promise<OneFootLiftGrf> {
  const w = await makeWorld(1);
  const c = w.spawnCharacter({ position: [0, 0, 0], heading: 0 });
  runRec(w, c, Math.round(0.4 / DT));
  c.behaviours.start(createHoldPose({ id: 'grfLiftLeft', pose: { hip_l: { swing1: -45 }, knee_l: 90 } }), { tone: 2 }, { fadeIn: 0.15 });
  const r: { FL: number; FR: number; F: number; d: number; m: number; pred: number; ne: number; wfDyn: number; ok: boolean }[] = [];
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
      wfDyn: Math.abs(x.wf - 1 - x.comAcc[1] / G),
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
    wfDynErrMean: mean(s1.map((x) => x.wfDyn)),
  };
}
