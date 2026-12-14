/**
 * Real-world sensor scenarios: the real World (Jolt backend, humanoid rig, muscles,
 * sensors, behaviour stack) driven into situations, with per-step sensor traces and
 * independently computed ground truth. Shared by tests/integration/sensors/*.test.ts
 * and scripts/sensors-report.ts. Each scenario returns plain numbers (no assertions).
 */
import { STATE_STRIDE, type Quat, type Vec3 } from '../../../src/core/types.js';
import { polygonAreaFromAbove } from '../../../src/core/math.js';
import { createWorld } from '../../../src/world/index.js';
import { createShimWorld } from './worldShim.js';
import { createHoldPose, definePose, holdPose, relax } from '../../../src/behaviours/index.js';
import { restPose } from '../../../src/rig/index.js';
import { applyTrunkImpulse, spineSplitOf } from '../../../src/rig/variants.js';
import type { Character, World } from '../../../src/world/types.js';
import type { Posture, SensorFrame } from '../../../src/sensors/types.js';

export const DT = 1 / 60;
export const G = 9.81;
const DEG = Math.PI / 180;

// ---- small numeric helpers --------------------------------------------------------------------
export const mean = (xs: readonly number[]): number => (xs.length ? xs.reduce((s, x) => s + x, 0) / xs.length : NaN);
export const std = (xs: readonly number[]): number => {
  if (xs.length < 2) return 0;
  const m = mean(xs);
  return Math.sqrt(xs.reduce((s, x) => s + (x - m) * (x - m), 0) / (xs.length - 1));
};
export const rms = (xs: readonly number[]): number => (xs.length ? Math.sqrt(xs.reduce((s, x) => s + x * x, 0) / xs.length) : NaN);
export const maxAbs = (xs: readonly number[]): number => xs.reduce((m, x) => Math.max(m, Math.abs(x)), 0);
export const wrap = (a: number): number => Math.atan2(Math.sin(a), Math.cos(a));
/** Angle (deg) between two horizontal directions given as (x, z). */
export const angleBetweenXZ = (ax: number, az: number, bx: number, bz: number): number =>
  Math.abs(wrap(Math.atan2(ax, az) - Math.atan2(bx, bz))) / DEG;
/** High-frequency part of a signal: RMS of (x − centred 5-sample moving average). Separates sensor noise from slow sway. */
export function hfNoise(xs: readonly number[]): number {
  const r: number[] = [];
  for (let i = 2; i < xs.length - 2; i++) r.push(xs[i]! - (xs[i - 2]! + xs[i - 1]! + xs[i]! + xs[i + 1]! + xs[i + 2]!) / 5);
  return rms(r);
}

// ---- world -----------------------------------------------------------------------------------
/** World with no ground (terrain builders add their own), with the moving-ground shim (see worldShim.ts). */
export async function makeWorldBare(seed = 1, shim = true): Promise<World> {
  return shim ? createShimWorld(seed) : createWorld({ seed });
}

export async function makeWorld(seed = 1): Promise<World> {
  const w = await createWorld({ seed });
  w.addStatic({ name: 'ground', shape: { kind: 'box', halfExtents: [100, 1, 100] }, position: [0, -1, 0], friction: 1 });
  return w;
}

/** Rest-pose COM height above the feet's ground point (from the rig's rest positions). */
export function restComHeight(c: Character): number {
  let s = 0;
  for (let i = 0; i < c.rig.partCount; i++) s += c.rig.partMass[i]! * c.rig.partRestPosition[i * 3 + 1]!;
  return s / c.rig.totalMass;
}

export function startLimp(c: Character, period = 0): void {
  c.behaviours.start(relax, { relaxation: 1, upperPeriod: period, lowerPeriod: period, persist: true }, { fadeIn: 0 });
}

/** Heading as a unit (x, z) direction: forward of a character spawned with heading h. */
export const forwardOf = (h: number): [number, number] => [Math.sin(h), Math.cos(h)];
/** Left of a character spawned with heading h (left = +X at heading 0). */
export const leftOf = (h: number): [number, number] => [Math.cos(h), -Math.sin(h)];

function qmul(a: Quat, b: Quat): Quat {
  return [
    a[3] * b[0] + a[0] * b[3] + a[1] * b[2] - a[2] * b[1],
    a[3] * b[1] - a[0] * b[2] + a[1] * b[3] + a[2] * b[0],
    a[3] * b[2] + a[0] * b[1] - a[1] * b[0] + a[2] * b[3],
    a[3] * b[3] - a[0] * b[0] - a[1] * b[1] - a[2] * b[2],
  ];
}
function qrot(q: Quat, v: Vec3): Vec3 {
  const [x, y, z, w] = q;
  const tx = 2 * (y * v[2] - z * v[1]), ty = 2 * (z * v[0] - x * v[2]), tz = 2 * (x * v[1] - y * v[0]);
  return [v[0] + w * tx + (y * tz - z * ty), v[1] + w * ty + (z * tx - x * tz), v[2] + w * tz + (x * ty - y * tx)];
}

/**
 * Teleport the whole character into its rest pose rotated rigidly by `rot` about `pivot`
 * (rest pose placed at `position` with `heading` first). Velocities zeroed.
 */
export function placeRotated(w: World, c: Character, position: Vec3, heading: number, rot: Quat, pivot: Vec3): void {
  c.reset(position, heading);
  const n = c.rig.partCount;
  const pos = new Float64Array(n * 3), q = new Float64Array(n * 4);
  restPose(c.rig, position, heading, pos, q);
  for (let i = 0; i < n; i++) {
    const r: Vec3 = [pos[i * 3]! - pivot[0], pos[i * 3 + 1]! - pivot[1], pos[i * 3 + 2]! - pivot[2]];
    const p = qrot(rot, r);
    const qi = qmul(rot, [q[i * 4]!, q[i * 4 + 1]!, q[i * 4 + 2]!, q[i * 4 + 3]!]);
    w.backend.setBodyPose(c.bodies[i]!, [p[0] + pivot[0], p[1] + pivot[1], p[2] + pivot[2]], qi);
    w.backend.setBodyVelocity(c.bodies[i]!, [0, 0, 0], [0, 0, 0]);
  }
}

/** View of one part's state in the sensor frame (valid until the next step). */
export function partState(c: Character, part: number): Float32Array {
  return c.sensors.states.subarray(part * STATE_STRIDE, (part + 1) * STATE_STRIDE);
}

// ---- independent ground truth for lying postures ------------------------------------------------
export type LyingTruth = 'prone' | 'supine' | 'side_l' | 'side_r' | 'seated' | 'notLying' | 'ambiguous';
/**
 * Ground truth computed from raw body states (not from the sensor frame): the chest's
 * anatomical axes (rest-relative: q·conj(q_rest) applied to the heading-0 axes left = +X,
 * up = +Y, forward = +Z), the pelvis height and the COM height above the ground plane y = 0.
 * Lying = torso within 60° of horizontal AND pelvis below 0.2 × stature AND COM below 0.25 ×
 * stature (physical definition of the brief; same numbers as the sensor's documented classes).
 * The torso angle is taken against the line from the feet to the head when that line is within 35° of
 * horizontal (a body lying along stairs or a slope; ~0 correction on flat ground).
 * Torso within 60° of vertical with the pelvis below 0.2 × stature = 'seated'.
 * Which side is down = the anatomical axis pointing most steeply down; 'ambiguous' when the two
 * steepest candidates are within 0.1 (≈ 6°) of each other (a 45° roll has no right answer).
 */
export function lyingTruth(c: Character, states: Float32Array): { truth: LyingTruth; up: number; fwdY: number; leftY: number } {
  const rig = c.rig;
  const o = rig.chest * STATE_STRIDE;
  const q: Quat = [states[o + 3]!, states[o + 4]!, states[o + 5]!, states[o + 6]!];
  const r0 = rig.partRestRotation;
  const qr: Quat = [-r0[rig.chest * 4]!, -r0[rig.chest * 4 + 1]!, -r0[rig.chest * 4 + 2]!, r0[rig.chest * 4 + 3]!];
  const rel = qmul(q, qr);
  const up = qrot(rel, [0, 1, 0])[1];
  const fwdY = qrot(rel, [0, 0, 1])[1];
  const leftY = qrot(rel, [1, 0, 0])[1];
  let com = 0;
  for (let i = 0; i < rig.partCount; i++) com += rig.partMass[i]! * states[i * STATE_STRIDE + 1]!;
  com /= rig.totalMass;
  const pelvisY = states[rig.pelvis * STATE_STRIDE + 1]!;
  const H = rig.def.stature;
  if (up > 0.5 && pelvisY < 0.2 * H) return { truth: 'seated', up, fwdY, leftY }; // torso up, pelvis on the floor
  // Lying along an incline (stairs, slope): uprightness against the line from the feet to the head when
  // that line is within 35° of horizontal (part centres only; on flat ground the correction is ~0).
  const ho = rig.head * STATE_STRIDE, fl = rig.footL * STATE_STRIDE, fr = rig.footR * STATE_STRIDE;
  const fx = (states[fl]! + states[fr]!) / 2, fy = (states[fl + 1]! + states[fr + 1]!) / 2, fz = (states[fl + 2]! + states[fr + 2]!) / 2;
  const incline = Math.atan2(states[ho + 1]! - fy, Math.hypot(states[ho]! - fx, states[ho + 2]! - fz));
  const upL = Math.abs(incline) <= (35 * Math.PI) / 180 ? Math.sin(Math.asin(Math.max(-1, Math.min(1, up))) - incline) : up;
  if (!(Math.abs(upL) < 0.5 && pelvisY < 0.2 * H && com < 0.25 * H)) return { truth: 'notLying', up, fwdY, leftY };
  const cands: [LyingTruth, number][] = [['prone', -fwdY], ['supine', fwdY], ['side_l', -leftY], ['side_r', leftY]];
  cands.sort((a, b) => b[1] - a[1]);
  const truth = cands[0]![1] - cands[1]![1] < 0.1 ? 'ambiguous' : cands[0]![0];
  return { truth, up, fwdY, leftY };
}

/** Number of posture changes in a trace. */
export const postureChanges = (ps: readonly Posture[]): number => ps.reduce((n, p, i) => (i > 0 && p !== ps[i - 1] ? n + 1 : n), 0);

// ---- per-step sample ---------------------------------------------------------------------------
/**
 * Simulation time of the state the sensor frame describes. World.step() runs the sensors on the
 * states read BEFORE the physics step (with the contacts the previous physics step produced), then
 * advances time: after w.step() the frame describes t = w.time − dt, and a contact flag in it
 * means the touch happened during the physics step that ended at that time.
 */
export const stateTime = (w: World): number => w.time - DT;

export interface Sample {
  t: number;
  posture: Posture;
  footL: boolean;
  footR: boolean;
  supportCount: number;
  supportArea: number;
  margin: number;
  comMargin: number;
  comHeight: number;
  comY: number;
  comX: number;
  comZ: number;
  heading: number;
  restTime: number;
  comAcc: Vec3;
  cp: [number, number];
  fall: [number, number];
  airborne: boolean;
  tti: [number, number, number];
  impactSpeed: number;
  /** Approach speed (m/s) of the first-landing parts: max over head/chest/pelvis, and over both feet. */
  trunkImpact: number;
  feetImpact: number;
  /** Approach speed (m/s) per part head/chest/pelvis. */
  trunkImpacts: [number, number, number];
  chestContact: boolean;
  pelvisContact: boolean;
  headContact: boolean;
  anyContact: boolean;
  nonFoot: boolean;
  /** Independent lying ground truth for this step (see lyingTruth). */
  truth: LyingTruth;
}
export function sample(c: Character, t: number): Sample {
  const f: SensorFrame = c.sensors;
  const poly = f.supportPolygon;
  let comX = 0, comY = 0, comZ = 0;
  for (let i = 0; i < c.rig.partCount; i++) {
    const m = c.rig.partMass[i]!, o = i * STATE_STRIDE;
    comX += m * f.states[o]!;
    comY += m * f.states[o + 1]!;
    comZ += m * f.states[o + 2]!;
  }
  comX /= c.rig.totalMass;
  comY /= c.rig.totalMass;
  comZ /= c.rig.totalMass;
  let any = false;
  for (let i = 0; i < c.rig.partCount; i++) if (f.partContact[i] === 1) any = true;
  return {
    t,
    posture: f.posture,
    footL: f.footL.contact,
    footR: f.footR.contact,
    supportCount: f.supportCount,
    supportArea: f.supportCount >= 3 ? Math.abs(polygonAreaFromAbove(poly, f.supportCount)) : 0,
    margin: f.stabilityMargin,
    comMargin: f.comMargin,
    comHeight: f.comHeight,
    comY,
    comX,
    comZ,
    heading: f.heading,
    restTime: f.restTime,
    comAcc: [f.comAcc[0]!, f.comAcc[1]!, f.comAcc[2]!],
    cp: [f.capturePoint[0]!, f.capturePoint[2]!],
    fall: [f.fallDirection[0]!, f.fallDirection[2]!],
    airborne: f.airborne,
    tti: [f.timeToImpact[0]!, f.timeToImpact[1]!, f.timeToImpact[2]!],
    impactSpeed: f.impactSpeed,
    trunkImpact: Math.max(f.partImpactSpeed[c.rig.head]!, f.partImpactSpeed[c.rig.chest]!, f.partImpactSpeed[c.rig.pelvis]!),
    feetImpact: Math.max(f.partImpactSpeed[c.rig.footL]!, f.partImpactSpeed[c.rig.footR]!),
    trunkImpacts: [f.partImpactSpeed[c.rig.head]!, f.partImpactSpeed[c.rig.chest]!, f.partImpactSpeed[c.rig.pelvis]!],
    chestContact: f.partContact[c.rig.chest] === 1,
    pelvisContact: f.partContact[c.rig.pelvis] === 1,
    headContact: f.partContact[c.rig.head] === 1,
    anyContact: any,
    nonFoot: f.nonFootContact,
    truth: lyingTruth(c, f.states).truth,
  };
}

function runFor(w: World, c: Character, steps: number, out: Sample[], extra?: (i: number) => void): void {
  for (let i = 0; i < steps; i++) {
    extra?.(i);
    w.step();
    out.push(sample(c, stateTime(w)));
  }
}

// ---- (a) standing ------------------------------------------------------------------------------
export interface StandingResult {
  heading: number;
  samples: Sample[];
  settle: number;
  expectedComHeight: number;
  marginMean: number;
  marginStd: number;
  marginHf: number;
  cpStdMm: number;
  cpNoiseMm: number;
  comAccRms: number;
  comAccHf: number;
  headingDriftDeg: number;
  supportAreaMean: number;
  supportCountMin: number;
  comHeightMean: number;
  restTimeEnd: number;
  sensorsMsPerChar: number;
}
export async function standing(heading: number, seconds = 2, settle = 0.5): Promise<StandingResult> {
  const w = await makeWorld();
  const c = w.spawnCharacter({ position: [0.3, 0, -0.2], heading });
  const samples: Sample[] = [];
  let sensMs = 0;
  const n = Math.round((seconds + settle) / DT);
  const skip = Math.round(settle / DT);
  for (let i = 0; i < n; i++) {
    w.step();
    if (i >= skip) sensMs += w.timings.sensors;
    samples.push(sample(c, stateTime(w)));
  }
  const s = samples.slice(skip);
  const margins = s.map((x) => x.margin);
  const cpx = s.map((x) => x.cp[0]), cpz = s.map((x) => x.cp[1]);
  const acc = s.map((x) => Math.hypot(...x.comAcc));
  const r: StandingResult = {
    heading,
    samples,
    settle,
    expectedComHeight: restComHeight(c),
    marginMean: mean(margins),
    marginStd: std(margins),
    marginHf: hfNoise(margins),
    cpStdMm: 1000 * Math.hypot(std(cpx), std(cpz)),
    cpNoiseMm: 1000 * Math.hypot(hfNoise(cpx), hfNoise(cpz)),
    comAccRms: rms(acc),
    comAccHf: Math.hypot(hfNoise(s.map((x) => x.comAcc[0])), hfNoise(s.map((x) => x.comAcc[1])), hfNoise(s.map((x) => x.comAcc[2]))),
    headingDriftDeg: maxAbs(samples.map((x) => wrap(x.heading - heading))) / DEG,
    supportAreaMean: mean(s.map((x) => x.supportArea)),
    supportCountMin: Math.min(...s.map((x) => x.supportCount)),
    comHeightMean: mean(s.map((x) => x.comHeight)),
    restTimeEnd: samples[samples.length - 1]!.restTime,
    sensorsMsPerChar: sensMs / (n - skip),
  };
  w.dispose();
  return r;
}

// ---- (b) pinned in the air -------------------------------------------------------------------
export interface PinnedResult {
  samples: Sample[];
  comAccMax: number;
}
export async function pinnedHigh(height = 1.3, seconds = 1): Promise<PinnedResult> {
  const w = await makeWorld();
  const tmp = w.spawnCharacter({ position: [0, 0, 0] });
  const lift = height - tmp.rig.partRestPosition[tmp.rig.pelvis * 3 + 1]!;
  w.removeCharacter(tmp);
  const c = w.spawnCharacter({ position: [0, lift, 0] });
  c.setPinned(c.rig.pelvis, true);
  const samples: Sample[] = [];
  runFor(w, c, Math.round(seconds / DT), samples);
  w.dispose();
  return { samples, comAccMax: Math.max(...samples.slice(1).map((x) => Math.hypot(...x.comAcc))) };
}

// ---- (c) drops -------------------------------------------------------------------------------
export interface DropResult {
  kind: 'feet' | 'flat';
  height: number;
  samples: Sample[];
  /** Time the sensors first report support / any contact (s after release). */
  firstContactT: number;
  /** Analytic free-fall time of the lowest point over `height`. */
  analyticT: number;
  /** Per part (head, chest, pelvis): impact time predicted 3 steps after release (elapsed + TTI) vs that part's first contact (s after release). */
  ttiPred: [number, number, number];
  ttiActual: [number, number, number];
  /** Approach speed (m/s) of the landing parts (feet, or head/chest/pelvis for flat drops) at first contact, vs sqrt(2 g h). */
  impactSpeed: number;
  /** frame.impactSpeed (max over ALL parts) at first contact: includes limbs whipped down by the joints after the trunk lands. */
  impactSpeedAllParts: number;
  analyticSpeed: number;
  airborneAll: boolean;
}
/** Feet-first limp drop: spawn raised by `height` (+2 mm spawn clearance). */
export async function dropFeet(height = 0.5): Promise<DropResult> {
  const w = await makeWorld();
  const c = w.spawnCharacter({ position: [0, height, 0], heading: 0 });
  startLimp(c);
  return finishDrop(w, c, 'feet', height + 0.002);
}
/**
 * Flat drop: the limp body rotated 90° about its left axis (face down, horizontal) with its
 * lowest point `height` above the ground, so head, chest and pelvis all land ballistically.
 */
export async function dropFlat(height = 0.5, faceDown = true): Promise<DropResult> {
  const w = await makeWorld();
  const c = w.spawnCharacter({ position: [0, 0, 0], heading: 0 });
  // Rotation about +X by ±90°: +90 sends +Y (up) to +Z: lying face down along +Z.
  const a = (faceDown ? 1 : -1) * Math.PI / 4;
  const rot: Quat = [Math.sin(a), 0, 0, Math.cos(a)];
  const pelvisY = c.rig.partRestPosition[c.rig.pelvis * 3 + 1]!;
  placeRotated(w, c, [0, 0, 0], 0, rot, [0, pelvisY, 0]);
  shiftCharacter(w, c, height + 0.002 - lowestPoint(w, c));
  startLimp(c);
  return finishDrop(w, c, 'flat', height + 0.002);
}

/** Lowest point of every part (exact for spheres/capsules/boxes) from the backend's current poses. */
export function lowestPoint(w: World, c: Character): number {
  const st = new Float32Array(c.rig.partCount * STATE_STRIDE);
  w.backend.readStates(c.bodies, st);
  let low = Infinity;
  for (let i = 0; i < c.rig.partCount; i++) {
    const o = i * STATE_STRIDE;
    const q: Quat = [st[o + 3]!, st[o + 4]!, st[o + 5]!, st[o + 6]!];
    const sh = c.rig.def.parts[i]!.shape;
    let ext = 0;
    if (sh.kind === 'sphere') ext = sh.radius;
    else if (sh.kind === 'capsule') ext = Math.abs(qrot(q, [0, sh.halfHeight, 0])[1]) + sh.radius;
    else if (sh.kind === 'box') {
      const h = sh.halfExtents;
      ext = Math.abs(qrot(q, [h[0], 0, 0])[1]) + Math.abs(qrot(q, [0, h[1], 0])[1]) + Math.abs(qrot(q, [0, 0, h[2]])[1]);
    }
    low = Math.min(low, st[o + 1]! - ext);
  }
  return low;
}
function shiftCharacter(w: World, c: Character, dy: number): void {
  const st = new Float32Array(c.rig.partCount * STATE_STRIDE);
  w.backend.readStates(c.bodies, st);
  for (let i = 0; i < c.rig.partCount; i++) {
    const o = i * STATE_STRIDE;
    w.backend.setBodyPose(c.bodies[i]!, [st[o]!, st[o + 1]! + dy, st[o + 2]!], [st[o + 3]!, st[o + 4]!, st[o + 5]!, st[o + 6]!]);
  }
}

function finishDrop(w: World, c: Character, kind: 'feet' | 'flat', h: number): DropResult {
  const samples: Sample[] = [];
  runFor(w, c, Math.round(1.5 / DT), samples);
  const t0 = samples[0]!.t; // release: the first frame describes the spawn state
  const firstIdx = samples.findIndex((s) => kind === 'feet' ? s.footL || s.footR || s.anyContact : s.anyContact);
  const firstContactT = firstIdx >= 0 ? samples[firstIdx]!.t - t0 : NaN; // state time of the first frame with support/contact
  // Prediction sample: 3 steps after release (acceleration estimate settled); predicted time = t + tti.
  // Actual: the part's contact first appears in the frame of state time t_c, so it touched during
  // (t_c − dt, t_c]: reported as the interval midpoint t_c − dt/2 (quantisation ±dt/2).
  const k = 3;
  const ps = samples[k]!;
  const contactKeys = ['headContact', 'chestContact', 'pelvisContact'] as const;
  const ttiPred: [number, number, number] = [0, 0, 0], ttiActual: [number, number, number] = [0, 0, 0];
  for (let j = 0; j < 3; j++) {
    ttiPred[j] = ps.t - t0 + ps.tti[j]!;
    const idx = samples.findIndex((s) => s[contactKeys[j]!]);
    ttiActual[j] = idx >= 0 ? samples[idx]!.t - t0 - DT / 2 : NaN;
  }
  // Approach speed reported at the first contact (contacts arrive one step after the touch,
  // so the first two samples from the first support/contact report are considered).
  const firstCt = samples.findIndex((s) => s.anyContact);
  const win = firstCt >= 0 ? samples.slice(firstCt, firstCt + 2) : [];
  let impactSpeed = win.length ? Math.max(...win.map((s) => s.feetImpact)) : NaN;
  if (kind === 'flat') {
    // Each trunk part's approach speed on the frame where that part's contact first appears.
    impactSpeed = 0;
    for (let j = 0; j < 3; j++) {
      const idx = samples.findIndex((s) => s[(['headContact', 'chestContact', 'pelvisContact'] as const)[j]!]);
      if (idx >= 0) impactSpeed = Math.max(impactSpeed, samples[idx]!.trunkImpacts[j]!);
    }
  }
  const impactSpeedAllParts = win.length ? Math.max(...win.map((s) => s.impactSpeed)) : NaN;
  const airborneAll = samples.slice(0, Math.max(1, firstIdx)).every((s) => s.airborne);
  w.dispose();
  return { kind, height: h, samples, firstContactT, analyticT: Math.sqrt((2 * h) / G), ttiPred, ttiActual, impactSpeed, impactSpeedAllParts, analyticSpeed: Math.sqrt(2 * G * h), airborneAll };
}

// ---- (d)/(e) pushes and collapses -------------------------------------------------------------
export type PushDir = 'front' | 'back' | 'left' | 'right';
/** A push "from behind" moves the character forward. `dir` = the direction the body is pushed toward. */
export interface FallResult {
  label: string;
  heading: number;
  pushDir: [number, number] | null;
  samples: Sample[];
  /** First step (index) where the capture point is outside the support polygon (margin < 0). */
  cpOutIdx: number;
  /** Capture point leaves the polygon on the push side: (cp − support centre)·push > 0 at cpOutIdx. */
  cpOutAlongPush: boolean;
  /** Angle (deg) between fallDirection and the push direction, 3 steps after the capture point left the polygon. */
  fallDirErrDeg: number;
  /** Direction the COM actually went (horizontal displacement from before the push to the 10 % height drop). */
  actualDir: [number, number];
  /** Angle (deg) between the actual COM fall direction and the push. */
  actualVsPushDeg: number;
  /** Angle (deg) between fallDirection (same sample as fallDirErrDeg) and the actual COM fall direction. */
  fallDirVsActualDeg: number;
  /** Posture sequence after the first lying classification (run-length: posture@time). */
  lyingSequence: string;
  /** Seconds between margin < 0 and comY dropping by 10 % of its start value. */
  leadTime: number;
  fell: boolean;
  finalPosture: Posture;
  truth: LyingTruth;
  truthUp: number;
  flickerLastSecond: number;
  /** Lying class changes after the body first came to rest lying (any time). */
  lyingFlicker: number;
}
/**
 * Impulse at the chest's centre of mass: today's chest body (spine_upper). On a split-spine rig that body is the top half
 * of today's chest, so the impulse is shared over both halves (applyTrunkImpulse: the same linear and angular impulse as
 * on today's single body).
 */
function chestImpulse(c: Character, j: Vec3, st: ArrayLike<number>): void {
  if (spineSplitOf(c.rig.def)) applyTrunkImpulse(c, 'spine_upper', j);
  else c.applyImpulse(c.rig.chest, j, [st[0]!, st[1]!, st[2]!]);
}

export async function pushFall(heading: number, dir: PushDir, impulse: number, seed = 1): Promise<FallResult> {
  const w = await makeWorld(seed);
  const c = w.spawnCharacter({ position: [0, 0, 0], heading });
  const settleSteps = Math.round(0.5 / DT);
  for (let i = 0; i < settleSteps; i++) w.step();
  const [fx, fz] = forwardOf(heading), [lx, lz] = leftOf(heading);
  const d: [number, number] = dir === 'front' ? [fx, fz] : dir === 'back' ? [-fx, -fz] : dir === 'left' ? [lx, lz] : [-lx, -lz];
  const base = sample(c, stateTime(w));
  const st = partState(c, c.rig.chest);
  chestImpulse(c, [d[0] * impulse, 0, d[1] * impulse], st);
  return finishFall(w, c, `push ${dir} ${impulse}Ns h=${(heading / DEG).toFixed(0)}°`, heading, d, base, 4);
}
/** Limp collapse with a small nudge (N·s) at the chest toward `nudgeAngle` (world, about Y, 0 = +Z). */
export async function limpCollapse(seed: number, nudgeAngle: number, nudge = 8, heading = 0): Promise<FallResult> {
  const w = await makeWorld(seed);
  const c = w.spawnCharacter({ position: [0, 0, 0], heading });
  for (let i = 0; i < 20; i++) w.step();
  const base = sample(c, stateTime(w));
  startLimp(c, 0.2);
  const d: [number, number] = [Math.sin(nudgeAngle), Math.cos(nudgeAngle)];
  const st = partState(c, c.rig.chest);
  chestImpulse(c, [d[0] * nudge, 0, d[1] * nudge], st);
  // 5 s: with the physically small passive joint friction (DEFAULT_PASSIVE_FRICTION) a limp body keeps
  // settling for longer; one run (seed 2, 120°) lands on its side at 1.9 s and rolls prone at 3.1 s, a real
  // posture change that a 4 s run counted as flicker in its last second.
  return finishFall(w, c, `limp seed=${seed} nudge=${(nudgeAngle / DEG).toFixed(0)}°`, heading, null, base, 5);
}

function finishFall(w: World, c: Character, label: string, heading: number, d: [number, number] | null, base: Sample, seconds: number): FallResult {
  const samples: Sample[] = [];
  runFor(w, c, Math.round(seconds / DT), samples);
  const comY0 = base.comY;
  const cpOutIdx = samples.findIndex((s) => s.margin < 0);
  const dropIdx = samples.findIndex((s) => s.comY < 0.9 * comY0);
  let cpOutAlongPush = false, fallDirErrDeg = NaN, actualVsPushDeg = NaN, fallDirVsActualDeg = NaN;
  const actualDir: [number, number] = [NaN, NaN];
  if (dropIdx >= 0) {
    const s = samples[dropIdx]!;
    const dx = s.comX - base.comX, dz = s.comZ - base.comZ, l = Math.hypot(dx, dz);
    actualDir[0] = dx / l;
    actualDir[1] = dz / l;
  }
  if (cpOutIdx >= 0) {
    const k = Math.min(samples.length - 1, cpOutIdx + 3);
    const f = samples[k]!.fall;
    if (dropIdx >= 0) fallDirVsActualDeg = angleBetweenXZ(f[0], f[1], actualDir[0], actualDir[1]);
    if (d) {
      // Direction the capture point moved since before the push (it started inside the polygon).
      const s = samples[cpOutIdx]!;
      cpOutAlongPush = (s.cp[0] - base.cp[0]) * d[0] + (s.cp[1] - base.cp[1]) * d[1] > 0;
      fallDirErrDeg = angleBetweenXZ(f[0], f[1], d[0], d[1]);
      if (dropIdx >= 0) actualVsPushDeg = angleBetweenXZ(actualDir[0], actualDir[1], d[0], d[1]);
    }
  }
  const leadTime = cpOutIdx >= 0 && dropIdx >= 0 ? (dropIdx - cpOutIdx) * DT : NaN;
  const last = samples[samples.length - 1]!;
  const lastSecond = samples.slice(-Math.round(1 / DT)).map((s) => s.posture);
  const lt = lyingTruth(c, c.sensors.states);
  const lyingSet = new Set<Posture>(['prone', 'supine', 'side_l', 'side_r']);
  const firstLying = samples.findIndex((s) => lyingSet.has(s.posture));
  const lyingFlicker = firstLying >= 0 ? postureChanges(samples.slice(firstLying).map((s) => s.posture)) : 0;
  const seq: string[] = [];
  for (let i = Math.max(0, firstLying); i < samples.length; i++) {
    if (i === Math.max(0, firstLying) || samples[i]!.posture !== samples[i - 1]!.posture) seq.push(`${samples[i]!.posture}@${(samples[i]!.t - base.t).toFixed(2)}`);
  }
  const r: FallResult = {
    label,
    heading,
    pushDir: d,
    samples,
    cpOutIdx,
    cpOutAlongPush,
    fallDirErrDeg,
    actualDir,
    actualVsPushDeg,
    fallDirVsActualDeg,
    lyingSequence: seq.join(' '),
    leadTime,
    fell: last.comY < 0.5 * comY0,
    finalPosture: last.posture,
    truth: lt.truth,
    truthUp: lt.up,
    flickerLastSecond: postureChanges(lastSecond),
    lyingFlicker,
  };
  w.dispose();
  return r;
}

// ---- (f) crouch ----------------------------------------------------------------------------------
export interface PoseResult {
  label: string;
  samples: Sample[];
  pelvisHeight: number;
  finalPosture: Posture;
}
/** Hold the library crouch pose while standing (no balancer; may tip after a while: measured at 1.0 s). */
export async function crouchStanding(seconds = 1.0, tone = 2): Promise<PoseResult> {
  const w = await makeWorld();
  const c = w.spawnCharacter({ position: [0, 0, 0], heading: 0 });
  c.behaviours.start(holdPose, { pose: 'crouch', tone });
  const samples: Sample[] = [];
  runFor(w, c, Math.round(seconds / DT), samples);
  const ph = partState(c, c.rig.pelvis)[1]!;
  const r = { label: 'crouch standing', samples, pelvisHeight: ph, finalPosture: samples[samples.length - 1]!.posture };
  w.dispose();
  return r;
}
/**
 * Deep crouch while pinned low: the pelvis pinned at `pelvisHeight`, the legs holding a
 * deep squat (hips/knees/ankles) so the feet land flat under the body.
 */
export async function crouchPinned(pelvisHeight = 0.62, seconds = 1.0): Promise<PoseResult> {
  const w = await makeWorld();
  const tmp = w.spawnCharacter({ position: [0, 0, 0] });
  const restPelvis = tmp.rig.partRestPosition[tmp.rig.pelvis * 3 + 1]!;
  w.removeCharacter(tmp);
  const c = w.spawnCharacter({ position: [0, pelvisHeight - restPelvis, 0] });
  c.setPinned(c.rig.pelvis, true);
  const def = createHoldPose({ id: 'sensorsDeepSquat', pose: (rig) => definePose(rig, { hip: { swing1: -70 }, knee: 110, ankle: { swing1: -35 } }, { limits: 'clamp' }) });
  c.behaviours.start(def, { tone: 2 });
  const samples: Sample[] = [];
  runFor(w, c, Math.round(seconds / DT), samples);
  const r = { label: `crouch pinned pelvis ${pelvisHeight} m`, samples, pelvisHeight, finalPosture: samples[samples.length - 1]!.posture };
  w.dispose();
  return r;
}

// ---- (g) one foot lifted --------------------------------------------------------------------------
export interface OneFootResult {
  samples: Sample[];
  supportCountEnd: number;
  footLEnd: boolean;
  footREnd: boolean;
  polygonInsideRightSole: boolean;
}
/** Pelvis pinned at standing height, left hip/knee flexed (foot lifted ~0.2 m): support = right sole only. */
export async function oneFootLifted(seconds = 1): Promise<OneFootResult> {
  const w = await makeWorld();
  const c = w.spawnCharacter({ position: [0, 0, 0], heading: 0 });
  c.setPinned(c.rig.pelvis, true);
  const def = createHoldPose({ id: 'sensorsLiftLeft', pose: { hip_l: { swing1: -45 }, knee_l: 90 } });
  c.behaviours.start(def, { tone: 2 });
  const samples: Sample[] = [];
  runFor(w, c, Math.round(seconds / DT), samples);
  const f = c.sensors;
  const fr = f.footR.position;
  let inside = f.supportCount === 4;
  for (let i = 0; i < f.supportCount; i++) {
    if (Math.hypot(f.supportPolygon[i * 2]! - fr[0]!, f.supportPolygon[i * 2 + 1]! - fr[2]!) > 0.2) inside = false;
  }
  const r = { samples, supportCountEnd: f.supportCount, footLEnd: f.footL.contact, footREnd: f.footR.contact, polygonInsideRightSole: inside };
  w.dispose();
  return r;
}

// ---- (h) two characters --------------------------------------------------------------------------
export interface PairResult {
  alone: StandingResult;
  /** Max |difference| of sensor values between the paired character and the same character alone. */
  maxComHeightDiff: number;
  maxMarginDiff: number;
  maxHeadingDiffDeg: number;
  groundHeightA: number;
  contactsBetween: number;
  postureA: Posture;
  postureB: Posture;
}
/** Two characters 0.6 m apart (side by side, facing the same way): A's sensors vs A alone. */
export async function twoCharacters(gap = 0.6, seconds = 1.5): Promise<PairResult> {
  const alone = await standing(0, seconds, 0);
  const w = await makeWorld();
  const a = w.spawnCharacter({ position: [0.3, 0, -0.2], heading: 0 });
  const b = w.spawnCharacter({ position: [0.3 + gap, 0, -0.2], heading: 0 });
  let dH = 0, dM = 0, dHd = 0, between = 0;
  const n = Math.round(seconds / DT);
  for (let i = 0; i < n; i++) {
    w.step();
    const s = sample(a, stateTime(w));
    const r = alone.samples[i]!;
    dH = Math.max(dH, Math.abs(s.comHeight - r.comHeight));
    dM = Math.max(dM, Math.abs(s.margin - r.margin));
    dHd = Math.max(dHd, Math.abs(wrap(s.heading - r.heading)) / DEG);
    const ct = w.backend.contacts;
    for (let k = 0; k < ct.count; k++) {
      const pa = w.partOf(ct.bodyA[k]!), pb = w.partOf(ct.bodyB[k]!);
      if (pa && pb && pa.character !== pb.character) between++;
    }
  }
  const r = { alone, maxComHeightDiff: dH, maxMarginDiff: dM, maxHeadingDiffDeg: dHd, groundHeightA: a.sensors.footL.groundHeight, contactsBetween: between, postureA: a.sensors.posture, postureB: b.sensors.posture };
  w.dispose();
  return r;
}

/**
 * B lies on the ground (flat, face up) and A is pinned 1.3 m above B's chest: A's ground
 * probes pass over B and must ignore it (ground = 0), and no contact exists between them.
 */
export async function pinnedAboveLyingCharacter(seconds = 0.5): Promise<{ comHeightA: number; comYA: number; footGroundA: [number, number]; supportA: number; contactsBetween: number; postureB: Posture }> {
  const w = await makeWorld();
  const b = w.spawnCharacter({ position: [0, 0, 0], heading: 0 });
  const a = Math.PI / 4; // -90° about X -> face up, head toward -Z
  const pelvisY = b.rig.partRestPosition[b.rig.pelvis * 3 + 1]!;
  placeRotated(w, b, [0, 0, 0], 0, [-Math.sin(a), 0, 0, Math.cos(a)], [0, pelvisY, 0]);
  shiftCharacter(w, b, 0.002 - lowestPoint(w, b));
  startLimp(b);
  const tmp = w.spawnCharacter({ position: [5, 0, 0] });
  const lift = 1.3 - tmp.rig.partRestPosition[tmp.rig.pelvis * 3 + 1]!;
  w.removeCharacter(tmp);
  const top = w.spawnCharacter({ position: [0, lift, -0.4], heading: 0 });
  top.setPinned(top.rig.pelvis, true);
  let between = 0;
  for (let i = 0; i < Math.round(seconds / DT); i++) {
    w.step();
    const ct = w.backend.contacts;
    for (let k = 0; k < ct.count; k++) {
      const pa = w.partOf(ct.bodyA[k]!), pb = w.partOf(ct.bodyB[k]!);
      if (pa && pb && pa.character !== pb.character) between++;
    }
  }
  const s = sample(top, stateTime(w));
  const r = { comHeightA: s.comHeight, comYA: s.comY, footGroundA: [top.sensors.footL.groundHeight, top.sensors.footR.groundHeight] as [number, number], supportA: s.supportCount, contactsBetween: between, postureB: b.sensors.posture };
  w.dispose();
  return r;
}
