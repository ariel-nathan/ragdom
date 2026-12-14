/**
 * The phase 2 judge: measures what happened in a recording, without any knowledge of how the
 * balance controller works. Inputs are poses, sensor tracks and behaviour events only.
 *
 * `analyseRun(rec)` returns a `RunAnalysis` (plain data, JSON-safe); scenario `evaluate`
 * functions turn it into `Check`s with the numbers from `targets.ts`.
 *
 * Time conventions: sample i is the state after the (i+1)-th step; times are `i * dt`.
 * Sensor-based tracks (contacts, margins, speeds) are the sensor frame of the same step,
 * which the world computes before it integrates: they lag the poses by one frame (1/60 s).
 *
 * Meta keys the scenarios write (`Recording.meta`): `tFirst` / `tLast` (first / last
 * disturbance time, s; 0 when there is none), plus descriptive keys (`p2kind`, `dir`, `J`, `part`...).
 */
import { POSE_STRIDE } from '../../../core/types.js';
import { createHumanoid } from '../../../rig/variants.js';
import { HUMANOID } from '../../../rig/humanoid.js';
import { bodyIndex, barePartName, durationOf } from '../../metrics.js';
import type { Recording } from '../../types.js';
import { CLEAN_FALL, EVENT_MATCH, KNOCK_WINDOW, LOAD, MOTION, RECOVERY_COM_SPEED, RECOVERY_HOLD, RETARGET, SANITY, SOLE_CONTACT_TOL, SPAWN_SETTLE, SPAWN_SETTLED_COM_SPEED, STEP_CLASS } from './targets.js';

// ---- small helpers ------------------------------------------------------------------

const rad2deg = 180 / Math.PI;

// ---- sensor / pose pairing -----------------------------------------------------------
//
// Recorded sensor values lag the recorded poses (sample i of a recording has the pose AFTER step i):
//  - standard tracks (comSpeed, stabilityMargin, uprightness, maxPartSpeed, posture ...) are read after step i from the sensor frame computed at the
//    START of step i, i.e. from the state after step i - 1 = pose i - 1: lag 1;
//  - probe tracks (footTouch/Load/Clear/Contact, facing ...) are recorded by `phase2Probe` AFTER step i (`onAfterStep`, runner.ts): the same
//    frame, lag 1. Recordings made before that change called the probe in `onStep` BEFORE step i, from the frame of step i - 1: lag 2, declared
//    in their meta as `sensorLagExtra: 2` (the 2 was a recording-order effect of the harness, not a sensor property).
// The scenario writes the lags into the recording's meta (`sensorLagStd` / `sensorLagExtra`); recordings without them (hand-made fixtures,
// old files) are taken as already aligned. EVERY sensor track the judge combines with poses goes through `sensorTrack` / `sensorPosture`,
// which return the value that BELONGS to pose k at index k.

/** Frames the standard / probe sensor tracks lag the poses by in a recording (0 when unknown). */
export function sensorLag(rec: Recording): { readonly std: number; readonly extra: number } {
  const std = rec.meta?.sensorLagStd;
  const extra = rec.meta?.sensorLagExtra;
  return { std: typeof std === 'number' ? std : 0, extra: typeof extra === 'number' ? extra : 0 };
}

/** `out[k] = src[min(k + lag, n - 1)]`: the sample that belongs to pose k. */
export function alignSensor(src: ArrayLike<number>, lag: number): Float32Array {
  const n = src.length;
  const out = new Float32Array(n);
  for (let k = 0; k < n; k++) out[k] = src[Math.min(n - 1, k + lag)]!;
  return out;
}

const alignedCache = new WeakMap<Recording, Map<string, Float32Array>>();
function cachedAligned(rec: Recording, key: string, make: () => Float32Array): Float32Array {
  let m = alignedCache.get(rec);
  if (!m) alignedCache.set(rec, (m = new Map()));
  let v = m.get(key);
  if (!v) m.set(key, (v = make()));
  return v;
}

/** A sensor track of the recording (standard or probe), aligned to the poses. */
export function sensorTrack(rec: Recording, name: string): Float32Array | undefined {
  const std = (rec.tracks as unknown as Record<string, unknown>)[name];
  if (std instanceof Float32Array) return cachedAligned(rec, name, () => alignSensor(std, sensorLag(rec).std));
  const ex = rec.tracks.extra[name];
  return ex ? cachedAligned(rec, name, () => alignSensor(ex, sensorLag(rec).extra)) : undefined;
}

/** The posture that belongs to pose k. */
export function sensorPosture(rec: Recording, k: number): string {
  return rec.posture[Math.min(rec.steps - 1, k + sensorLag(rec).std)] as string;
}

function track(rec: Recording, name: string): Float32Array | undefined {
  return sensorTrack(rec, name);
}

function need(rec: Recording, name: string): Float32Array {
  const t = track(rec, name);
  if (!t) throw new Error(`phase2 judge: recording lacks the "${name}" track (run the scenario with phase2Probe)`);
  return t;
}

function metaNum(rec: Recording, key: string, fallback: number): number {
  const v = rec.meta?.[key];
  return typeof v === 'number' ? v : fallback;
}

export function percentile(values: readonly number[], p: number): number {
  if (values.length === 0) return Number.NaN;
  const s = [...values].sort((a, b) => a - b);
  const idx = Math.min(s.length - 1, Math.max(0, Math.ceil((p / 100) * s.length) - 1));
  return s[idx]!;
}

// ---- geometry: segment distance for the leg-leg proxy ------------------------------------

type V3 = readonly [number, number, number];

/** Closest distance between segments p1-q1 and p2-q2. */
export function segmentDistance(p1: V3, q1: V3, p2: V3, q2: V3): number {
  const d1: V3 = [q1[0] - p1[0], q1[1] - p1[1], q1[2] - p1[2]];
  const d2: V3 = [q2[0] - p2[0], q2[1] - p2[1], q2[2] - p2[2]];
  const r: V3 = [p1[0] - p2[0], p1[1] - p2[1], p1[2] - p2[2]];
  const dot = (a: V3, b: V3): number => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
  const a = dot(d1, d1);
  const e = dot(d2, d2);
  const f = dot(d2, r);
  const clamp = (x: number): number => Math.min(1, Math.max(0, x));
  let s: number;
  let t: number;
  if (a <= 1e-12 && e <= 1e-12) {
    s = 0;
    t = 0;
  } else if (a <= 1e-12) {
    s = 0;
    t = clamp(f / e);
  } else {
    const c = dot(d1, r);
    if (e <= 1e-12) {
      t = 0;
      s = clamp(-c / a);
    } else {
      const b = dot(d1, d2);
      const denom = a * e - b * b;
      s = denom > 1e-12 ? clamp((b * f - c * e) / denom) : 0;
      t = (b * s + f) / e;
      if (t < 0) {
        t = 0;
        s = clamp(-c / a);
      } else if (t > 1) {
        t = 1;
        s = clamp((b - c) / a);
      }
    }
  }
  const c1: V3 = [p1[0] + d1[0] * s, p1[1] + d1[1] * s, p1[2] + d1[2] * s];
  const c2: V3 = [p2[0] + d2[0] * t, p2[1] + d2[1] * t, p2[2] + d2[2] * t];
  return Math.hypot(c1[0] - c2[0], c1[1] - c2[1], c1[2] - c2[2]);
}

interface Capsule {
  readonly index: number;
  readonly half: V3; // half segment vector in local space
  readonly radius: number;
}

/** Capsule proxy of a body: capsules exactly, boxes as a rounded segment along their longest axis, spheres as points. */
function capsuleOf(rec: Recording, index: number): Capsule | undefined {
  const sh = rec.bodies[index]?.shape;
  if (!sh) return undefined;
  if (sh.kind === 'capsule') return { index, half: [0, sh.halfHeight, 0], radius: sh.radius };
  if (sh.kind === 'sphere') return { index, half: [0, 0, 0], radius: sh.radius };
  if (sh.kind === 'box') {
    const h = sh.halfExtents;
    const axis = h[0] >= h[1] && h[0] >= h[2] ? 0 : h[1] >= h[2] ? 1 : 2;
    const others = [0, 1, 2].filter((k) => k !== axis).map((k) => h[k]!);
    const r = Math.max(...others);
    const half: [number, number, number] = [0, 0, 0];
    half[axis] = Math.max(0, h[axis]! - r);
    return { index, half, radius: r };
  }
  return undefined;
}

function rotate(q: readonly [number, number, number, number], v: V3): V3 {
  const [x, y, z, w] = q;
  const tx = 2 * (y * v[2] - z * v[1]);
  const ty = 2 * (z * v[0] - x * v[2]);
  const tz = 2 * (x * v[1] - y * v[0]);
  return [v[0] + w * tx + (y * tz - z * ty), v[1] + w * ty + (z * tx - x * tz), v[2] + w * tz + (x * ty - y * tx)];
}

function endpoints(rec: Recording, c: Capsule, i: number): readonly [V3, V3] {
  const o = (i * rec.bodies.length + c.index) * POSE_STRIDE;
  const p = rec.poses;
  const q: [number, number, number, number] = [p[o + 3]!, p[o + 4]!, p[o + 5]!, p[o + 6]!];
  const h = rotate(q, c.half);
  const c0: V3 = [p[o]!, p[o + 1]!, p[o + 2]!];
  return [[c0[0] - h[0], c0[1] - h[1], c0[2] - h[2]], [c0[0] + h[0], c0[1] + h[1], c0[2] + h[2]]];
}

// ---- analysis ----------------------------------------------------------------------

export interface StepRecordLike {
  readonly foot: 'l' | 'r';
  /** Step index of lift-off and touchdown (touchdown -1 when the foot never came down). */
  readonly liftStep: number;
  readonly downStep: number;
  /** Swing duration (s), step length (m, horizontal, lift-off to touchdown position). */
  readonly swing: number;
  readonly length: number;
  /** 'step': counted (air time and clearance reach STEP_CLASS); 'shuffle': the foot moved > 3 cm without that. */
  readonly kind: 'step' | 'shuffle';
  /** Longest contiguous time (s) without any real foot contact, and the peak sole clearance (m) of the span. */
  readonly airTime: number;
  readonly peakClearance: number;
  /** Horizontal distance (m) from before the span to after it. */
  readonly displacement: number;
  /** Meets the recovery-step quality target (air time and clearance, STEP_CLASS.target). */
  readonly meetsQuality: boolean;
}

export type Outcome = 'recovered' | 'fell-clean' | 'fell-unclean' | 'unsettled';

export interface RunAnalysis {
  readonly scenario: string;
  readonly seed: number;
  readonly dt: number;
  readonly duration: number;
  readonly tFirst: number;
  readonly tLast: number;
  /** Standing pelvis height above the lower foot (m). */
  readonly standingPelvis: number;
  readonly outcome: Outcome;
  /** Human-readable one-liner, e.g. "fell, 0 steps, no balanceLost". */
  readonly summary: string;
  readonly recovered: boolean;
  /** Time (s) at which the first qualifying stable window starts, or NaN. */
  readonly recoveredAt: number;
  /** recoveredAt - tLast (s), NaN when not recovered. */
  readonly recoveryTime: number;
  /** Time (s) the pelvis first dropped below the fall fraction, or NaN. */
  readonly fellAt: number;
  readonly balanceLostAt: number;
  /** `balanceLost` was emitted but the pelvis did not fall below the fall fraction within CLEAN_FALL.fallAfterLost of it (or the run recovered). */
  readonly balanceLostWithoutFall: boolean;
  readonly balanceLostReason: string;
  readonly balanceRecoveredEvents: number;
  /** Steps from `step` events (after tFirst) and from foot contacts (independent). */
  readonly stepsEvents: number;
  /** Steps counted from the raw foot contact (air time >= 0.1 s and peak clearance >= 2 cm). */
  readonly stepsContacts: number;
  /** ... of which meet the quality target (air time >= 0.25 s and clearance >= 4 cm). */
  readonly stepsQuality: number;
  /** Foot relocations > 3 cm that do not count as steps. */
  readonly shuffles: number;
  readonly steps: readonly StepRecordLike[];
  readonly phantomSteps: number;
  /** `footDown` events with no touchdown of that foot within +-0.1 s (information). */
  readonly footDownUnmatched: number;
  /** Step / footDown events and foot lift-offs at or after the pelvis started to fall: reported here, not counted anywhere else. */
  /** Foot activity before the first settled double support (the spawn landing / settling): not counted, reported here. */
  readonly spawnSettling: { readonly settledAt: number; readonly steps: number; readonly shuffles: number };
  readonly duringFall: { readonly stepEvents: number; readonly footDownEvents: number; readonly liftOffs: number; readonly knockedOff: number; knockedEvents: number };
  /** Steps attempted that the controller chose (without knocked-off lifts and the events that adopted them): information, the clean-fall rule still uses the larger count. */
  readonly attemptedVoluntary: number;
  /** Mean per-step wall time (ms) of the whole run: information (a check only in `--perf` mode). */
  readonly stepMsMean: number;
  readonly unreportedSteps: number;
  readonly landingErrors: readonly number[];
  /**
   * `stepRetarget` events (see RETARGET in targets.ts). `events` counts every one outside a fall; the rest split them by outcome.
   * `revision` is, per paired step with at least one valid retarget, the distance (m) between the first announced and the final target.
   */
  readonly retargets: { readonly events: number; readonly valid: number; readonly tooLate: number; readonly second: number; readonly noOpenStep: number; readonly revision: readonly number[] };
  readonly stance: { readonly width: number; readonly foreAft: number; readonly crossed: boolean; readonly valid: boolean };
  readonly motion: {
    readonly supportSlideP95: number;
    /** The same loaded-stance slide measured at the foot body ORIGIN (the old definition), for comparison. */
    readonly supportSlideOriginP95: number;
    /** p95 over steps of the distance a lightly loaded foot dragged along the ground (NaN without load tracks). */
    readonly dragP95: number;
    /** The same drag measured at the foot body ORIGIN (the first definition), for comparison. */
    readonly dragOriginP95: number;
    readonly stanceCount: number;
    readonly stepLengthMin: number;
    readonly stepLengthMax: number;
    readonly swingMin: number;
    readonly swingMax: number;
    /** Smallest air time (s) and peak clearance (m) among counted steps. */
    readonly airTimeMin: number;
    readonly clearanceMin: number;
    readonly legGapMin: number;
    /** Deepest plan-view sole overlap (m) before balanceLost (the check) / from it on (information) and the frame of the first; NaN without soles. */
    readonly feetOverlap: number;
    readonly feetOverlapFall: number;
    readonly feetOverlapFrame: number;
    readonly pelvisVertAccPeak: number;
    readonly trunkTiltPeakDeg: number;
    readonly timeToStill: number;
  };
  /** Assist budget: NET external wrench when the diagnostics provide it (`assistNet`), else the sums of magnitudes. */
  readonly assist: { readonly forcePeakFraction: number; readonly forceMeanFraction: number; readonly torquePeak: number; readonly torqueMean: number };
  readonly assistNet: boolean;
  /** Sums of assist magnitudes (include internal joint-torque pairs): information, not judged. */
  readonly assistInternal: { readonly forcePeakFraction: number; readonly forceMeanFraction: number; readonly torquePeak: number; readonly torqueMean: number };
  readonly behavioursMsMean: number;
  readonly bodyWeightN: number;
  /** Largest part speed (m/s) and the speed bound applied for this run's impulse. */
  readonly maxPartSpeed: number;
}

/** Position (x, y, z) of body `index` at sample `i`. */
function pos(rec: Recording, index: number, i: number): V3 {
  const o = (i * rec.bodies.length + index) * POSE_STRIDE;
  return [rec.poses[o]!, rec.poses[o + 1]!, rec.poses[o + 2]!];
}

type V2 = [number, number];
function polyArea(p: V2[]): number {
  let a = 0;
  for (let i = 0; i < p.length; i++) {
    const q = p[(i + 1) % p.length]!;
    a += p[i]![0] * q[1] - q[0] * p[i]![1];
  }
  return a / 2;
}
/** Penetration depth (m) of two convex quadrilaterals in plan view: the smallest edge-normal interval overlap (SAT); 0 when separated. */
function planDepth(a: V2[], b: V2[]): number {
  let depth = Number.POSITIVE_INFINITY;
  for (const poly of [a, b]) {
    for (let i = 0; i < 4; i++) {
      const p = poly[i]!;
      const q = poly[(i + 1) % 4]!;
      let nx = q[1] - p[1];
      let nz = p[0] - q[0];
      const l = Math.hypot(nx, nz);
      if (!(l > 0)) continue;
      nx /= l;
      nz /= l;
      const pa = a.map((v) => v[0] * nx + v[1] * nz);
      const pb = b.map((v) => v[0] * nx + v[1] * nz);
      const ov = Math.min(Math.max(...pa), Math.max(...pb)) - Math.max(Math.min(...pa), Math.min(...pb));
      if (ov <= 0) return 0;
      depth = Math.min(depth, ov);
    }
  }
  return Number.isFinite(depth) ? depth : 0;
}
/** Sole rectangle (plan view, ring order) of a foot body from soleCorners' (-,-) (-,+) (+,-) (+,+) corners. */
function soleRing(c: number[]): V2[] {
  return [[c[0]!, c[2]!], [c[3]!, c[5]!], [c[9]!, c[11]!], [c[6]!, c[8]!]];
}
void polyArea;

/**
 * Feet overlap: the deepest plan-view overlap (m) of the two sole rectangles, over frames from `from`, counted only while one sole is above the
 * other (`MOTION.feetOverlapHeight`) or both feet carry load (`foot.load` >= LOAD.light each; every frame when the load tracks are missing).
 * `before` is the maximum before `lostStep` (the whole run when balance is never lost, lostStep < 0), `after` the maximum from it on
 * (information: a falling body tangles its feet). NaN without soles. Sensor tracks are aligned to the pose of the frame.
 */
export function feetOverlap(rec: Recording, from: number, lostStep: number): { readonly before: number; readonly after: number; readonly frame: number } {
  let fi: number;
  let fr: number;
  try {
    fi = bodyIndex(rec, 'foot_l');
    fr = bodyIndex(rec, 'foot_r');
  } catch {
    return { before: Number.NaN, after: Number.NaN, frame: -1 };
  }
  const loadL = track(rec, 'footLoadL');
  const loadR = track(rec, 'footLoadR');
  let before = 0;
  let after = 0;
  let frame = -1;
  let seen = false;
  for (let i = Math.max(0, from); i < rec.steps; i++) {
    const cl = soleCorners(rec, fi, i);
    const cr = soleCorners(rec, fr, i);
    if (!cl || !cr) continue;
    seen = true;
    const above = Math.abs((cl[1]! + cl[4]! + cl[7]! + cl[10]!) / 4 - (cr[1]! + cr[4]! + cr[7]! + cr[10]!) / 4) > MOTION.feetOverlapHeight;
    const loaded = !loadL || !loadR || (loadL[i]! >= LOAD.light && loadR[i]! >= LOAD.light);
    if (!above && !loaded) continue;
    const d = planDepth(soleRing(cl), soleRing(cr));
    if (lostStep >= 0 && i >= lostStep) after = Math.max(after, d);
    else if (d > before) {
      before = d;
      frame = i;
    }
  }
  return seen ? { before, after, frame } : { before: Number.NaN, after: Number.NaN, frame: -1 };
}

/** The four sole corners of body `fi` at sample `i` as [x0,y0,z0, ...] in world space, or null when the body is not a box. */
export function soleCorners(rec: Recording, fi: number, i: number): number[] | null {
  const sh = rec.bodies[fi]?.shape;
  if (!sh || sh.kind !== 'box') return null;
  const o = (i * rec.bodies.length + fi) * POSE_STRIDE;
  const [px, py, pz, qx, qy, qz, qw] = [rec.poses[o]!, rec.poses[o + 1]!, rec.poses[o + 2]!, rec.poses[o + 3]!, rec.poses[o + 4]!, rec.poses[o + 5]!, rec.poses[o + 6]!];
  const [hx, hy, hz] = sh.halfExtents;
  const out: number[] = [];
  for (const sx of [-1, 1]) {
    for (const sz of [-1, 1]) {
      const vx = sx * hx;
      const vy = -hy;
      const vz = sz * hz;
      // v' = v + 2 w (q x v) + 2 q x (q x v)
      const tx = 2 * (qy * vz - qz * vy);
      const ty = 2 * (qz * vx - qx * vz);
      const tz = 2 * (qx * vy - qy * vx);
      out.push(px + vx + qw * tx + (qy * tz - qz * ty), py + vy + qw * ty + (qz * tx - qx * tz), pz + vz + qw * tz + (qx * ty - qy * tx));
    }
  }
  return out;
}

/**
 * Horizontal travel (m) of a foot's supporting contact at sample `i` relative to sample `i0` (`c0` = corners at i0): the sole corners within
 * SOLE_CONTACT_TOL of the lowest corner are the supporting ones, and the result is the smallest travel among them (a planted edge
 * means the foot is not sliding even when the foot rolls onto it and the body origin moves). Falls back to the origin travel.
 */
function soleTravel(rec: Recording, fi: number, i: number, c0: number[] | null, p0: V3): number {
  const c = c0 ? soleCorners(rec, fi, i) : null;
  if (!c0 || !c) {
    const p = pos(rec, fi, i);
    return Math.hypot(p[0] - p0[0], p[2] - p0[2]);
  }
  let ymin = Infinity;
  for (let k = 0; k < 4; k++) ymin = Math.min(ymin, c[k * 3 + 1]!);
  let best = Infinity;
  for (let k = 0; k < 4; k++) if (c[k * 3 + 1]! <= ymin + SOLE_CONTACT_TOL) best = Math.min(best, Math.hypot(c[k * 3]! - c0[k * 3]!, c[k * 3 + 2]! - c0[k * 3 + 2]!));
  return best;
}

/**
 * Parent of each humanoid part (the rig's joint tree; the _l/_r suffix is kept): today's humanoid (the same 19 entries as
 * the former literal table), or the spine4 variant's for a recording that has its extra trunk bodies.
 */
const PART_PARENT_2: Readonly<Record<string, string | null>> = Object.fromEntries(HUMANOID.parts.map((p) => [p.name, p.parent]));
const PART_PARENT_4: Readonly<Record<string, string | null>> = Object.fromEntries(createHumanoid({ spineSegments: 4 }).parts.map((p) => [p.name, p.parent]));
/** True when character 0 of the recording has the spine4 variant's extra trunk body. */
function isSpine4(rec: Recording): boolean {
  return rec.bodies.some((b) => b.role === 'character' && b.character === 0 && barePartName(b.name) === 'spine_lumbar');
}

/** Index of character 0's body with that bare part name, or -1. */
function findPart(rec: Recording, part: string): number {
  return part ? rec.bodies.findIndex((b) => b.role === 'character' && b.character === 0 && barePartName(b.name) === part) : -1;
}

/**
 * Speed bound (m/s) of every character-0 body for an impulse `J` on `part`, indexed like `rec.bodies` (others: NaN), in the push window:
 *  - the struck body: max(base, factor * J / m)  (unchanged);
 *  - every other body of the character: base + factor * J / m_path, where m_path is the summed mass of the bodies on the path through the joint tree
 *    from the struck body to it, both included (the hand and the upper arm of a struck forearm, the foot and the thigh of a struck shin, ...). The
 *    impulse can give at most about J / m_path to that whole chain, a lighter body at the end of it can whip faster than the struck one, and
 *    "base" stays on top because the body may legitimately be moving already. A body on another limb or across the trunk has a heavy path
 *    (>= 20 kg), so its extra is a few m/s: a fast hand after a hit on the other arm, the pelvis or the head is not excused.
 */
export function impulseBounds(rec: Recording, part: string, J: number, base: number): Map<number, number> {
  const out = new Map<number, number>();
  const struck = findPart(rec, part);
  rec.bodies.forEach((b, k) => {
    if (b.role === 'character' && b.character === 0) out.set(k, base);
  });
  if (!(J > 0) || struck < 0) return out;
  const byName = new Map<string, number>();
  rec.bodies.forEach((b, k) => {
    if (b.role === 'character' && b.character === 0) byName.set(barePartName(b.name), k);
  });
  out.set(struck, speedBound(rec, part, J, base));
  const PART_PARENT = isSpine4(rec) ? PART_PARENT_4 : PART_PARENT_2;
  const up = (name: string): string[] => {
    const l: string[] = [];
    for (let c: string | null | undefined = name; c; c = PART_PARENT[c]) l.push(c);
    return l;
  };
  const fromStruck = up(part);
  for (const [name, k] of byName) {
    if (k === struck) continue;
    // path through the joint tree: name up to the lowest common ancestor, and the struck part up to it
    const mine = up(name);
    const lca = mine.find((c) => fromStruck.includes(c));
    if (!lca) continue;
    const path = [...mine.slice(0, mine.indexOf(lca) + 1), ...fromStruck.slice(0, fromStruck.indexOf(lca))];
    // a path through a part the recording does not have cannot be weighed: no excuse
    if (path.some((p) => !byName.has(p))) continue;
    // (the struck part weighs as today's body: on a spine4 recording a struck spine_upper includes its lower half)
    const mass = path.reduce((m, p) => m + (p === part ? partMass(rec, p) : rec.bodies[byName.get(p)!]!.mass), 0);
    if (mass > 0) out.set(k, base + (SANITY.speedFactor * J) / mass);
  }
  return out;
}

/** One push as recorded in `meta.pushes` (JSON): start and end time (s; end > start for a sustained push), struck part, total impulse (N·s). */
export interface RecordedPush { readonly t0: number; readonly t1: number; readonly part: string; readonly J: number }

/**
 * Every push of the run. New recordings carry `meta.pushes` (a JSON string, one entry per push); older ones only the strongest push in
 * `J` / `part` with `tFirst` / `tLast`, which is read as one push spanning that time (the previous behaviour).
 */
export function recordedPushes(rec: Recording): RecordedPush[] {
  const raw = rec.meta?.pushes;
  if (typeof raw === 'string') {
    try {
      const list = JSON.parse(raw) as { t: number; end?: number; part: string; J: number }[];
      return list.map((p) => ({ t0: p.t, t1: p.end ?? p.t, part: p.part, J: p.J }));
    } catch {
      /* fall through to the single-push reading */
    }
  }
  const part = typeof rec.meta?.part === 'string' ? rec.meta.part : '';
  return [{ t0: metaNum(rec, 'tFirst', 0), t1: metaNum(rec, 'tLast', 0), part, J: metaNum(rec, 'J', 0) }];
}

/**
 * Peak part speed of character 0, relative to the limit `base`: the recorded `maxPartSpeed` track, except that each push excuses ITS OWN struck
 * body and chain (`impulseBounds` for that push's part and J): the struck body from the push to its end + SANITY.impulseWindow, the bodies jointed
 * to it for SANITY.whipWindow after its start and after its end. Inside those windows the per-body pose speeds are judged against the bounds
 * (scaled by base / bound); everywhere else the raw maximum. A push whose struck body is too heavy to be flung (spine, pelvis, thigh ...) excuses
 * nothing. Returns a speed (m/s) directly comparable with `base`.
 */
export function peakPartSpeed(rec: Recording, base: number): number {
  const n = rec.steps;
  const dt = rec.dt;
  // NOT aligned: an impulse applied before step i is already in the velocities the sensors read at the start of step i, so the spike sits at the
  // impulse's own index (the push windows below are in those indices), unlike position-derived quantities.
  const track = rec.tracks.maxPartSpeed;
  const whipFrames = Math.round(SANITY.whipWindow / dt);
  const pushes = recordedPushes(rec)
    .map((p) => {
      const bounds = impulseBounds(rec, p.part, p.J, base);
      const struck = findPart(rec, p.part);
      return { bounds, struck, w0: Math.max(1, Math.round(p.t0 / dt)), w1: Math.min(n - 1, Math.round((p.t1 + SANITY.impulseWindow) / dt)), e0: Math.max(1, Math.round(p.t0 / dt)), e1: Math.max(1, Math.round(p.t1 / dt)) };
    })
    .filter((p) => (p.bounds.get(p.struck) ?? base) > base);
  if (pushes.length === 0 || rec.poses.length === 0) return maxOf(track);
  let peak = Number.NEGATIVE_INFINITY;
  for (let i = 0; i < n; i++) if (!pushes.some((p) => i >= p.w0 && i <= p.w1) && track[i]! > peak) peak = track[i]!;
  for (let i = 1; i < n; i++) {
    const active = pushes.filter((p) => i >= p.w0 && i <= p.w1);
    if (active.length === 0) continue;
    if (track[i]! <= base) {
      peak = Math.max(peak, track[i]!);
      continue;
    }
    for (let k = 0; k < rec.bodies.length; k++) {
      const bd = rec.bodies[k]!;
      if (bd.role !== 'character' || bd.character !== 0) continue;
      let bound = base;
      for (const p of active) {
        const whip = (i >= p.e0 && i <= p.e0 + whipFrames) || (i >= p.e1 && i <= p.e1 + whipFrames);
        if (k === p.struck || whip) bound = Math.max(bound, p.bounds.get(k) ?? base);
      }
      const a = pos(rec, k, i);
      const b = pos(rec, k, i - 1);
      peak = Math.max(peak, (Math.hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2]) / dt * base) / bound);
    }
  }
  return peak;
}

/** Lowest body origin of any non-static body above the local surface `heightAt(x, z)` (m; negative = below it). NaN without poses. */
export function lowestAboveSurface(rec: Recording, heightAt: (x: number, z: number) => number): number {
  if (rec.poses.length === 0) return Number.NaN;
  let m = Infinity;
  for (let k = 0; k < rec.bodies.length; k++) {
    if (rec.bodies[k]!.role === 'static') continue;
    for (let i = 0; i < rec.steps; i++) {
      const p = pos(rec, k, i);
      m = Math.min(m, p[1] - heightAt(p[0], p[2]));
    }
  }
  return m;
}

/** Total character-0 weight (N) from recorded masses. */
export function bodyWeight(rec: Recording): number {
  let m = 0;
  for (const b of rec.bodies) if (b.role === 'character' && b.character === 0) m += b.mass;
  return m * 9.81;
}

/**
 * Mass (kg) of a character-0 part by (bare) name, NaN if unknown. On a spine4-variant recording today's trunk bodies
 * weigh as before: 'spine_lower' / 'spine_upper' add their split-off lower half (spine_lumbar / spine_thoracic).
 */
export function partMass(rec: Recording, part: string): number {
  const extra = part === 'spine_lower' ? 'spine_lumbar' : part === 'spine_upper' ? 'spine_thoracic' : '';
  let m = Number.NaN, e = 0;
  for (const b of rec.bodies) {
    if (b.role !== 'character' || b.character !== 0) continue;
    const n = barePartName(b.name);
    if (n === part && Number.isNaN(m)) m = b.mass;
    else if (extra !== '' && n === extra) e += b.mass;
  }
  return m + e;
}

/** Speed bound (m/s) for an impulse `J` on `part`: max(base, factor * J / mass) (a raw 60 N·s on a 0.46 kg hand legitimately gives 130 m/s). */
export function speedBound(rec: Recording, part: string | undefined, impulse: number, base: number = SANITY.maxPartSpeed): number {
  if (!part || !(impulse > 0)) return base;
  const m = partMass(rec, part);
  return Number.isFinite(m) && m > 0 ? Math.max(base, (SANITY.speedFactor * impulse) / m) : base;
}

/**
 * Independent step detection from the raw foot contact (`footTouch*`, falling back to the supporting flag for old
 * recordings), the sole clearance and the foot pose. See STEP_CLASS for the definitions. Returns counted steps and shuffles.
 */
export function detectContactSteps(rec: Recording, from: number, footIndex: { l: number; r: number }): StepRecordLike[] {
  const out: StepRecordLike[] = [];
  const n = rec.steps;
  const dt = rec.dt;
  const C = STEP_CLASS;
  for (const foot of ['l', 'r'] as const) {
    const L = foot === 'l';
    const touch = track(rec, L ? 'footTouchL' : 'footTouchR') ?? need(rec, L ? 'footContactL' : 'footContactR');
    const clear = track(rec, L ? 'footClearL' : 'footClearR');
    const fi = footIndex[foot];
    const air = new Uint8Array(n);
    const active = new Uint8Array(n);
    for (let i = Math.max(1, from); i < n; i++) {
      air[i] = touch[i]! < 0.5 ? 1 : 0;
      const p = pos(rec, fi, i);
      const q = pos(rec, fi, i - 1);
      active[i] = air[i] || Math.hypot(p[0] - q[0], p[2] - q[2]) / dt > C.moveSpeed ? 1 : 0;
    }
    let i = Math.max(1, from);
    while (i < n) {
      if (!active[i]) {
        i++;
        continue;
      }
      const s0 = i;
      let e = i;
      let k = i + 1;
      while (k < n) {
        if (active[k]) {
          e = k;
          k++;
        } else {
          let next = -1;
          for (let g = k; g <= Math.min(n - 1, k + C.mergeFrames - 1); g++) if (active[g]) { next = g; break; }
          if (next < 0) break;
          k = next;
        }
      }
      i = e + 1;
      // evaluate the span [s0, e]
      let run = 0;
      let longest = 0;
      let peak = 0;
      const y0 = pos(rec, fi, s0 - 1)[1];
      for (let j = s0; j <= e; j++) {
        run = air[j] ? run + 1 : 0;
        if (run > longest) longest = run;
        const c = clear ? clear[j]! : pos(rec, fi, j)[1] - y0;
        if (Number.isFinite(c) && c > peak) peak = c;
      }
      const down = e + 1 < n ? e + 1 : -1;
      const p0 = pos(rec, fi, s0 - 1);
      const p1 = pos(rec, fi, down >= 0 ? down : n - 1);
      const displacement = Math.hypot(p1[0] - p0[0], p1[2] - p0[2]);
      const airTime = longest * dt;
      const counted = airTime >= C.airTime - 1e-9 && peak >= C.clearance;
      if (!counted && displacement <= C.shuffleDistance) continue; // jitter
      out.push({
        foot,
        liftStep: s0,
        downStep: down,
        swing: down >= 0 ? (counted ? airTime : (e - s0 + 1) * dt) : Number.NaN,
        length: down >= 0 ? displacement : Number.NaN,
        kind: counted ? 'step' : 'shuffle',
        airTime,
        peakClearance: peak,
        displacement,
        meetsQuality: counted && airTime >= C.target.airTime - 1e-9 && peak >= C.target.clearance,
      });
    }
  }
  return out.sort((a, b) => a.liftStep - b.liftStep);
}

interface BalanceEvent {
  readonly step: number;
  readonly type: string;
  readonly data?: Readonly<Record<string, number | string | boolean>>;
}

function balanceEvents(rec: Recording): BalanceEvent[] {
  return rec.events.filter((e) => e.source.startsWith('char0:') && /balance/i.test(e.source)).map((e) => ({ step: e.step, type: e.type, data: e.data }));
}

/** Analyse a recording of a phase 2 scenario. Throws when the probe tracks are missing. */
export function analyseRun(rec: Recording, heightAt: (x: number, z: number) => number = () => 0): RunAnalysis {
  const n = rec.steps;
  const dt = rec.dt;
  const tFirst = metaNum(rec, 'tFirst', 0);
  const tLast = metaNum(rec, 'tLast', tFirst);
  const iFirst = Math.max(0, Math.round(tFirst / dt));
  const iLast = Math.max(0, Math.round(tLast / dt));
  const pelvisI = bodyIndex(rec, 'pelvis');
  const footI = { l: bodyIndex(rec, 'foot_l'), r: bodyIndex(rec, 'foot_r') };
  const contactL = need(rec, 'footContactL');
  const contactR = need(rec, 'footContactR');
  const facX = need(rec, 'facingX');
  const facZ = need(rec, 'facingZ');
  const comSpeed = sensorTrack(rec, 'comSpeed')!;
  const margin = sensorTrack(rec, 'stabilityMargin')!;
  const weight = bodyWeight(rec);

  // standing pelvis height above the lower foot, before the first disturbance
  const pelvisAbove = new Float32Array(n);
  for (let i = 0; i < n; i++) pelvisAbove[i] = pos(rec, pelvisI, i)[1] - Math.min(pos(rec, footI.l, i)[1], pos(rec, footI.r, i)[1]);
  const refEnd = tFirst > 0.5 ? iFirst : Math.min(n, Math.round(0.5 / dt));
  const refStart = Math.max(0, tFirst > 0.5 ? iFirst - Math.round(0.5 / dt) : 0);
  const refVals: number[] = [];
  for (let i = refStart; i < Math.max(refStart + 1, refEnd); i++) if (i < n) refVals.push(pelvisAbove[i]!);
  const standingPelvis = percentile(refVals, 50);

  // spawn settling: first settled double support (both feet touching, COM slow), at the latest SPAWN_SETTLE
  const touchLs = track(rec, 'footTouchL') ?? contactL;
  const touchRs = track(rec, 'footTouchR') ?? contactR;
  // a drop spawn (`dropSpawn` meta) lands hard: only the fall itself (until both feet touch) is spawn; the steps the landing causes are judged
  const drop = rec.meta?.dropSpawn === true;
  let settleStep = Math.min(n, Math.round(SPAWN_SETTLE / dt));
  for (let i = 0; i < settleStep; i++) {
    if (touchLs[i]! > 0.5 && touchRs[i]! > 0.5 && (drop || comSpeed[i]! < SPAWN_SETTLED_COM_SPEED)) {
      settleStep = i;
      break;
    }
  }
  const iFrom = Math.max(iFirst, settleStep);

  // stable window
  const hold = Math.max(1, Math.round(RECOVERY_HOLD / dt));
  const stable = (i: number): boolean => sensorPosture(rec, i) === 'upright' && margin[i]! > 0 && comSpeed[i]! < RECOVERY_COM_SPEED && contactL[i]! > 0.5 && contactR[i]! > 0.5;
  let recoveredStep = -1;
  let run = 0;
  for (let i = iLast; i < n; i++) {
    run = stable(i) ? run + 1 : 0;
    if (run >= hold) {
      recoveredStep = i - hold + 1;
      break;
    }
  }
  const recovered = recoveredStep >= 0;

  // fall
  let fellStep = -1;
  for (let i = iFirst; i < n; i++) {
    if (pelvisAbove[i]! < CLEAN_FALL.pelvisFraction * standingPelvis) {
      fellStep = i;
      break;
    }
  }

  // events
  const ev = balanceEvents(rec);
  // Once the pelvis is falling, feet leaving the ground and step events are the fall, not stepping: both sides use the same window.
  const fallStart = (() => {
    for (let i = iFirst; i < n; i++) if (pelvisAbove[i]! < CLEAN_FALL.pelvisFraction * standingPelvis) return i;
    return -1;
  })();
  const inFall = (s: number): boolean => fallStart >= 0 && s >= fallStart;
  const stepEventsAll = ev.filter((e) => e.type === 'step' && e.step >= iFrom);
  const downEventsAll = ev.filter((e) => e.type === 'footDown' && e.step >= iFrom);
  const stepEvents = stepEventsAll.filter((e) => !inFall(e.step));
  const downEvents = downEventsAll.filter((e) => !inFall(e.step));
  const lost = ev.find((e) => e.type === 'balanceLost');
  const balanceLostAt = lost ? lost.step * dt : Number.NaN;
  const balanceLostReason = lost?.data?.reason !== undefined ? String(lost.data.reason) : '';
  const balanceRecoveredEvents = ev.filter((e) => e.type === 'balanceRecovered').length;

  // independent steps from contacts
  const allContactSteps = detectContactSteps(rec, iFrom, footI);
  const early = iFrom > iFirst ? detectContactSteps(rec, iFirst, footI).filter((s) => s.liftStep < iFrom) : [];
  const spawnSettling = { settledAt: settleStep * dt, steps: early.filter((s) => s.kind === 'step').length, shuffles: early.filter((s) => s.kind === 'shuffle').length };

  // A lift-off (and its swing and landing) that begins at or after `balanceLost` is the fall, not a step: nothing sends the foot anywhere.
  // Only when the fall is real (pelvis below the fall fraction within FALL_AFTER_LOST of the event, outcome not recovered); otherwise
  // nothing is excluded here and "balanceLost without a fall" fails. Step EVENTS after balanceLost stay counted (phantom).
  const lostStep = lost ? lost.step : -1;
  const lostFall = lostStep >= 0 && !recovered && fellStep >= 0 && fellStep <= lostStep + Math.round(CLEAN_FALL.fallAfterLost / dt);
  const balanceLostWithoutFall = lostStep >= 0 && !lostFall && !(fellStep >= 0 && fellStep <= lostStep);
  const contactFallStart = fallStart >= 0 ? (lostFall ? Math.min(fallStart, lostStep) : fallStart) : lostFall ? lostStep : -1;
  // the clean-fall rule ("at least one step attempted") keeps counting lift-offs up to the pelvis fall, as before: only the step CHECKS use the earlier window
  const attemptedContact = fallStart >= 0 ? allContactSteps.filter((s) => s.liftStep < fallStart) : allContactSteps;
  // Knocked off by the push: in a truthful fall, a lift-off that begins within KNOCK_WINDOW after an impulse (less than the controller's own
  // reaction time, so it cannot have been planned) with no step announced BEFORE it began. A step event that arrives after the foot already
  // left is the controller adopting the throw, not sending the foot: it is not judged for landing nor counted as phantom either.
  const pushTimes = [tFirst, tLast];
  const announcedBefore = (s: StepRecordLike): boolean =>
    ev.some((e) => e.type === 'step' && (e.data?.foot === 'r' ? 'r' : 'l') === s.foot && e.step <= s.liftStep && e.step >= s.liftStep - Math.round(EVENT_MATCH.liftBefore / dt));
  const isKnocked = (s: StepRecordLike): boolean =>
    lostFall && !announcedBefore(s) && pushTimes.some((t) => s.liftStep * dt >= t - dt / 2 && s.liftStep * dt <= t + KNOCK_WINDOW);
  const contactStepsAll = contactFallStart >= 0 ? allContactSteps.filter((s) => s.liftStep < contactFallStart) : allContactSteps;
  const knockedSteps = contactStepsAll.filter(isKnocked);
  const contactSteps = contactStepsAll.filter((s) => !isKnocked(s));
  let knockedEvents = 0;
  const duringFall = { stepEvents: stepEventsAll.length - stepEvents.length, footDownEvents: downEventsAll.length - downEvents.length, liftOffs: allContactSteps.length - contactStepsAll.length, knockedOff: knockedSteps.length, knockedEvents: 0 };

  // phantom / unreported steps and landing errors
  let phantom = 0;
  const landing: number[] = [];
  const matched = new Set<StepRecordLike>();
  const matchedPairs: { e: BalanceEvent; hit: StepRecordLike }[] = [];
  for (const e of stepEvents) {
    const foot = e.data?.foot === 'r' ? 'r' : 'l';
    const before = Math.round(EVENT_MATCH.liftBefore / dt);
    const after = Math.round(EVENT_MATCH.liftAfter / dt);
    const hit = contactSteps.find((s) => s.foot === foot && !matched.has(s) && s.liftStep >= e.step - before && s.liftStep <= e.step + after);
    if (!hit) {
      if (knockedSteps.some((s) => s.foot === foot && s.liftStep >= e.step - before && s.liftStep <= e.step + after)) knockedEvents++;
      else phantom++;
      continue;
    }
    matched.add(hit);
    matchedPairs.push({ e, hit });
  }
  // stepRetarget: a revised target for a step already announced. The open step of a retarget is the PAIRED step of that foot that is in the air
  // at the event's step (lift <= step < touchdown; a touchdown never seen counts as still in the air). Only the first retarget emitted for
  // an open step is evaluated (a later one is "second", whether or not the first was valid); it is valid when it comes at least RETARGET.minLead
  // before the touchdown. Events are compared in their own indices (not shifted, see sensorTrack).
  const retargetEvents = ev.filter((e) => e.type === 'stepRetarget' && e.step >= iFrom && !inFall(e.step));
  const retarget = { events: retargetEvents.length, valid: 0, tooLate: 0, second: 0, noOpenStep: 0 };
  const finalTarget = new Map<StepRecordLike, { x: number; z: number }>();
  const firstTarget = new Map<StepRecordLike, { x: number; z: number }>();
  const retargetSeen = new Set<StepRecordLike>();
  const targetOf = (d: BalanceEvent['data']): { x: number; z: number } | null => {
    const x = d?.x ?? d?.targetX;
    const z = d?.z ?? d?.targetZ;
    return typeof x === 'number' && typeof z === 'number' && Number.isFinite(x) && Number.isFinite(z) ? { x, z } : null;
  };
  for (const { e, hit } of matchedPairs) {
    const t = targetOf(e.data);
    if (t) { finalTarget.set(hit, t); firstTarget.set(hit, t); }
  }
  const leadFrames = RETARGET.minLead / dt - 1e-6;
  for (const r of retargetEvents) {
    const foot = r.data?.foot === 'r' ? 'r' : 'l';
    const open = matchedPairs.find((p) => p.hit.foot === foot && p.hit.liftStep <= r.step && (p.hit.downStep < 0 || r.step < p.hit.downStep));
    if (!open) { retarget.noOpenStep++; continue; }
    if (retargetSeen.has(open.hit)) { retarget.second++; continue; }
    retargetSeen.add(open.hit);
    if (open.hit.downStep >= 0 && open.hit.downStep - r.step < leadFrames) { retarget.tooLate++; continue; }
    const t = targetOf(r.data);
    if (!t) { retarget.noOpenStep++; continue; }
    finalTarget.set(open.hit, t);
    retarget.valid++;
  }
  const revision: number[] = [];
  for (const { e, hit } of matchedPairs) {
    const foot = hit.foot;
    const t = finalTarget.get(hit);
    const t0 = firstTarget.get(hit);
    if (t && t0 && (t.x !== t0.x || t.z !== t0.z)) revision.push(Math.hypot(t.x - t0.x, t.z - t0.z));
    if (hit.downStep >= 0 && t) {
      const p = pos(rec, footI[foot], hit.downStep);
      // The foot body origin is the centre of the foot box, i.e. the sole centre horizontally when the foot is flat.
      landing.push(Math.hypot(p[0] - t.x, p[2] - t.z));
    }
    void e;
  }
  const dwin = Math.round(EVENT_MATCH.downWindow / dt);
  const footDownUnmatched = downEvents.filter((e) => {
    const foot = e.data?.foot === 'r' ? 'r' : 'l';
    return ![...contactSteps, ...knockedSteps].some((s) => s.foot === foot && s.downStep >= 0 && Math.abs(s.downStep - e.step) <= dwin);
  }).length;
  const realSteps = contactSteps.filter((s) => s.kind === 'step');
  const shuffleSteps = contactSteps.filter((s) => s.kind === 'shuffle');
  const unreported = realSteps.filter((s) => !matched.has(s)).length;

  // stance over the recovery window (or the last 0.5 s when not recovered)
  const w0 = recovered ? recoveredStep : Math.max(0, n - hold);
  const w1 = recovered ? recoveredStep + hold : n;
  let sw = 0;
  let sf = 0;
  let cnt = 0;
  for (let i = w0; i < w1; i++) {
    const fl = pos(rec, footI.l, i);
    const fr = pos(rec, footI.r, i);
    let fx = facX[i]!;
    let fz = facZ[i]!;
    const m = Math.hypot(fx, fz);
    if (m < 1e-6) {
      fx = 0;
      fz = 1;
    } else {
      fx /= m;
      fz /= m;
    }
    const dx = fl[0] - fr[0];
    const dz = fl[2] - fr[2];
    sw += dx * fz - dz * fx; // lateral: left axis = (fz, -fx)
    sf += Math.abs(dx * fx + dz * fz);
    cnt++;
  }
  const lateral = cnt > 0 ? sw / cnt : Number.NaN;
  const stance = { width: Math.abs(lateral), foreAft: cnt > 0 ? sf / cnt : Number.NaN, crossed: lateral < 0.02, valid: cnt > 0 };

  // outcome
  const stepsEv = stepEvents.length;
  const stepsReal = realSteps.length;
  const attempted = Math.max(stepsEv, attemptedContact.length);
  // information: steps the controller chose, i.e. without the knocked-off lifts and the events that adopted them
  const attemptedVoluntary = Math.max(stepsEv - knockedEvents, attemptedContact.filter((s) => !isKnocked(s)).length);
  duringFall.knockedEvents = knockedEvents;
  let outcome: Outcome;
  let summary: string;
  const stepsText = `${stepsEv} step${stepsEv === 1 ? '' : 's'}`;
  if (recovered) {
    outcome = 'recovered';
    summary = `recovered in ${(recoveredStep * dt - tLast).toFixed(2)} s, ${stepsText}${stepsReal !== stepsEv || shuffleSteps.length > 0 ? ` (${stepsReal} counted by foot contacts${shuffleSteps.length ? `, ${shuffleSteps.length} shuffle${shuffleSteps.length === 1 ? '' : 's'}` : ''})` : ''}`;
  } else if (fellStep >= 0) {
    const lostBefore = Number.isFinite(balanceLostAt) && Math.round(balanceLostAt / dt) <= fellStep;
    const sanityOk =
      maxOf(rec.tracks.maxJointSeparation) <= CLEAN_FALL.maxJointSeparation && maxOf(rec.tracks.maxLimitViolationDeg) <= CLEAN_FALL.maxLimitViolationDeg && peakPartSpeed(rec, CLEAN_FALL.maxPartSpeed) <= CLEAN_FALL.maxPartSpeed;
    const clean = attempted >= CLEAN_FALL.minStepsAttempted && lostBefore && sanityOk;
    outcome = clean ? 'fell-clean' : 'fell-unclean';
    const why: string[] = [];
    if (attempted < CLEAN_FALL.minStepsAttempted) why.push(`${attempted} steps attempted`);
    if (!Number.isFinite(balanceLostAt)) why.push('no balanceLost');
    else if (!lostBefore) why.push('balanceLost after the fall began');
    if (!sanityOk) why.push('sanity limits exceeded');
    summary = clean ? `fell cleanly, ${stepsText}, balanceLost at ${balanceLostAt.toFixed(2)} s` : `fell, ${stepsText}${why.length ? ', ' + why.join(', ') : ''}`;
  } else {
    outcome = 'unsettled';
    const last = n - 1;
    summary = `not recovered by the end (posture ${sensorPosture(rec, last)}, COM speed ${comSpeed[last]!.toFixed(2)} m/s, margin ${margin[last]!.toFixed(3)} m), ${stepsText}`;
  }

  // motion quality (over stepping runs; values are NaN when nothing stepped)
  const slides: number[] = [];
  const slidesOrigin: number[] = [];
  const drags: number[] = [];
  const dragsOrigin: number[] = [];
  let stanceCount = 0;
  for (const foot of ['l', 'r'] as const) {
    const L = foot === 'l';
    const touchT = track(rec, L ? 'footTouchL' : 'footTouchR') ?? (L ? contactL : contactR);
    const loadT = track(rec, L ? 'footLoadL' : 'footLoadR');
    const clearT = track(rec, L ? 'footClearL' : 'footClearR');
    // loaded = carrying load AND touching; without load tracks (old recordings) fall back to the supporting flag.
    // (touch / load / contact are already aligned to the poses, see sensorTrack)
    const contact: ArrayLike<number> = loadT ? Float32Array.from({ length: n }, (_v, k) => (touchT[k]! > 0.5 && loadT[k]! >= LOAD.loaded ? 1 : 0)) : L ? contactL : contactR;
    // lowest corner height above the local ground (analytic terrain) at pose k; 0 for a body that is not a box
    const above = (k: number): number => {
      const c = soleCorners(rec, footI[foot], k);
      if (!c) return 0;
      let m = Infinity;
      for (let q = 0; q < 4; q++) m = Math.min(m, c[q * 3 + 1]! - heightAt(c[q * 3]!, c[q * 3 + 2]!));
      return m;
    };
    if (loadT) {
      for (const sp of contactSteps) {
        if (sp.foot !== foot) continue;
        const e = sp.downStep >= 0 ? sp.downStep : n - 1;
        let d = 0;
        let dOrigin = 0;
        for (let k = Math.max(1, sp.liftStep); k <= e; k++) {
          if (!(touchT[k]! > 0.5 && loadT[k]! < LOAD.light)) continue;
          const a = pos(rec, footI[foot], k);
          const b = pos(rec, footI[foot], k - 1);
          const h = Math.hypot(a[0] - b[0], a[2] - b[2]);
          if (h / dt > LOAD.dragSpeed) dOrigin += h;
          // The contact point exists only while the sole is on the ground: `touching` also holds for a swinging foot up to several cm
          // above it, so the lowest corner must be within SOLE_CONTACT_TOL of the ground (the clearance sensor). The contact point is then the
          // best-planted of the corners near the lowest one (a toe-off roll about a fixed toe is 0).
          if (clearT && !(clearT[k]! <= SOLE_CONTACT_TOL)) continue;
          const hc = soleTravel(rec, footI[foot], k, soleCorners(rec, footI[foot], k - 1), b);
          if (hc / dt > LOAD.dragSpeed) d += hc;
        }
        drags.push(d);
        dragsOrigin.push(dOrigin);
      }
    }
    let i = Math.max(1, iFrom);
    while (i < n) {
      if (contact[i]! > 0.5 && contact[i - 1]! < 0.5) {
        let j = i;
        while (j < n && contact[j]! > 0.5) j++;
        const start = i + Math.round(MOTION.slideSettle / dt);
        if (start < j) {
          const p0 = pos(rec, footI[foot], start);
          const c0 = soleCorners(rec, footI[foot], start);
          const planted = above(start); // the foot's own height above the ground while planted (contact penetration varies with load)
          let worst = 0;
          let worstOrigin = 0;
          for (let k = start; k < j; k++) {
            const p = pos(rec, footI[foot], k);
            worstOrigin = Math.max(worstOrigin, Math.hypot(p[0] - p0[0], p[2] - p0[2]));
            // sliding is sole motion while in ground contact: a frame whose sole is already more than SOLE_CONTACT_TOL above where it stood
            // (over the local ground) has left it, however the load reads
            if (above(k) - planted > SOLE_CONTACT_TOL) continue;
            worst = Math.max(worst, soleTravel(rec, footI[foot], k, c0, p0));
          }
          slides.push(worst);
          slidesOrigin.push(worstOrigin);
          stanceCount++;
        }
        i = j;
      } else i++;
    }
  }
  const complete = realSteps.filter((s) => s.downStep >= 0);
  const lens = complete.map((s) => s.length);
  const swings = complete.map((s) => s.swing);
  const airs = realSteps.map((s) => s.airTime);
  const clears = realSteps.map((s) => s.peakClearance);

  // leg clearance proxy
  const legParts = ['shin_l', 'shin_r', 'foot_l', 'foot_r'];
  const caps = legParts
    .map((p) => {
      try {
        return capsuleOf(rec, bodyIndex(rec, p));
      } catch {
        return undefined; // rigs without shins (test fixtures): no leg proxy
      }
    })
    .filter((c): c is Capsule => c !== undefined);
  let legGap = Number.POSITIVE_INFINITY;
  const pairs: [Capsule, Capsule][] = [];
  const find = (name: string): Capsule | undefined => caps.find((c) => barePartName(rec.bodies[c.index]!.name) === name);
  for (const [a, b] of [['shin_l', 'shin_r'], ['shin_l', 'foot_r'], ['foot_l', 'shin_r'], ['foot_l', 'foot_r']] as const) {
    const ca = find(a);
    const cb = find(b);
    if (ca && cb) pairs.push([ca, cb]);
  }
  const gapEnd = fellStep >= 0 ? fellStep : n; // once it is falling, legs tangling is not a stepping fault
  for (let i = iFirst; i < gapEnd; i++) {
    for (const [a, b] of pairs) {
      const [pa, qa] = endpoints(rec, a, i);
      const [pb, qb] = endpoints(rec, b, i);
      legGap = Math.min(legGap, segmentDistance(pa, qa, pb, qb) - a.radius - b.radius);
    }
  }
  if (!Number.isFinite(legGap)) legGap = Number.NaN;
  const feetOv = feetOverlap(rec, iFrom, lost ? lost.step : -1);

  // pelvis vertical acceleration (central difference), trunk tilt
  let accPeak = 0;
  for (let i = Math.max(1, iFirst); i < n - 1; i++) {
    const a = (pos(rec, pelvisI, i + 1)[1] - 2 * pos(rec, pelvisI, i)[1] + pos(rec, pelvisI, i - 1)[1]) / (dt * dt);
    if (Math.abs(a) > accPeak) accPeak = Math.abs(a);
  }
  const upright = sensorTrack(rec, 'uprightness')!;
  let tiltPeak = 0;
  for (let i = iFirst; i < (fellStep >= 0 ? fellStep : n); i++) tiltPeak = Math.max(tiltPeak, Math.acos(Math.min(1, Math.max(-1, upright[i]!))) * rad2deg);

  // time to still
  let stillStep = -1;
  const maxPart = sensorTrack(rec, 'maxPartSpeed')!;
  for (let i = n - 1; i >= iLast; i--) {
    if (!(comSpeed[i]! < RECOVERY_COM_SPEED && maxPart[i]! < 0.15)) break;
    stillStep = i;
  }
  const timeToStill = stillStep >= 0 ? stillStep * dt - tLast : Number.NaN;

  // assist: sums of magnitudes (include internal joint-torque pairs) and, when available, the net external wrench
  const af = rec.tracks.assistForce;
  const at = track(rec, 'assistTorque');
  const nf = track(rec, 'assistNetForce');
  const nt = track(rec, 'assistNetTorque');
  const hasNet = !!nf && Array.from(nf).some((v) => Number.isFinite(v));
  const agg = (f: Float32Array | undefined): { peak: number; mean: number } => {
    if (!f) return { peak: 0, mean: 0 };
    let peak = 0;
    let sum = 0;
    let cnt = 0;
    for (let i = 0; i < n; i++) {
      const v = f[i]!;
      if (!Number.isFinite(v)) continue;
      if (v > peak) peak = v;
      sum += v;
      cnt++;
    }
    return { peak, mean: cnt ? sum / cnt : Number.NaN };
  };
  const sumF = agg(af);
  const sumT = agg(at);
  const netF = hasNet ? agg(nf) : sumF;
  const netT = hasNet ? agg(nt) : sumT;
  const mean = (a: readonly number[]): number => (a.length === 0 ? Number.NaN : a.reduce((x, y) => x + y, 0) / a.length);
  const bms = need(rec, 'behavioursMs');
  const bmsMean = mean(Array.from(bms).filter((v) => Number.isFinite(v)));

  return {
    scenario: rec.scenario,
    seed: rec.seed,
    dt,
    duration: durationOf(rec),
    tFirst,
    tLast,
    standingPelvis,
    outcome,
    summary,
    recovered,
    recoveredAt: recovered ? recoveredStep * dt : Number.NaN,
    recoveryTime: recovered ? recoveredStep * dt - tLast : Number.NaN,
    fellAt: fellStep >= 0 ? fellStep * dt : Number.NaN,
    balanceLostAt,
    balanceLostWithoutFall,
    attemptedVoluntary,
    balanceLostReason,
    balanceRecoveredEvents,
    stepsEvents: stepsEv,
    stepsContacts: stepsReal,
    stepsQuality: realSteps.filter((s) => s.meetsQuality).length,
    shuffles: shuffleSteps.length,
    steps: contactSteps,
    phantomSteps: phantom,
    footDownUnmatched,
    spawnSettling,
    duringFall,
    stepMsMean: meanArr(rec.tracks.stepMs),
    unreportedSteps: unreported,
    landingErrors: landing,
    retargets: { ...retarget, revision },
    stance,
    motion: {
      supportSlideP95: percentile(slides, 95),
      supportSlideOriginP95: percentile(slidesOrigin, 95),
      dragP95: percentile(drags, 95),
      dragOriginP95: percentile(dragsOrigin, 95),
      stanceCount,
      stepLengthMin: lens.length ? Math.min(...lens) : Number.NaN,
      stepLengthMax: lens.length ? Math.max(...lens) : Number.NaN,
      swingMin: swings.length ? Math.min(...swings) : Number.NaN,
      swingMax: swings.length ? Math.max(...swings) : Number.NaN,
      airTimeMin: airs.length ? Math.min(...airs) : Number.NaN,
      clearanceMin: clears.length ? Math.min(...clears) : Number.NaN,
      legGapMin: legGap,
      feetOverlap: feetOv.before,
      feetOverlapFall: feetOv.after,
      feetOverlapFrame: feetOv.frame,
      pelvisVertAccPeak: accPeak,
      trunkTiltPeakDeg: tiltPeak,
      timeToStill,
    },
    assist: { forcePeakFraction: netF.peak / weight, forceMeanFraction: netF.mean / weight, torquePeak: netT.peak, torqueMean: netT.mean },
    assistNet: hasNet,
    assistInternal: { forcePeakFraction: sumF.peak / weight, forceMeanFraction: sumF.mean / weight, torquePeak: sumT.peak, torqueMean: sumT.mean },
    behavioursMsMean: bmsMean,
    bodyWeightN: weight,
    maxPartSpeed: maxOf(rec.tracks.maxPartSpeed),
  };
}

function meanArr(a: Float32Array): number {
  if (a.length === 0) return Number.NaN;
  let s = 0;
  for (let i = 0; i < a.length; i++) s += a[i]!;
  return s / a.length;
}

function maxOf(a: Float32Array): number {
  let m = Number.NEGATIVE_INFINITY;
  for (let i = 0; i < a.length; i++) if (a[i]! > m) m = a[i]!;
  return a.length ? m : Number.NaN;
}

