/**
 * Pure metric functions over a `Recording`.
 *
 * Conventions
 *  - Sample `i` has time `i * dt`; a window `{t0, t1}` selects samples with
 *    `t0 <= i*dt < t1` (either bound optional).
 *  - A `track` is a name (standard track or scenario extra) or any array-like of numbers.
 *  - NaN samples are ignored by statistics (`maxOf`, `meanOf`, ...) and never count
 *    as "above/below"; they count as OUT of band for `settleTime`.
 *  - Metrics that look for a moment in time return seconds, and `Infinity` when it never happens.
 *    Statistics over an empty selection return NaN.
 */
import { POSE_STRIDE } from '../core/types.js';
import type { Posture } from '../sensors/types.js';
import { FALLEN_POSTURES, STANDING_POSTURES } from './postures.js';
import type { RecordedEvent, Recording } from './types.js';

export type TrackRef = string | ArrayLike<number>;
export interface TimeWindow {
  readonly t0?: number;
  readonly t1?: number;
}
export type PoseComponent = 'x' | 'y' | 'z' | 'qx' | 'qy' | 'qz' | 'qw';
export interface BodyOptions {
  /** Disambiguate bodies sharing a name between characters. Default: first match. */
  readonly character?: number;
}
export interface DistanceOptions extends BodyOptions {
  /** Ignore the vertical axis. */
  readonly horizontal?: boolean;
}

const EPS = 1e-6;

// ---- basics ------------------------------------------------------------------

export function trackOf(rec: Recording, ref: TrackRef): ArrayLike<number> {
  if (typeof ref !== 'string') return ref;
  const std = (rec.tracks as unknown as Record<string, unknown>)[ref];
  if (std instanceof Float32Array) return std;
  const extra = rec.tracks.extra[ref];
  if (extra) return extra;
  const names = Object.keys(rec.tracks).filter((k) => (rec.tracks as unknown as Record<string, unknown>)[k] instanceof Float32Array);
  throw new Error(`Unknown track "${ref}". Available: ${[...names, ...Object.keys(rec.tracks.extra)].join(', ')}`);
}

export function trackNames(rec: Recording): string[] {
  const std = Object.keys(rec.tracks).filter((k) => (rec.tracks as unknown as Record<string, unknown>)[k] instanceof Float32Array);
  return [...std, ...Object.keys(rec.tracks.extra)];
}

/** Duration covered by the recording (seconds). */
export function durationOf(rec: Recording): number {
  return rec.steps * rec.dt;
}

/** Sample index range [i0, i1) of a window. */
export function windowRange(rec: Recording, win?: TimeWindow, length = rec.steps): readonly [number, number] {
  const n = Math.min(length, rec.steps);
  const t0 = win?.t0 ?? 0;
  const t1 = win?.t1 ?? Infinity;
  const i0 = Math.min(n, Math.max(0, Math.ceil(t0 / rec.dt - EPS)));
  const i1 = Math.min(n, Math.max(0, Math.ceil(t1 / rec.dt - EPS)));
  return [i0, Math.max(i0, i1)];
}

function stepAt(rec: Recording, time: number): number {
  return Math.min(Math.max(0, rec.steps - 1), Math.max(0, Math.floor(time / rec.dt + EPS)));
}

// ---- scalar track metrics -----------------------------------------------------------

/** Seconds the track is strictly above `threshold`. */
export function timeAbove(rec: Recording, track: TrackRef, threshold: number, win?: TimeWindow): number {
  const a = trackOf(rec, track);
  const [i0, i1] = windowRange(rec, win, a.length);
  let n = 0;
  for (let i = i0; i < i1; i++) if (a[i]! > threshold) n++;
  return n * rec.dt;
}

/** Seconds the track is strictly below `threshold`. */
export function timeBelow(rec: Recording, track: TrackRef, threshold: number, win?: TimeWindow): number {
  const a = trackOf(rec, track);
  const [i0, i1] = windowRange(rec, win, a.length);
  let n = 0;
  for (let i = i0; i < i1; i++) if (a[i]! < threshold) n++;
  return n * rec.dt;
}

/** Time of the first sample strictly above `threshold`; Infinity if none. */
export function firstTimeAbove(rec: Recording, track: TrackRef, threshold: number, win?: TimeWindow): number {
  const a = trackOf(rec, track);
  const [i0, i1] = windowRange(rec, win, a.length);
  for (let i = i0; i < i1; i++) if (a[i]! > threshold) return i * rec.dt;
  return Infinity;
}

/** Time of the first sample strictly below `threshold`; Infinity if none. */
export function firstTimeBelow(rec: Recording, track: TrackRef, threshold: number, win?: TimeWindow): number {
  const a = trackOf(rec, track);
  const [i0, i1] = windowRange(rec, win, a.length);
  for (let i = i0; i < i1; i++) if (a[i]! < threshold) return i * rec.dt;
  return Infinity;
}

export function maxOf(rec: Recording, track: TrackRef, win?: TimeWindow): number {
  const a = trackOf(rec, track);
  const [i0, i1] = windowRange(rec, win, a.length);
  let m = Number.NaN;
  for (let i = i0; i < i1; i++) {
    const v = a[i]!;
    if (v === v && !(v <= m)) m = v;
  }
  return m;
}

export function minOf(rec: Recording, track: TrackRef, win?: TimeWindow): number {
  const a = trackOf(rec, track);
  const [i0, i1] = windowRange(rec, win, a.length);
  let m = Number.NaN;
  for (let i = i0; i < i1; i++) {
    const v = a[i]!;
    if (v === v && !(v >= m)) m = v;
  }
  return m;
}

export function meanOf(rec: Recording, track: TrackRef, win?: TimeWindow): number {
  const a = trackOf(rec, track);
  const [i0, i1] = windowRange(rec, win, a.length);
  let sum = 0;
  let n = 0;
  for (let i = i0; i < i1; i++) {
    const v = a[i]!;
    if (v === v) {
      sum += v;
      n++;
    }
  }
  return n === 0 ? Number.NaN : sum / n;
}

export function rmsOf(rec: Recording, track: TrackRef, win?: TimeWindow): number {
  const a = trackOf(rec, track);
  const [i0, i1] = windowRange(rec, win, a.length);
  let sum = 0;
  let n = 0;
  for (let i = i0; i < i1; i++) {
    const v = a[i]!;
    if (v === v) {
      sum += v * v;
      n++;
    }
  }
  return n === 0 ? Number.NaN : Math.sqrt(sum / n);
}

/** Last sample of the track (NaN for an empty recording). */
export function finalValue(rec: Recording, track: TrackRef): number {
  const a = trackOf(rec, track);
  const n = Math.min(a.length, rec.steps);
  return n === 0 ? Number.NaN : a[n - 1]!;
}

/**
 * Time from which the track stays inside [lo, hi] until the end of the recording.
 * 0 if it is always inside; Infinity if the last sample is outside (never settles).
 */
export function settleTime(rec: Recording, track: TrackRef, lo: number, hi: number): number {
  const a = trackOf(rec, track);
  const n = Math.min(a.length, rec.steps);
  if (n === 0) return Infinity;
  let lastOut = -1;
  for (let i = n - 1; i >= 0; i--) {
    const v = a[i]!;
    if (!(v >= lo && v <= hi)) {
      lastOut = i;
      break;
    }
  }
  if (lastOut < 0) return 0;
  if (lastOut === n - 1) return Infinity;
  return (lastOut + 1) * rec.dt;
}

/** Number of non-finite samples in a track. */
export function countNonFinite(rec: Recording, track: TrackRef, win?: TimeWindow): number {
  const a = trackOf(rec, track);
  const [i0, i1] = windowRange(rec, win, a.length);
  let n = 0;
  for (let i = i0; i < i1; i++) if (!Number.isFinite(a[i]!)) n++;
  return n;
}

// ---- posture -------------------------------------------------------------------

/** Seconds spent `upright` or `crouched`. */
export function timeUpright(rec: Recording, win?: TimeWindow): number {
  const [i0, i1] = windowRange(rec, win, rec.posture.length);
  let n = 0;
  for (let i = i0; i < i1; i++) if (STANDING_POSTURES.includes(rec.posture[i]!)) n++;
  return n * rec.dt;
}

export interface FellOptions {
  /** Standing COM height (m) used by the height rule. Default: first finite comHeight sample. */
  readonly standingHeight?: number;
  /** COM height below this fraction of standing counts as fallen. Default 0.5. Pass 0 to disable. */
  readonly fraction?: number;
}

/**
 * Index of the first sample where character 0 is lying/seated (prone, supine, side, seated)
 * or its COM is below `fraction * standingHeight`; -1 if never.
 */
export function fellStep(rec: Recording, opts: FellOptions = {}): number {
  const fraction = opts.fraction ?? 0.5;
  const h = rec.tracks.comHeight;
  let standing = opts.standingHeight ?? Number.NaN;
  if (standing !== standing) {
    for (let i = 0; i < h.length; i++) {
      if (Number.isFinite(h[i]!)) {
        standing = h[i]!;
        break;
      }
    }
  }
  const limit = fraction > 0 && Number.isFinite(standing) ? fraction * standing : -Infinity;
  for (let i = 0; i < rec.steps; i++) {
    if (FALLEN_POSTURES.includes(rec.posture[i]!) || h[i]! < limit) return i;
  }
  return -1;
}

/** Time (s) of the first fall (see `fellStep`); Infinity if the character never fell. */
export function fellAt(rec: Recording, opts: FellOptions = {}): number {
  const i = fellStep(rec, opts);
  return i < 0 ? Infinity : i * rec.dt;
}

/** Posture of character 0 at `time` (clamped to the recording). 'other' for an empty recording. */
export function postureAt(rec: Recording, time: number): Posture {
  if (rec.steps === 0) return 'other';
  return rec.posture[stepAt(rec, time)] ?? 'other';
}

export interface PostureRun {
  readonly posture: Posture;
  readonly startStep: number;
  readonly steps: number;
  /** Seconds. */
  readonly start: number;
  readonly duration: number;
}

/** Run-length list of postures with start times and durations. */
export function postureSequence(rec: Recording): PostureRun[] {
  const out: PostureRun[] = [];
  let start = 0;
  for (let i = 1; i <= rec.posture.length; i++) {
    if (i === rec.posture.length || rec.posture[i] !== rec.posture[start]) {
      out.push({ posture: rec.posture[start]!, startStep: start, steps: i - start, start: start * rec.dt, duration: (i - start) * rec.dt });
      start = i;
    }
  }
  return out;
}

export function finalPosture(rec: Recording): Posture {
  return rec.posture[rec.posture.length - 1] ?? 'other';
}

// ---- bodies -------------------------------------------------------------------

/** Strip the `c<id>.` prefix the real world puts on character body names. */
export function barePartName(name: string): string {
  return name.replace(/^c\d+\./, '');
}

/**
 * Index (into `rec.bodies`) of a body. `name` may be an exact body name (statics, props,
 * or a fully prefixed character body name) or a bare part name such as 'foot_l', which
 * is resolved among CHARACTER bodies by part name regardless of the world's naming
 * prefix (default: lowest character id; or the given `character`). A number is a part index of that character.
 */
export function bodyIndex(rec: Recording, name: string | number, character?: number): number {
  const chars = rec.bodies.map((b, i) => [b, i] as const).filter(([b]) => b.role === 'character' && (character === undefined || b.character === character));
  if (typeof name === 'number') {
    const first = chars.length > 0 ? Math.min(...chars.map(([b]) => b.character)) : 0;
    const hit = chars.find(([b]) => b.part === name && (character !== undefined || b.character === first));
    if (!hit) throw new Error(`No character body with part index ${name}`);
    return hit[1];
  }
  const exact = rec.bodies.findIndex((b) => b.name === name && (character === undefined || b.character === character));
  if (exact >= 0) return exact;
  const matches = chars.filter(([b]) => barePartName(b.name) === name);
  if (matches.length > 0) {
    const first = Math.min(...matches.map(([b]) => b.character));
    const hit = matches.find(([b]) => character !== undefined || b.character === first);
    if (hit) return hit[1];
  }
  throw new Error(`No body named "${name}"${character === undefined ? '' : ` for character ${character}`}. Bodies: ${rec.bodies.map((b) => b.name).join(', ')}`);
}

const COMPONENT_OFFSET: Record<PoseComponent, number> = { x: 0, y: 1, z: 2, qx: 3, qy: 4, qz: 5, qw: 6 };

/** One component of one body's pose over time (a copy, one value per step). */
export function bodyTrack(rec: Recording, bodyName: string | number, component: PoseComponent, opts: BodyOptions = {}): Float32Array {
  const b = bodyIndex(rec, bodyName, opts.character);
  const stride = rec.bodies.length * POSE_STRIDE;
  const off = b * POSE_STRIDE + COMPONENT_OFFSET[component];
  const out = new Float32Array(rec.steps);
  for (let i = 0; i < rec.steps; i++) out[i] = rec.poses[i * stride + off]!;
  return out;
}

function dist(rec: Recording, o: number, i: number, j: number, horizontal: boolean): number {
  const stride = rec.bodies.length * POSE_STRIDE;
  const a = i * stride + o;
  const b = j * stride + o;
  const dx = rec.poses[b]! - rec.poses[a]!;
  const dy = horizontal ? 0 : rec.poses[b + 1]! - rec.poses[a + 1]!;
  const dz = rec.poses[b + 2]! - rec.poses[a + 2]!;
  return Math.sqrt(dx * dx + dy * dy + dz * dz);
}

/** Straight-line distance (m) between the body's position at `t0` and at `t1`. */
export function displacement(rec: Recording, bodyName: string | number, t0: number, t1: number, opts: DistanceOptions = {}): number {
  if (rec.steps === 0) return Number.NaN;
  const o = bodyIndex(rec, bodyName, opts.character) * POSE_STRIDE;
  return dist(rec, o, stepAt(rec, t0), stepAt(rec, t1), opts.horizontal ?? false);
}

/** Total distance travelled by the body over the window (sum of per-step displacements). */
export function pathLength(rec: Recording, bodyName: string | number, win?: TimeWindow, opts: DistanceOptions = {}): number {
  const o = bodyIndex(rec, bodyName, opts.character) * POSE_STRIDE;
  const [i0, i1] = windowRange(rec, win);
  let sum = 0;
  for (let i = i0 + 1; i < i1; i++) sum += dist(rec, o, i - 1, i, opts.horizontal ?? false);
  return sum;
}

/** Largest speed (m/s, finite difference) of the body's origin over the window. */
export function maxSpeedOfBody(rec: Recording, bodyName: string | number, win?: TimeWindow, opts: DistanceOptions = {}): number {
  const o = bodyIndex(rec, bodyName, opts.character) * POSE_STRIDE;
  const [i0, i1] = windowRange(rec, win);
  let m = 0;
  for (let i = Math.max(1, i0); i < i1; i++) m = Math.max(m, dist(rec, o, i - 1, i, opts.horizontal ?? false) / rec.dt);
  return i1 - Math.max(1, i0) <= 0 ? Number.NaN : m;
}

/** Number of non-finite floats in the pose data. */
export function countNonFinitePoses(rec: Recording): number {
  if (rec.poses.length === 0) {
    const t = rec.tracks.extra.nonFinitePoses;
    if (!t) return rec.steps === 0 ? 0 : Number.NaN;
    let s = 0;
    for (let i = 0; i < t.length; i++) s += t[i]!;
    return s;
  }
  let n = 0;
  const p = rec.poses;
  for (let i = 0; i < p.length; i++) if (!Number.isFinite(p[i]!)) n++;
  return n;
}

/** Lowest body-origin height over time among non-static bodies (Infinity when there are none). */
export function lowestBodyHeight(rec: Recording): number {
  if (rec.poses.length === 0 && rec.steps > 0) {
    const t = rec.tracks.extra.lowestBodyY;
    return t ? minOf(rec, t) : Number.NaN; // poses dropped (keepPoses=false): use the recorded track
  }
  const stride = rec.bodies.length * POSE_STRIDE;
  const idx: number[] = [];
  rec.bodies.forEach((b, k) => {
    if (b.role !== 'static') idx.push(k);
  });
  let m = Infinity;
  for (let i = 0; i < rec.steps; i++) {
    for (const k of idx) {
      const y = rec.poses[i * stride + k * POSE_STRIDE + 1]!;
      if (y < m) m = y;
    }
  }
  return m;
}

// ---- events -------------------------------------------------------------------

function matching(rec: Recording, type: string, source?: string): RecordedEvent[] {
  return rec.events.filter((e) => e.type === type && (source === undefined || e.source === source || e.source.endsWith(`:${source}`)));
}

/** Times (s) of every event of `type`. `source` may be the full source or just the behaviour name. */
export function eventTimes(rec: Recording, type: string, source?: string): number[] {
  return matching(rec, type, source).map((e) => e.step * rec.dt);
}

export function countEvents(rec: Recording, type: string, source?: string): number {
  return matching(rec, type, source).length;
}

export function firstEvent(rec: Recording, type: string, source?: string): RecordedEvent | undefined {
  return matching(rec, type, source)[0];
}
