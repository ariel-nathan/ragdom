/**
 * Faster-walking scenarios (tracked gait, docs/WALKING-NOTES.md): speed rungs above the physical walker, turns,
 * start / stop from standing, slopes, the walker <-> tracked-gait boundary in both directions, and pushes while
 * walking. Run by runWalk(), judged by judgeWalk(); scripts/walking-report.ts prints the tables. Separate from the
 * locomotion acceptance set (scenarios.ts / judge.ts), whose scenarios and judges are unchanged.
 *
 * Judged per run: survived (or, for a push, recovered or fell through the fall behaviour), speed error in the steady
 * windows, foot slip while planted (contact-point speed of a loaded foot), foot penetration below the terrain, head
 * height steadiness and trunk pitch / roll, assist used (fraction of body weight), the boundary jumps (pelvis height
 * and speed, over ±0.1 s around each switch) and determinism (same seed, same hash).
 */
import { createWorld } from '../../../world/index.js';
import { STATE_STRIDE } from '../../../core/types.js';
import type { Vec3 } from '../../../core/types.js';
import { flatTerrain, slopeGround, type Terrain } from '../terrain.js';
import { spawnOnTerrain } from '../terrainSpawn.js';
import { CharacterController, GAIT_AUTO, type LocomotionParams, type TrackParams } from '../../../behaviours/library/locomotion/index.js';
import type { LocoCommand, LocoPush } from './scenarios.js';

export interface WalkSpec {
  readonly name: string;
  readonly kind: 'rung' | 'turn' | 'startstop' | 'blend' | 'slope' | 'push';
  readonly duration: number;
  /** Nominal speed of the steady windows (m/s). */
  readonly speed: number;
  readonly command: (t: number, out: LocoCommand) => void;
  /** Windows [t0, t1) in which the command is steady and speed / slip / head / trunk are judged. */
  readonly steady: readonly (readonly [number, number])[];
  /** Ground slope (deg, + rises toward +Z); flat when absent. */
  readonly slope?: number;
  readonly pushes?: readonly LocoPush[];
  /** Standing still expected at the end. */
  readonly endStill?: boolean;
  /** The tracked gait enabled (default true); false = the physical walker alone (for comparison). */
  readonly tracked?: boolean;
}

const T0 = 1;

function straight(name: string, v: number, dur: number, settle: number, tracked = true): WalkSpec {
  return {
    name, kind: 'rung', duration: T0 + dur + 3, speed: v, endStill: true, tracked,
    command: (t, o) => { o.vx = 0; o.vz = t >= T0 && t < T0 + dur ? v : 0; o.gait = GAIT_AUTO; },
    steady: [[T0 + settle, T0 + dur]],
  };
}

function turnBy(name: string, v: number, deg: number): WalkSpec {
  const a = (deg * Math.PI) / 180;
  return {
    name, kind: 'turn', duration: T0 + 10 + 3, speed: v, endStill: true,
    command: (t, o) => { const on = t >= T0 && t < T0 + 10; const h = t >= T0 + 5 ? a : 0; o.vx = on ? v * Math.sin(h) : 0; o.vz = on ? v * Math.cos(h) : 0; o.gait = GAIT_AUTO; },
    steady: [[T0 + 3, T0 + 5], [T0 + 7.5, T0 + 10]],
  };
}

function slope(name: string, v: number, deg: number): WalkSpec {
  return { ...straight(name, v, 10, 4), kind: 'slope', slope: deg };
}

/** Push while walking at v: impulse (N·s) at the pelvis toward the direction (deg from +Z toward +X) at T0 + 5 s. */
function push(v: number, impulse: number, dirDeg: number): WalkSpec {
  const a = (dirDeg * Math.PI) / 180;
  const imp: Vec3 = [impulse * Math.sin(a), 0, impulse * Math.cos(a)];
  const dn = dirDeg === 0 ? 'fwd' : dirDeg === 180 ? 'back' : dirDeg === 90 ? 'left' : 'right';
  return {
    name: `walk-push-${v}-${dn}-${impulse}`, kind: 'push', duration: T0 + 12, speed: v,
    command: (t, o) => { o.vx = 0; o.vz = t >= T0 && t < T0 + 11 ? v : 0; o.gait = GAIT_AUTO; },
    pushes: [{ time: T0 + 5, part: 'pelvis', impulse: imp }],
    steady: [[T0 + 3, T0 + 5]],
  };
}

export const WALK_SCENARIOS: readonly WalkSpec[] = [
  // speed rungs: the walker below upSpeed, the tracked gait from the first footstep at or above it
  straight('walk-track-0.8', 0.8, 14, 5),
  straight('walk-track-1.0', 1.0, 14, 5),
  straight('walk-track-1.4', 1.4, 14, 5),
  straight('walk-track-2.0', 2.0, 14, 6),
  straight('walk-track-3.0', 3.0, 14, 7),
  // the physical walker alone at the same speeds (comparison)
  straight('walk-phys-0.8', 0.8, 14, 5, false),
  straight('walk-phys-1.0', 1.0, 14, 5, false),
  straight('walk-phys-1.4', 1.4, 14, 5, false),
  // turns
  turnBy('walk-turn-90-1.0', 1.0, 90),
  turnBy('walk-turn-90-1.4', 1.4, 90),
  // start / stop from standing (twice)
  {
    name: 'walk-startstop-1.2', kind: 'startstop', duration: T0 + 16, speed: 1.2, endStill: true,
    command: (t, o) => { const on = (t >= T0 && t < T0 + 5) || (t >= T0 + 9 && t < T0 + 13); o.vx = 0; o.vz = on ? 1.2 : 0; o.gait = GAIT_AUTO; },
    steady: [[T0 + 3.5, T0 + 5]],
  },
  // the boundary both ways: 0.5 -> 1.0 -> 0.5 m/s (slow ramps through 0.6 .. 0.8)
  {
    name: 'walk-blend-0.5-1.0', kind: 'blend', duration: T0 + 24, speed: 1.0, endStill: true,
    command: (t, o) => {
      const u = t - T0;
      const v = u < 0 ? 0 : u < 4 ? 0.5 : u < 8 ? 0.5 + 0.5 * (u - 4) / 4 : u < 12 ? 1.0 : u < 16 ? 1.0 - 0.5 * (u - 12) / 4 : u < 19 ? 0.5 : 0;
      o.vx = 0; o.vz = v; o.gait = GAIT_AUTO;
    },
    steady: [[T0 + 9, T0 + 12]],
  },
  // slopes (the slope rises toward +Z: up = positive)
  slope('walk-slope-up5-1.0', 1.0, 5),
  slope('walk-slope-down5-1.0', 1.0, -5),
  slope('walk-slope-up5-1.4', 1.4, 5),
  slope('walk-slope-down5-1.4', 1.4, -5),
  // pushes while walking: 3 impulses x 4 directions at 1.0 m/s (tracked)
  ...[30, 60, 100].flatMap((imp) => [0, 90, 180, 270].map((d) => push(1.0, imp, d))),
];

export interface WalkRun {
  readonly scenario: string;
  readonly seed: number;
  readonly n: number;
  /** Per step (COLS): see WALK_COL. */
  readonly data: Float64Array;
  readonly events: { t: number; type: string; info: string }[];
  readonly hash: string;
  readonly msPerStep: number;
}

/** Column indices of WalkRun.data. */
export const WALK_COL = {
  t: 0, cmdVx: 1, cmdVz: 2, comX: 3, comZ: 4, vx: 5, vz: 6, pelvisY: 7, headY: 8, pitch: 9, roll: 10,
  contactL: 11, contactR: 12, slipL: 13, slipR: 14, penL: 15, penR: 16, tracked: 17, fallen: 18, assist: 19,
  mode: 20, ground: 21, trackErr: 22,
} as const;
export const WALK_COLS = 23;
const MODES = ['idle', 'moving', 'stopping', 'turning', 'recovering', 'fallen', 'yielded'];

function seedPush(seed: number): Vec3 {
  let s = (seed * 2654435761) >>> 0;
  const r = (): number => { s = (Math.imul(s, 1664525) + 1013904223) >>> 0; return s / 4294967296 - 0.5; };
  return [r() * 6, 0, r() * 6];
}

export async function runWalk(spec: WalkSpec, seed: number, track?: Partial<TrackParams>, params?: Partial<LocomotionParams>): Promise<WalkRun> {
  const world = await createWorld({ seed });
  const terrain: Terrain = spec.slope ? slopeGround(world, spec.slope) : flatTerrain(world);
  const c = spawnOnTerrain(world, terrain, { heading: 0 });
  const cc = new CharacterController(c, { params: params ?? {}, tracked: { enabled: spec.tracked !== false, params: track ?? {} } });
  const dt = 1 / 60, n = Math.round(spec.duration / dt);
  const data = new Float64Array(n * WALK_COLS);
  const events: WalkRun['events'] = [];
  const cmd: LocoCommand = { vx: 0, vz: 0, gait: GAIT_AUTO };
  const sp = seedPush(seed);
  const head = c.rig.head * STATE_STRIDE, pel = c.rig.pelvis * STATE_STRIDE;
  let h = 2166136261 >>> 0;
  const mix = (x: number): void => { const q = Math.round(x * 1e5) | 0; h = Math.imul(h ^ (q & 0xffff), 16777619) >>> 0; h = Math.imul(h ^ (q >>> 16), 16777619) >>> 0; };
  let wasTracked = false;
  const w0 = performance.now();
  for (let i = 0; i < n; i++) {
    const t = i * dt;
    spec.command(t, cmd);
    cc.setVelocity(cmd.vx, cmd.vz);
    cc.setGait(cmd.gait);
    if (i === 30) c.applyImpulse('pelvis', sp);
    for (const p of spec.pushes ?? []) if (i === Math.round(p.time / dt)) c.applyImpulse(p.part, p.impulse);
    world.step();
    cc.update();
    for (const e of cc.events) {
      if (e.type === 'modeChanged') events.push({ t, type: 'mode', info: e.mode });
      else if (e.type === 'balanceLost') events.push({ t, type: 'balanceLost', info: (e as { reason?: string }).reason ?? '' });
    }
    if (cc.state.tracked !== wasTracked) { events.push({ t, type: cc.state.tracked ? 'trackOn' : 'trackOff', info: '' }); wasTracked = cc.state.tracked; }
    const s = c.sensors, st = s.states, o = i * WALK_COLS;
    data[o] = t; data[o + 1] = cmd.vx; data[o + 2] = cmd.vz;
    data[o + 3] = s.com[0]!; data[o + 4] = s.com[2]!; data[o + 5] = s.comVel[0]!; data[o + 6] = s.comVel[2]!;
    data[o + 7] = st[pel + 1]!; data[o + 8] = st[head + 1]!;
    data[o + 9] = Math.asin(Math.max(-1, Math.min(1, -s.chestForward[1]!)));
    data[o + 10] = Math.asin(Math.max(-1, Math.min(1, s.chestLeft[1]!)));
    data[o + 11] = s.footL.contact ? 1 : 0; data[o + 12] = s.footR.contact ? 1 : 0;
    for (let k = 0; k < 2; k++) {
      const f = k === 0 ? s.footL : s.footR, b = (k === 0 ? c.rig.footL : c.rig.footR) * STATE_STRIDE, cr = f.corners;
      let slip = Number.NaN, pen = 0;
      if (cr) {
        let lo = 0;
        for (let q = 0; q < 4; q++) {
          if (cr[3 * q + 1]! < cr[3 * lo + 1]!) lo = q;
          pen = Math.max(pen, terrain.heightAt(cr[3 * q]!, cr[3 * q + 2]!) - cr[3 * q + 1]!);
        }
        if (f.contact && f.load > 0.5) {
          const rx = cr[3 * lo]! - st[b]!, ry = cr[3 * lo + 1]! - st[b + 1]!, rz = cr[3 * lo + 2]! - st[b + 2]!;
          const wx = st[b + 10]!, wy = st[b + 11]!, wz = st[b + 12]!;
          slip = Math.hypot(st[b + 7]! + wy * rz - wz * ry, st[b + 9]! + wx * ry - wy * rx);
        }
      }
      data[o + 13 + k] = slip; data[o + 15 + k] = pen;
    }
    data[o + 17] = cc.state.tracked ? 1 : 0; data[o + 18] = cc.state.mode === 'fallen' ? 1 : 0;
    data[o + 19] = cc.state.assist; data[o + 20] = MODES.indexOf(cc.state.mode);
    data[o + 21] = terrain.heightAt(s.com[0]!, s.com[2]!);
    data[o + 22] = cc.state.tracked && cc.tracker ? cc.tracker.debug.trackErr : Number.NaN;
    mix(st[pel]!); mix(st[pel + 1]!); mix(st[pel + 2]!);
  }
  const msPerStep = (performance.now() - w0) / n;
  world.dispose();
  return { scenario: spec.name, seed, n, data, events, hash: h.toString(16).padStart(8, '0'), msPerStep };
}

export interface WalkJudgement {
  readonly pass: boolean;
  readonly outcome: 'walked' | 'recovered' | 'fell-clean' | 'fell';
  readonly fellAt: number;
  /** Mean speed along the command in the steady windows, and its error relative to the commanded speed. */
  readonly speed: number;
  readonly speedErr: number;
  /** Planted-foot contact-point speed (mean / p95, m/s) over the steady windows. */
  readonly slipMean: number;
  readonly slipP95: number;
  /** Deepest foot corner below the terrain over the run (m). */
  readonly penMax: number;
  /** Head height (above the ground under the COM) standard deviation, trunk pitch / roll RMS about their means (deg). */
  readonly headStd: number;
  readonly pitchRms: number;
  readonly rollRms: number;
  /** Assist used: mean and max fraction of body weight over the run. */
  readonly assistMean: number;
  readonly assistMax: number;
  /** Pelvis height above the ground under the COM, mean over the steady windows (m): the sag measure. */
  readonly pelvisMean: number;
  /** Tracked gait: COM velocity error against the reference, mean over the steady windows (m/s; NaN off the tracker). */
  readonly trackErr: number;
  /** Fraction of the steady windows on the tracked gait. */
  readonly trackedFrac: number;
  /** Boundary switches: count, max pelvis-height jump (m) and max speed jump (m/s) over ±0.1 s around each switch. */
  readonly switches: number;
  readonly switchDy: number;
  readonly switchDv: number;
  /** The same ±0.1 s jumps at ordinary moments of the run while moving (p95 over all samples): what a switch is compared with. */
  readonly ordinaryDy: number;
  readonly ordinaryDv: number;
  readonly endSpeed: number;
  readonly failing: string[];
}

const C = WALK_COL;

export function judgeWalk(run: WalkRun, spec: WalkSpec): WalkJudgement {
  const d = run.data, W = WALK_COLS, n = run.n, dt = 1 / 60;
  const at = (i: number, c: number): number => d[i * W + c]!;
  let fellAt = Infinity;
  for (let i = 0; i < n; i++) if (at(i, C.fallen) > 0 || at(i, C.pelvisY) - at(i, C.ground) < 0.55) { fellAt = at(i, C.t); break; }
  const pushT = spec.pushes?.[0]?.time ?? Infinity;
  const inSteady = (t: number): boolean => spec.steady.some(([a, b]) => t >= a && t < b) && t < fellAt - 0.5 && t < pushT;
  let vs = 0, vn = 0, tr = 0;
  const slips: number[] = [], headY: number[] = [], pitch: number[] = [], roll: number[] = [], pelY: number[] = [], tErr: number[] = [];
  for (let i = 0; i < n; i++) {
    const t = at(i, C.t);
    if (!inSteady(t)) continue;
    const cx = at(i, C.cmdVx), cz = at(i, C.cmdVz), cm = Math.hypot(cx, cz);
    if (cm > 1e-3) { vs += (at(i, C.vx) * cx + at(i, C.vz) * cz) / cm; vn++; }
    tr += at(i, C.tracked);
    for (const k of [C.slipL, C.slipR]) { const v = at(i, k); if (v === v) slips.push(v); }
    headY.push(at(i, C.headY) - at(i, C.ground)); pitch.push(at(i, C.pitch)); roll.push(at(i, C.roll));
    pelY.push(at(i, C.pelvisY) - at(i, C.ground)); { const e = at(i, C.trackErr); if (e === e) tErr.push(e); }
  }
  const speed = vn ? vs / vn : Number.NaN;
  const mean = (a: number[]): number => (a.length ? a.reduce((x, y) => x + y, 0) / a.length : Number.NaN);
  const rms = (a: number[]): number => { const m = mean(a); return Math.sqrt(mean(a.map((x) => (x - m) ** 2))); };
  slips.sort((a, b) => a - b);
  let penMax = 0, aSum = 0, aMax = 0;
  for (let i = 0; i < n; i++) { penMax = Math.max(penMax, at(i, C.penL), at(i, C.penR)); aSum += at(i, C.assist); aMax = Math.max(aMax, at(i, C.assist)); }
  let switches = 0, switchDy = 0, switchDv = 0;
  const k10 = Math.round(0.1 / dt);
  for (const e of run.events) {
    if (e.type !== 'trackOn' && e.type !== 'trackOff') continue;
    const i = Math.round(e.t / dt);
    if (i - k10 < 0 || i + k10 >= n) continue;
    switches++;
    switchDy = Math.max(switchDy, Math.abs(at(i + k10, C.pelvisY) - at(i - k10, C.pelvisY)));
    switchDv = Math.max(switchDv, Math.abs(Math.hypot(at(i + k10, C.vx), at(i + k10, C.vz)) - Math.hypot(at(i - k10, C.vx), at(i - k10, C.vz))));
  }
  const ody: number[] = [], odv: number[] = [];
  for (let i = k10; i + k10 < n && at(i, C.t) < fellAt - 0.5; i++) {
    if (Math.hypot(at(i, C.cmdVx), at(i, C.cmdVz)) < 0.3) continue;
    ody.push(Math.abs(at(i + k10, C.pelvisY) - at(i - k10, C.pelvisY)));
    odv.push(Math.abs(Math.hypot(at(i + k10, C.vx), at(i + k10, C.vz)) - Math.hypot(at(i - k10, C.vx), at(i - k10, C.vz))));
  }
  ody.sort((a, b) => a - b); odv.sort((a, b) => a - b);
  const p95 = (a: number[]): number => (a.length ? a[Math.floor(0.95 * (a.length - 1))]! : Number.NaN);
  const endSpeed = Math.hypot(at(n - 1, C.vx), at(n - 1, C.vz));
  const balanceLost = run.events.some((e) => e.type === 'balanceLost');
  const recovered = run.events.some((e) => e.type === 'mode' && e.info === 'recovering');
  const fell = fellAt < Infinity;
  const outcome: WalkJudgement['outcome'] = !fell ? (recovered ? 'recovered' : 'walked') : (balanceLost && run.events.some((e) => e.type === 'mode' && e.info === 'fallen') ? 'fell-clean' : 'fell');
  const failing: string[] = [];
  const speedErr = speed / spec.speed - 1;
  const slipMean = mean(slips), slipP95 = slips.length ? slips[Math.floor(0.95 * (slips.length - 1))]! : Number.NaN;
  const headStd = rms(headY), pitchRms = (rms(pitch) * 180) / Math.PI, rollRms = (rms(roll) * 180) / Math.PI;
  if (spec.kind === 'push') {
    if (outcome === 'fell') failing.push('unclean fall');
  } else {
    if (fell) failing.push('fell');
    if (vn > 0 && !(Math.abs(speedErr) <= 0.15)) failing.push('speed');
    if (slips.length && !(slipMean <= 0.05)) failing.push('slip');
    if (headY.length && !(headStd <= 0.04)) failing.push('head');
    if (pitch.length && !(pitchRms <= 8 && rollRms <= 8)) failing.push('trunk');
    if (spec.endStill && !fell && !(endSpeed < 0.1)) failing.push('end still');
  }
  if (!(penMax <= 0.03)) failing.push('penetration');
  return {
    pass: failing.length === 0, outcome, fellAt, speed, speedErr, slipMean, slipP95, penMax, headStd, pitchRms, rollRms,
    pelvisMean: mean(pelY), trackErr: mean(tErr), assistMean: aSum / n, assistMax: aMax, trackedFrac: vn ? tr / vn : 0, switches, switchDy, switchDv, ordinaryDy: p95(ody), ordinaryDv: p95(odv), endSpeed, failing,
  };
}
