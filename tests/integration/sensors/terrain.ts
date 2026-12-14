/**
 * Terrain scenarios for the sensors on real physics: slopes, stairs, a box under one foot,
 * a dynamic crate, a kinematic moving platform, a ledge and a bumpy height field.
 * Builders return the world + character; `trace` records the sensor values the checks need,
 * together with independently computed ground truth (raycasts / analytic surfaces).
 */
import { STATE_STRIDE, type Quat, type Vec3 } from '../../../src/core/types.js';
import { createHoldPose, definePose } from '../../../src/behaviours/index.js';
import { restPose } from '../../../src/rig/index.js';
import type { Character, World } from '../../../src/world/types.js';
import type { PartContacts, Posture } from '../../../src/sensors/types.js';
import { CONTACT_STRIDE } from '../../../src/backend/types.js';
import { DT, lyingTruth, makeWorldBare, stateTime, type LyingTruth } from './scenarios.js';

const DEG = Math.PI / 180;

/**
 * Terrain worlds use the test shim (worldShim.ts: fills the optional PartContacts.other /
 * otherVelocity and probe body / velocity) unless switched off, to compare with the world as is.
 */
let useShim = true;
export function setShim(on: boolean): void {
  useShim = on;
}
const newWorld = (): ReturnType<typeof makeWorldBare> => makeWorldBare(1, useShim);

export const qAxisX = (a: number): Quat => [Math.sin(a / 2), 0, 0, Math.cos(a / 2)];
export const qAxisZ = (a: number): Quat => [0, 0, Math.sin(a / 2), Math.cos(a / 2)];
export const qAxisY = (a: number): Quat => [0, Math.sin(a / 2), 0, Math.cos(a / 2)];

/** Rest-pose sole corners (world, character at `position` with `heading`), 4 per foot, L then R. */
export function restSoleCorners(c: Character, position: Vec3, heading: number): Vec3[] {
  const n = c.rig.partCount;
  const pos = new Float64Array(n * 3), q = new Float64Array(n * 4);
  restPose(c.rig, position, heading, pos, q);
  const out: Vec3[] = [];
  for (const f of [c.rig.footL, c.rig.footR]) {
    const sh = c.rig.def.parts[f]!.shape;
    if (sh.kind !== 'box') throw new Error('box feet expected');
    const [hx, hy, hz] = sh.halfExtents;
    const s = Math.sin(heading), co = Math.cos(heading);
    for (const [lx, lz] of [[hx, hz], [-hx, hz], [-hx, -hz], [hx, -hz]] as const) {
      out.push([pos[f * 3]! + co * lx + s * lz, pos[f * 3 + 1]! - hy, pos[f * 3 + 2]! - s * lx + co * lz]);
    }
  }
  return out;
}

/** Spawn so that the lowest rest sole corner clears `surface` by `clear`. */
export function spawnOn(w: World, surface: (x: number, z: number) => number, x: number, z: number, heading: number, clear = 0.004): Character {
  const c = w.spawnCharacter({ position: [x, 50, z], heading });
  let lift = -Infinity;
  for (const p of restSoleCorners(c, [x, 0, z], heading)) lift = Math.max(lift, surface(p[0], p[2]) - p[1]);
  c.reset([x, lift + clear, z], heading);
  return c;
}

// ---- terrains -------------------------------------------------------------------------------------
export interface Terrain {
  w: World;
  /** Analytic surface height (independent of the sensors' probes). */
  surface: (x: number, z: number) => number;
  /** Analytic surface normal. */
  normal: (x: number, z: number) => Vec3;
  label: string;
}

/** Plane rising toward +Z by `deg` degrees, through the origin. */
export async function slope(deg: number): Promise<Terrain> {
  const w = await newWorld();
  const t = deg * DEG;
  const n: Vec3 = [0, Math.cos(t), -Math.sin(t)];
  w.addStatic({ name: 'slope', shape: { kind: 'box', halfExtents: [8, 0.5, 8] }, position: [-0.5 * n[0], -0.5 * n[1], -0.5 * n[2]], rotation: qAxisX(-t), friction: 1 });
  return { w, surface: (_x, z) => z * Math.tan(t), normal: () => n, label: `slope ${deg}°` };
}

/** Flat floor at y = 0 plus stairs rising toward +Z: step k (k = 1..n) spans z in [k·tread − tread/2 + z0, ...), top at k·riser. */
export async function stairs(riser = 0.15, tread = 0.3, steps = 6, z0 = 0.15): Promise<Terrain> {
  const w = await newWorld();
  w.addStatic({ name: 'ground', shape: { kind: 'box', halfExtents: [20, 1, 20] }, position: [0, -1, 0], friction: 1 });
  for (let k = 1; k <= steps; k++) {
    const zs = z0 + (k - 1) * tread; // front edge of step k
    const h = k * riser;
    w.addStatic({ name: `step${k}`, shape: { kind: 'box', halfExtents: [1.5, h / 2, tread / 2] }, position: [0, h / 2, zs + tread / 2], friction: 1 });
  }
  // top landing
  const zt = z0 + steps * tread;
  w.addStatic({ name: 'landing', shape: { kind: 'box', halfExtents: [1.5, (steps * riser) / 2, 1.5] }, position: [0, (steps * riser) / 2, zt + 1.5], friction: 1 });
  const surface = (x: number, z: number): number => {
    if (Math.abs(x) > 1.5 || z < z0) return 0;
    const k = Math.min(steps, Math.floor((z - z0) / tread) + 1);
    return k * riser;
  };
  return { w, surface, normal: () => [0, 1, 0], label: `stairs ${riser * 100} cm` };
}

export async function flatWith(extra?: (w: World) => void, label = 'flat'): Promise<Terrain> {
  const w = await newWorld();
  w.addStatic({ name: 'ground', shape: { kind: 'box', halfExtents: [20, 1, 20] }, position: [0, -1, 0], friction: 1 });
  extra?.(w);
  return { w, surface: () => 0, normal: () => [0, 1, 0], label };
}

/** Raised floor (top y = 1) ending at z = edgeZ; the floor below at y = 0. */
export async function ledge(edgeZ: number, height = 1): Promise<Terrain> {
  const w = await newWorld();
  w.addStatic({ name: 'ground', shape: { kind: 'box', halfExtents: [20, 1, 20] }, position: [0, -1, 0], friction: 1 });
  w.addStatic({ name: 'platform', shape: { kind: 'box', halfExtents: [3, height / 2, 3] }, position: [0, height / 2, edgeZ - 3], friction: 1 });
  return { w, surface: (x, z) => (Math.abs(x) <= 3 && z <= edgeZ ? height : 0), normal: () => [0, 1, 0], label: `ledge` };
}

/** Height field with smooth bumps: h = A·sin(kx·x)·sin(kz·z). */
export async function bumps(amp = 0.04, wavelength = 0.8, size = 8, samples = 81): Promise<Terrain> {
  const w = await newWorld();
  const k = (2 * Math.PI) / wavelength;
  const heights = new Float32Array(samples * samples);
  const cell = size / (samples - 1);
  for (let iz = 0; iz < samples; iz++) {
    for (let ix = 0; ix < samples; ix++) {
      const x = ix * cell - size / 2, z = iz * cell - size / 2;
      heights[iz * samples + ix] = amp * Math.sin(k * x) * Math.sin(k * z);
    }
  }
  w.addStatic({ name: 'bumps', shape: { kind: 'heightField', samples, size, heights }, position: [0, 0, 0], friction: 1 });
  // Exact surface of the triangulated field is close to the analytic one at this resolution (cell 0.1 m).
  const surface = (x: number, z: number): number => amp * Math.sin(k * x) * Math.sin(k * z);
  const normal = (x: number, z: number): Vec3 => {
    const dx = amp * k * Math.cos(k * x) * Math.sin(k * z), dz = amp * k * Math.sin(k * x) * Math.cos(k * z);
    const l = Math.hypot(dx, 1, dz);
    return [-dx / l, 1 / l, -dz / l];
  };
  return { w, surface, normal, label: 'height field bumps' };
}

// ---- poses ------------------------------------------------------------------------------------------
/** Hold the rest pose with both ankles rotated (degrees: swing1 > 0 plantarflex, < 0 dorsiflex). */
export function holdAnkles(c: Character, swing1: number, swing2 = 0, tone = 1.5): void {
  const def = createHoldPose({ id: `sensorsAnkles${swing1}_${swing2}`, pose: (rig) => definePose(rig, { ankle: { swing1, swing2 } }, { limits: 'clamp' }) });
  c.behaviours.start(def, { tone }, { fadeIn: 0 });
}

// ---- trace --------------------------------------------------------------------------------------------
export interface FootRec {
  contact: boolean;
  touching: boolean;
  groundHeight: number;
  clearance: number;
  normal: Vec3;
  tilt: number;
  pos: Vec3;
  /** Analytic ground height / normal under the sole centre. */
  trueGround: number;
  /**
   * Analytic ground height averaged over the points where the foot actually touches (the world's
   * contact list for the foot part, physics, not the sensors); under the sole centre when it has none.
   * A foot standing on its heel or on one bump is supported there, not under its centre.
   */
  trueSupport: number;
  trueNormal: Vec3;
  slip: number;
  supportPoints: number;
}
export interface TerrainRec {
  t: number;
  footL: FootRec;
  footR: FootRec;
  supportCount: number;
  poly: number[];
  margin: number;
  comMargin: number;
  cp: Vec3;
  com: Vec3;
  comVel: Vec3;
  comHeight: number;
  groundHeight: number;
  trueGroundUnderCom: number;
  omega0: number;
  uprightness: number;
  airborne: boolean;
  heading: number;
  posture: Posture;
  tti: [number, number, number];
  supportCenterY: number;
  pendulumHeight: number;
  groundVel: Vec3;
  groundBodyL: number;
  groundBodyR: number;
  fall: [number, number];
  /** head, chest, pelvis contact this step. */
  trunkContact: [boolean, boolean, boolean];
  /** head, chest, pelvis: lowest point of the part's shape above the analytic ground under it (m). */
  trunkLow: [number, number, number];
  /** head, chest, pelvis vertical velocity (m/s). */
  trunkVy: [number, number, number];
  truth: LyingTruth;
}
const v3 = (a: ArrayLike<number>): Vec3 => [a[0]!, a[1]!, a[2]!];
function qrotY(q: ArrayLike<number>, o: number, v: Vec3): number {
  // y component of q·v·q*
  const x = q[o]!, y = q[o + 1]!, z = q[o + 2]!, w = q[o + 3]!;
  const tx = 2 * (y * v[2] - z * v[1]), tz = 2 * (x * v[1] - y * v[0]);
  return v[1] + w * (2 * (z * v[0] - x * v[2])) + (z * tx - x * tz);
}
/** Lowest point of part p's shape minus the analytic ground height under the part centre. */
export function partLow(c: Character, p: number, ter: Terrain): number {
  const st = c.sensors.states, o = p * STATE_STRIDE;
  const sh = c.rig.def.parts[p]!.shape;
  let ext = 0;
  if (sh.kind === 'sphere') ext = sh.radius;
  else if (sh.kind === 'capsule') ext = Math.abs(qrotY(st, o + 3, [0, sh.halfHeight, 0])) + sh.radius;
  else if (sh.kind === 'box') {
    const h = sh.halfExtents;
    ext = Math.abs(qrotY(st, o + 3, [h[0], 0, 0])) + Math.abs(qrotY(st, o + 3, [0, h[1], 0])) + Math.abs(qrotY(st, o + 3, [0, 0, h[2]]));
  }
  return st[o + 1]! - ext - ter.surface(st[o]!, st[o + 2]!);
}
export function record(w: World, c: Character, ter: Terrain): TerrainRec {
  const f = c.sensors;
  const foot = (s: 0 | 1): FootRec => {
    const ft = s === 0 ? f.footL : f.footR;
    const p = v3(ft.position);
    const part = s === 0 ? c.rig.footL : c.rig.footR;
    const pc = (c as unknown as { contacts?: PartContacts }).contacts;
    let supSum = 0, supN = 0;
    if (pc) {
      for (let i = 0; i < pc.count; i++) {
        if (pc.part[i] !== part || pc.self[i]) continue;
        const d = i * CONTACT_STRIDE;
        supSum += ter.surface(pc.data[d]!, pc.data[d + 2]!);
        supN++;
      }
    }
    const anyFt = ft as unknown as { touching?: boolean; supportPointCount?: number };
    return {
      contact: ft.contact,
      touching: anyFt.touching ?? ft.contactCount > 0,
      groundHeight: ft.groundHeight,
      clearance: ft.clearance,
      normal: v3(ft.groundNormal),
      tilt: ft.tilt,
      pos: p,
      trueGround: ter.surface(p[0], p[2]),
      trueSupport: supN > 0 ? supSum / supN : ter.surface(p[0], p[2]),
      trueNormal: ter.normal(p[0], p[2]),
      slip: ft.slipSpeed,
      supportPoints: anyFt.supportPointCount ?? -1,
    };
  };
  const gv = (f as unknown as { groundVelocity?: Float64Array }).groundVelocity;
  return {
    t: stateTime(w),
    footL: foot(0),
    footR: foot(1),
    supportCount: f.supportCount,
    poly: Array.from(f.supportPolygon.subarray(0, 2 * f.supportCount)),
    margin: f.stabilityMargin,
    comMargin: f.comMargin,
    cp: v3(f.capturePoint),
    com: v3(f.com),
    comVel: v3(f.comVel),
    comHeight: f.comHeight,
    groundHeight: f.groundHeight,
    trueGroundUnderCom: ter.surface(f.com[0]!, f.com[2]!),
    omega0: f.omega0,
    uprightness: f.uprightness,
    airborne: f.airborne,
    heading: f.heading,
    posture: f.posture,
    tti: [f.timeToImpact[0]!, f.timeToImpact[1]!, f.timeToImpact[2]!],
    supportCenterY: f.supportCenter[1]!,
    groundVel: gv ? v3(gv) : [NaN, NaN, NaN],
    pendulumHeight: (f as unknown as { pendulumHeight?: number }).pendulumHeight ?? NaN,
    groundBodyL: (f.footL as unknown as { groundBody?: number }).groundBody ?? NaN,
    groundBodyR: (f.footR as unknown as { groundBody?: number }).groundBody ?? NaN,
    fall: [f.fallDirection[0]!, f.fallDirection[2]!],
    trunkContact: [f.partContact[c.rig.head] === 1, f.partContact[c.rig.chest] === 1, f.partContact[c.rig.pelvis] === 1],
    trunkLow: [partLow(c, c.rig.head, ter), partLow(c, c.rig.chest, ter), partLow(c, c.rig.pelvis, ter)],
    trunkVy: [f.states[c.rig.head * STATE_STRIDE + 8]!, f.states[c.rig.chest * STATE_STRIDE + 8]!, f.states[c.rig.pelvis * STATE_STRIDE + 8]!],
    truth: lyingTruth(c, f.states).truth,
  };
}
export function run(w: World, c: Character, ter: Terrain, seconds: number, each?: (i: number) => void): TerrainRec[] {
  const out: TerrainRec[] = [];
  const n = Math.round(seconds / DT);
  for (let i = 0; i < n; i++) {
    each?.(i);
    w.step();
    out.push(record(w, c, ter));
  }
  return out;
}

/** Chest-centre world position (for pushes). */
export function chestPoint(c: Character): Vec3 {
  const s = c.sensors.states, o = c.rig.chest * STATE_STRIDE;
  return [s[o]!, s[o + 1]!, s[o + 2]!];
}

/**
 * Time-to-impact check over a fall: for each trunk part (head, chest, pelvis) the actual impact
 * is the midpoint of the step in which its contact first appears or its lowest point first comes
 * within LOW_TOUCH of the analytic ground below it, or its descent is stopped abruptly (falling
 * faster than 0.8 m/s, then losing more than 60 % of that speed in one step: the impact went
 * through another part, e.g. an arm under the chest on a sideways fall); after `from`. Every frame
 * from `from` up to 3 steps before that impact with a finite prediction gives an error
 * (t + tti − actual). Returns per part {actual, n, meanAbs, maxAbs, coverage}.
 */
export const LOW_TOUCH = 0.03;
/** Steps over which a descent losing more than 60 % of its speed counts as an impact through another part. */
export const ARREST_STEPS = 4;
export interface TtiStat { actual: number; n: number; meanAbs: number; maxAbs: number; coverage: number }
export function ttiStats(r: TerrainRec[], from: number): TtiStat[] {
  const out: TtiStat[] = [];
  for (let j = 0; j < 3; j++) {
    const idx = r.findIndex((s, i) => {
      if (i < from) return false;
      if (s.trunkContact[j] || s.trunkLow[j]! < LOW_TOUCH) return true;
      // Arrest through another part can take a few steps (a head stopped on the arm and shoulder decelerates over ~4 frames and comes to
      // rest a few cm above the ground, outside LOW_TOUCH): compare with the descent speed up to ARREST_STEPS steps back.
      for (let k = 1; k <= ARREST_STEPS && i - k >= 0; k++) {
        const pv = r[i - k]!.trunkVy[j]!;
        // one step: more than 60 % of the speed lost (as before); over several steps the part must be all but stopped (more than 85 % lost),
        // so a body that is only slowed while it folds or rolls is not taken for an impact
        if (pv < -0.8 && s.trunkVy[j]! > (k === 1 ? 0.4 : 0.15) * pv) return true;
      }
      return false;
    });
    if (idx < 0) {
      out.push({ actual: NaN, n: 0, meanAbs: NaN, maxAbs: NaN, coverage: 0 });
      continue;
    }
    const actual = r[idx]!.t - DT / 2;
    const errs: number[] = [];
    let frames = 0;
    for (let i = from; i <= idx - 3; i++) {
      frames++;
      const p = r[i]!.tti[j]!;
      if (Number.isFinite(p)) errs.push(r[i]!.t + p - actual);
    }
    out.push({
      actual,
      n: errs.length,
      meanAbs: errs.length ? errs.reduce((a, e) => a + Math.abs(e), 0) / errs.length : NaN,
      maxAbs: errs.reduce((a, e) => Math.max(a, Math.abs(e)), 0),
      coverage: frames ? errs.length / frames : NaN,
    });
  }
  return out;
}

/** Start a limp (relaxed) layer on the character. */
export { startLimp } from './scenarios.js';
