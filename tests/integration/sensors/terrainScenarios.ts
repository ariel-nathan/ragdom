/**
 * Terrain scenarios on real physics, summarised into one metrics record each (shared by the
 * integration test and scripts/sensors-report.ts). Ground truth is analytic (terrain builders)
 * or computed from body states, never from the sensors' own probes.
 */
import { STATE_STRIDE } from '../../../src/core/types.js';
import type { Character } from '../../../src/world/types.js';
import { angleBetweenXZ, DT, wrap } from './scenarios.js';
import * as T from './terrain.js';
import type { TerrainRec, Terrain, TtiStat } from './terrain.js';

const DEG = Math.PI / 180;
const LYING = new Set(['prone', 'supine', 'side_l', 'side_r']);

export interface TerrainSummary {
  label: string;
  /** Frames in the evaluation window (both/expected feet supporting, upright). */
  frames: number;
  /** Max |foot.groundHeight − analytic ground under the sole centre| (mm), supporting feet with a probe hit. */
  footGhErrMm: number;
  /** Max angle between foot.groundNormal and the analytic normal (deg), feet with contacts. */
  footNormalErrDeg: number;
  /** Mean foot tilt (deg) of supporting feet. */
  footTiltDeg: number;
  /** Max |comHeight − (COM.y − analytic ground under COM)| (mm). */
  comHeightErrMm: number;
  /** Max |pendulumHeight − (COM.y − true support level)| (mm). */
  pendulumErrMm: number;
  /** Mean pendulumHeight − comHeight (mm): how far the two definitions differ here. */
  pendulumMinusComHMm: number;
  /** Min uprightness in the window (relative to gravity). */
  uprightMin: number;
  /** Max |heading − expected| (deg). */
  headingErrDeg: number;
  /** Fraction of window frames with posture 'upright'. */
  uprightShare: number;
  /** Window frames reported airborne. */
  airborneFrames: number;
  marginMean: number;
  marginMin: number;
  /** Margin a sensor ignoring the ground's motion would report (absolute COM velocity), mean. */
  marginAbsVelMean: number;
  /** Mean |frame.groundVelocity − true support velocity| (m/s). */
  groundVelErr: number;
  /** Share of supporting-foot frames whose groundBody equals the expected body (NaN when not checked). */
  groundBodyOk: number;
  /** Max (polygon vertex z − edge z) (m) for the ledge; NaN elsewhere. */
  polygonOverAir: number;
  /** Fall phase (pushed / toppled scenarios). */
  fell: boolean;
  fallDirVsPushDeg: number;
  tti: TtiStat[];
  finalPosture: string;
  finalTruth: string;
  /** Scenario-specific numbers. */
  extra: Record<string, number>;
  notes: string[];
}

function empty(label: string): TerrainSummary {
  return {
    label,
    frames: 0,
    footGhErrMm: NaN,
    footNormalErrDeg: NaN,
    footTiltDeg: NaN,
    comHeightErrMm: NaN,
    pendulumErrMm: NaN,
    pendulumMinusComHMm: NaN,
    uprightMin: NaN,
    headingErrDeg: NaN,
    uprightShare: NaN,
    airborneFrames: 0,
    marginMean: NaN,
    marginMin: NaN,
    marginAbsVelMean: NaN,
    groundVelErr: NaN,
    groundBodyOk: NaN,
    polygonOverAir: NaN,
    fell: false,
    fallDirVsPushDeg: NaN,
    tti: [],
    finalPosture: '',
    finalTruth: '',
    extra: {},
    notes: [],
  };
}

const angDeg = (a: readonly number[], b: readonly number[]): number =>
  Math.acos(Math.min(1, Math.max(-1, a[0]! * b[0]! + a[1]! * b[1]! + a[2]! * b[2]!))) / DEG;

/** Signed distance of (x,z) to a CCW polygon (positive inside), brute force. */
function marginOf(px: number, pz: number, poly: number[]): number {
  const n = poly.length / 2;
  if (n === 0) return -Infinity;
  let best = Infinity, inside = n >= 3;
  for (let i = 0; i < n; i++) {
    const ax = poly[2 * i]!, az = poly[2 * i + 1]!, bx = poly[(2 * i + 2) % (2 * n)]!, bz = poly[(2 * i + 3) % (2 * n)]!;
    const ex = bx - ax, ez = bz - az, l2 = ex * ex + ez * ez;
    const t = l2 > 0 ? Math.max(0, Math.min(1, ((px - ax) * ex + (pz - az) * ez) / l2)) : 0;
    best = Math.min(best, Math.hypot(px - ax - t * ex, pz - az - t * ez));
    // CCW seen from above with x,z: inside when cross((b−a),(p−a)) has the polygon's orientation.
    const cr = ex * (pz - az) - ez * (px - ax);
    if (cr > 0) inside = false;
  }
  return inside ? best : -best;
}

export interface WindowOpts {
  heading: number;
  /** True support level (m) for pendulumHeight; default: mean analytic ground at the supporting feet's actual contact points. */
  supportY?: (r: TerrainRec) => number;
  supportVel?: (r: TerrainRec, i: number) => [number, number, number];
  groundBody?: number;
  edgeZ?: number;
  /** Which feet must support for a frame to count (default both). */
  feet?: 'both' | 'left';
}

/** Evaluate a standing window. */
export function evalWindow(s: TerrainSummary, r: TerrainRec[], from: number, to: number, o: WindowOpts): void {
  const gh: number[] = [], nE: number[] = [], tilt: number[] = [], comE: number[] = [], penE: number[] = [], penC: number[] = [];
  const up: number[] = [], hd: number[] = [], m: number[] = [], mAbs: number[] = [], gvE: number[] = [];
  let upr = 0, air = 0, gbN = 0, gbOk = 0, over = -Infinity;
  for (let i = from; i < Math.min(to, r.length); i++) {
    const x = r[i]!;
    const feetOk = o.feet === 'left' ? x.footL.contact : x.footL.contact && x.footR.contact;
    if (!feetOk || x.uprightness < 0.9) continue;
    for (const f of [x.footL, x.footR]) {
      if (!f.contact) continue;
      if (Number.isFinite(f.groundHeight)) gh.push(Math.abs(f.groundHeight - f.trueGround) * 1000);
      if (f.touching) nE.push(angDeg(f.normal, f.trueNormal));
      tilt.push(f.tilt / DEG);
    }
    comE.push(Math.abs(x.comHeight - (x.com[1] - x.trueGroundUnderCom)) * 1000);
    const sup = o.supportY ? o.supportY(x) : meanSupportTruth(x);
    penE.push(Math.abs(x.pendulumHeight - (x.com[1] - sup)) * 1000);
    penC.push((x.pendulumHeight - x.comHeight) * 1000);
    up.push(x.uprightness);
    hd.push(Math.abs(wrap(x.heading - o.heading)) / DEG);
    if (x.posture === 'upright') upr++;
    if (x.airborne) air++;
    m.push(x.margin);
    // Same polygon, capture point from the absolute COM velocity.
    const ax = x.com[0] + x.comVel[0] / x.omega0, az = x.com[2] + x.comVel[2] / x.omega0;
    mAbs.push(marginOf(ax, az, x.poly));
    if (o.supportVel) {
      const v = o.supportVel(x, i);
      gvE.push(Math.hypot(x.groundVel[0] - v[0], x.groundVel[1] - v[1], x.groundVel[2] - v[2]));
    }
    if (o.groundBody !== undefined) {
      for (const [f, b] of [[x.footL, x.groundBodyL], [x.footR, x.groundBodyR]] as const) {
        if (!f.contact) continue;
        gbN++;
        if (b === o.groundBody) gbOk++;
      }
    }
    if (o.edgeZ !== undefined) for (let k = 1; k < x.poly.length; k += 2) over = Math.max(over, x.poly[k]! - o.edgeZ);
  }
  const mx = (a: number[]): number => (a.length ? Math.max(...a) : NaN);
  const mean = (a: number[]): number => (a.length ? a.reduce((p, q) => p + q, 0) / a.length : NaN);
  s.frames = up.length;
  s.footGhErrMm = mx(gh);
  s.footNormalErrDeg = mx(nE);
  s.footTiltDeg = mean(tilt);
  s.comHeightErrMm = mx(comE);
  s.pendulumErrMm = mx(penE);
  s.pendulumMinusComHMm = mean(penC);
  s.uprightMin = up.length ? Math.min(...up) : NaN;
  s.headingErrDeg = mx(hd);
  s.uprightShare = up.length ? upr / up.length : NaN;
  s.airborneFrames = air;
  s.marginMean = mean(m);
  s.marginMin = m.length ? Math.min(...m) : NaN;
  s.marginAbsVelMean = mean(mAbs);
  s.groundVelErr = mean(gvE);
  s.groundBodyOk = gbN ? gbOk / gbN : NaN;
  s.polygonOverAir = o.edgeZ !== undefined ? over : NaN;
}

function meanSupportTruth(x: TerrainRec): number {
  let s = 0, n = 0;
  for (const f of [x.footL, x.footR]) {
    if (!f.contact) continue;
    s += f.trueSupport;
    n++;
  }
  return n ? s / n : NaN;
}

/** Evaluate the fall that follows frame `from` (push / topple). */
export function evalFall(s: TerrainSummary, r: TerrainRec[], from: number, pushDir: [number, number] | null, c: Character): void {
  const com0 = r[Math.max(0, from - 1)]!.com;
  const last = r[r.length - 1]!;
  s.fell = last.com[1] < com0[1] - 0.4;
  if (pushDir) {
    const k = r.findIndex((x, i) => i >= from && x.margin < 0);
    if (k >= 0) {
      const f = r[Math.min(r.length - 1, k + 3)]!.fall;
      s.fallDirVsPushDeg = angleBetweenXZ(f[0], f[1], pushDir[0], pushDir[1]);
    }
  }
  const t0 = r.findIndex((x, i) => i >= from && x.tti.some((v) => Number.isFinite(v)));
  s.tti = T.ttiStats(r, t0 >= 0 ? t0 : from);
  s.finalPosture = last.posture;
  s.finalTruth = last.truth;
  void c;
}

const pushChest = (c: Character, dx: number, dz: number, J: number): void => {
  const st = c.sensors.states, o = c.rig.chest * STATE_STRIDE;
  c.applyImpulse(c.rig.chest, [dx * J, 0, dz * J], [st[o]!, st[o + 1]!, st[o + 2]!]);
};

// ---- scenarios ------------------------------------------------------------------------------------

export type Facing = 'up' | 'down' | 'across';
const FACING: Record<Facing, number> = { up: 0, down: Math.PI, across: Math.PI / 2 };

/** Stand on a slope (ankles held at the slope angle), 1.5 s; across slopes topple: the fall and lying posture are evaluated. */
export async function slopeStanding(deg: number, facing: Facing): Promise<TerrainSummary> {
  const ter = await T.slope(deg);
  const h = FACING[facing];
  const c = T.spawnOn(ter.w, ter.surface, 0, 0, h);
  T.holdAnkles(c, facing === 'up' ? -deg : facing === 'down' ? deg : 0, facing === 'across' ? -deg : 0);
  const secs = facing === 'across' ? 4 : 1.5;
  const r = T.run(ter.w, c, ter, secs);
  const s = empty(`slope ${deg}° ${facing}, standing`);
  evalWindow(s, r, Math.round(0.25 / DT), Math.round(1.5 / DT), { heading: h });
  if (facing === 'across') {
    const k = r.findIndex((x) => x.margin < 0 && x.uprightness < 0.95);
    evalFall(s, r, Math.max(1, k), null, c);
    s.notes.push('passive stance across the slope topples (no balance controller): fall + lying evaluated');
  } else {
    s.finalPosture = r[r.length - 1]!.posture;
    s.finalTruth = r[r.length - 1]!.truth;
  }
  ter.w.dispose();
  return s;
}

/** Stand facing up the slope, then a push down the slope (toward −Z); limp after the push. */
export async function slopePushed(deg: number, J = 40): Promise<TerrainSummary> {
  const ter = await T.slope(deg);
  const c = T.spawnOn(ter.w, ter.surface, 0, 0, 0);
  T.holdAnkles(c, -deg);
  const pre = T.run(ter.w, c, ter, 0.5);
  const s = empty(`slope ${deg}° pushed down-slope ${J} N·s`);
  evalWindow(s, pre, Math.round(0.25 / DT), pre.length, { heading: 0 });
  T.startLimp(c, 0.2);
  pushChest(c, 0, -1, J);
  const r = pre.concat(T.run(ter.w, c, ter, 3.5));
  evalFall(s, r, pre.length, [0, -1], c);
  ter.w.dispose();
  return s;
}

const STEP_Z0 = 0.15, TREAD = 0.3, RISER = 0.15;
/** Both feet on step 2 (top 0.30 m), facing up the stairs. */
export async function stairsStanding(): Promise<TerrainSummary> {
  const ter = await T.stairs(RISER, TREAD, 6, STEP_Z0);
  // Sole spans z in [z0+0.01, z0+0.27] for a spawn at z0: step 2 is z in [0.45, 0.75].
  const c = T.spawnOn(ter.w, ter.surface, 0, 0.53, 0);
  const r = T.run(ter.w, c, ter, 1.0);
  const s = empty('stairs 15 cm: both feet on step 2');
  evalWindow(s, r, Math.round(0.25 / DT), r.length, { heading: 0, supportY: () => 2 * RISER });
  s.finalPosture = r[r.length - 1]!.posture;
  s.finalTruth = r[r.length - 1]!.truth;
  ter.w.dispose();
  return s;
}

/** Standing on step 4 facing down the stairs, limp and pushed forward: falls down the stairs. */
export async function stairsFall(J = 30): Promise<TerrainSummary> {
  const ter = await T.stairs(RISER, TREAD, 6, STEP_Z0);
  const c = T.spawnOn(ter.w, ter.surface, 0, 1.27, Math.PI);
  const pre = T.run(ter.w, c, ter, 0.33);
  T.startLimp(c, 0.2);
  pushChest(c, 0, -1, J);
  const r = pre.concat(T.run(ter.w, c, ter, 3.5));
  const s = empty(`stairs 15 cm: fall down the stairs (push ${J} N·s)`);
  evalFall(s, r, pre.length, [0, -1], c);
  ter.w.dispose();
  return s;
}

/** Left foot on a 10 cm box, right foot hanging above the floor. */
export async function boxUnderFoot(): Promise<TerrainSummary> {
  const ter = await T.flatWith((w) => w.addStatic({ name: 'box', shape: { kind: 'box', halfExtents: [0.15, 0.05, 0.25] }, position: [0.12, 0.05, 0.05], friction: 1 }), 'box');
  ter.surface = (x, z) => (Math.abs(x - 0.12) <= 0.15 && Math.abs(z - 0.05) <= 0.25 ? 0.1 : 0);
  const c = T.spawnOn(ter.w, ter.surface, 0, 0, 0);
  const r = T.run(ter.w, c, ter, 1.0);
  const s = empty('one foot on a 10 cm box');
  evalWindow(s, r, 5, Math.round(0.4 / DT), { heading: 0, feet: 'left', supportY: () => 0.1 });
  // Right foot: hanging; its clearance must match its sole height above the floor.
  let maxErr = 0, n = 0;
  const leftOnly: number[] = [];
  for (let i = 5; i < Math.round(0.4 / DT); i++) {
    const x = r[i]!;
    if (x.footR.contact) continue;
    n++;
    maxErr = Math.max(maxErr, Math.abs(x.footR.clearance - (x.footR.pos[1] - 0)));
    if (x.footL.contact) leftOnly.push(...x.poly.filter((_, k) => k % 2 === 0).map((px) => px));
  }
  s.extra = { rightFreeFrames: n, rightClearanceErrMm: maxErr * 1000, polyXMin: Math.min(...leftOnly), polyXMax: Math.max(...leftOnly) };
  s.notes.push(`right foot hanging in ${n} frames, clearance error max ${(maxErr * 1000).toFixed(1)} mm; polygon x in [${Math.min(...leftOnly).toFixed(3)}, ${Math.max(...leftOnly).toFixed(3)}] (left sole only)`);
  s.finalPosture = r[r.length - 1]!.posture;
  ter.w.dispose();
  return s;
}

/** Standing on a dynamic 40 kg crate (0.8 × 0.4 × 0.8 m). */
export async function crate(): Promise<TerrainSummary> {
  let id = -1;
  const ter = await T.flatWith((w) => {
    id = w.addProp({ name: 'crate', shape: { kind: 'box', halfExtents: [0.4, 0.2, 0.4] }, position: [0, 0.2, 0.05], mass: 40, friction: 1 });
  }, 'crate');
  ter.surface = (x, z) => (Math.abs(x) <= 0.4 && Math.abs(z - 0.05) <= 0.4 ? 0.4 : 0);
  const c = T.spawnOn(ter.w, ter.surface, 0, 0, 0);
  const r = T.run(ter.w, c, ter, 1.5);
  const s = empty('dynamic 40 kg crate');
  evalWindow(s, r, Math.round(0.25 / DT), r.length, { heading: 0, supportY: () => 0.4, groundBody: id, supportVel: () => [0, 0, 0] });
  s.finalPosture = r[r.length - 1]!.posture;
  ter.w.dispose();
  return s;
}

/**
 * Kinematic platform moving along +X. 'constant': 1 m/s from the start, the character spawned
 * moving with it. 'accelerating': at rest for 1 s, then 4 m/s² for 0.5 s.
 */
export async function platform(mode: 'constant' | 'accelerating'): Promise<TerrainSummary & { marginAfterAccMin: number; stepsToNegative: number }> {
  let id = -1;
  const ter = await T.flatWith((w) => {
    id = w.addProp({ name: 'platform', shape: { kind: 'box', halfExtents: [3, 0.05, 3] }, position: [0, 0.05, 0], mass: 100, kinematic: true, friction: 1 });
  }, 'platform');
  ter.surface = () => 0.1;
  const c = T.spawnOn(ter.w, ter.surface, 0, 0, 0);
  const vOf = (i: number): number => (mode === 'constant' ? 1 : i < 60 ? 0 : Math.min(2, (i - 60) * DT * 4));
  if (mode === 'constant') for (const b of c.bodies) ter.w.backend.setBodyVelocity(b, [1, 0, 0], [0, 0, 0]);
  let x = 0;
  const vAt: number[] = [];
  const r = T.run(ter.w, c, ter, 1.6, (i) => {
    const v = vOf(i);
    vAt.push(v);
    x += v * DT;
    ter.w.moveProp(id, [x, 0.05, 0], [0, 0, 0, 1]);
  });
  // Frame i describes the state after the physics step of iteration i − 1 (stateTime): the platform velocity then is vAt[i − 1].
  const supVel = (_x: TerrainRec, i: number): [number, number, number] => [vAt[Math.max(0, i - 1)]!, 0, 0];
  const s = empty(mode === 'constant' ? 'kinematic platform 1 m/s' : 'kinematic platform accelerating 4 m/s² (from t = 1 s)');
  evalWindow(s, r, Math.round(0.3 / DT), mode === 'constant' ? r.length : 60, { heading: 0, supportY: () => 0.1, groundBody: id, supportVel: supVel });
  let mn = Infinity, steps = -1;
  if (mode === 'accelerating') {
    for (let i = 61; i < r.length; i++) {
      mn = Math.min(mn, r[i]!.margin);
      if (steps < 0 && r[i]!.margin < 0) steps = i - 61;
    }
  }
  s.finalPosture = r[r.length - 1]!.posture;
  s.extra = { marginAfterAccMin: mn, stepsToNegative: steps, groundBodyL: r[r.length - 1]!.groundBodyL };
  if (mode === 'accelerating') s.notes.push(`acceleration starts at t = 1 s: margin < 0 after ${steps} steps, min ${(mn * 1000).toFixed(0)} mm`);
  ter.w.dispose();
  return { ...s, marginAfterAccMin: mn, stepsToNegative: steps };
}

/** Feet half over a 1 m ledge: the ledge edge at `edgeZ` (character at z = 0, facing the edge). */
export async function ledgeHalfOver(edgeZ = 0.07): Promise<TerrainSummary> {
  const ter = await T.ledge(edgeZ);
  const c = ter.w.spawnCharacter({ position: [0, 1.004, 0], heading: 0 });
  const r = T.run(ter.w, c, ter, 1.0);
  const s = empty(`ledge: soles ${(((0.2 - edgeZ) / 0.26) * 100).toFixed(0)}% over the edge`);
  evalWindow(s, r, 5, r.length, { heading: 0, supportY: () => 1, edgeZ });
  s.finalPosture = r[r.length - 1]!.posture;
  ter.w.dispose();
  return s;
}

/** Limp character pushed off a 1 m ledge (falls forward, head first). */
export async function ledgeFall(J = 40): Promise<TerrainSummary> {
  const ter = await T.ledge(0);
  const c = ter.w.spawnCharacter({ position: [0, 1.004, -0.35], heading: 0 });
  const pre = T.run(ter.w, c, ter, 0.33);
  T.startLimp(c, 0.2);
  pushChest(c, 0, 1, J);
  const r = pre.concat(T.run(ter.w, c, ter, 2.5));
  const s = empty(`ledge 1 m: pushed off (${J} N·s, limp)`);
  evalFall(s, r, pre.length, [0, 1], c);
  const air = r.filter((x) => x.airborne).length;
  s.notes.push(`airborne frames during the fall: ${air}`);
  ter.w.dispose();
  return s;
}

/** Standing on a height field with ±4 cm bumps (0.8 m wavelength). */
export async function bumpsStanding(): Promise<TerrainSummary> {
  const ter = await T.bumps();
  const c = T.spawnOn(ter.w, ter.surface, 0.1, 0.13, 0.3);
  const r = T.run(ter.w, c, ter, 1.0);
  const s = empty('height field ±4 cm bumps');
  evalWindow(s, r, Math.round(0.15 / DT), r.length, { heading: 0.3 });
  s.notes.push('analytic surface vs the triangulated field (10 cm cells): up to ~3 mm apart; the sole spans a curved surface, so contact normals differ from the normal at the sole centre');
  s.finalPosture = r[r.length - 1]!.posture;
  s.finalTruth = r[r.length - 1]!.truth;
  ter.w.dispose();
  return s;
}

export async function allTerrain(): Promise<TerrainSummary[]> {
  const out: TerrainSummary[] = [];
  for (const deg of [10, 20]) for (const f of ['up', 'down', 'across'] as const) out.push(await slopeStanding(deg, f));
  for (const deg of [10, 20]) out.push(await slopePushed(deg));
  out.push(await stairsStanding(), await stairsFall());
  out.push(await boxUnderFoot(), await crate(), await platform('constant'), await platform('accelerating'));
  out.push(await ledgeHalfOver(0.07), await ledgeHalfOver(0.03), await ledgeFall(), await bumpsStanding());
  return out;
}

export const LYING_POSTURES = LYING;
