/**
 * Clip selection for the get-up: which clip (and mirror image) starts nearest to how the body lies, aligned to it, and
 * whether its motion has room.
 *
 *  - Library: the built-in clips (clips.ts, baked per rig by author.ts) or the host's sources, each with its mirror image.
 *  - Pose class: classify.ts (measureFeatures / classifyFeatures) on the resting body.
 *  - Alignment: the heading that best turns the clip's first pelvis rotation onto the measured one (the twist about the
 *    vertical of q_measured · q_clip⁻¹), and the origin that puts the clip's first pelvis over the measured pelvis.
 *  - Cost: residual pelvis rotation after the alignment (rad) + 0.3 · mean joint angle difference (rad, weighted) + 0.8 if
 *    the clip's start class is not the measured one; injuries add: the stepping leg is the disabled one +5 (a clip that
 *    rises on both legs, stepLeg null, too), a disabled arm that the clip leans on +0.5; a 'fit' clip for a character
 *    below FIT_VIGOUR (strength or a limb's capability) +5.
 *  - Variety (varyOrder): every clip within VARY_MARGIN of the best cost may play. One is drawn at random (seeded by the
 *    caller, so deterministic) with weight exp(-(cost - best) / VARY_TEMP), × REPEAT_WEIGHT for the clip played last time
 *    (either mirror image), × the demand weight ('tired' clips: TIRED_WEIGHT_WEAK for a weakened character, else
 *    TIRED_WEIGHT_FIT); the rest follow by the same draw, then the others by cost. The host can exclude clips by name and
 *    force them: a forced clip goes first when its cost is within FORCE_MARGIN of the best (it matches the way the body
 *    lies; a forced clip that does not is ignored, never played from a wrong start). The caller may turn the draw off
 *    (AnimatedGetUp: on ground steeper than 5 deg, where the clips were judged in cost order).
 *  - Room (sweepClip): the aligned clip sampled every sweepDt s; every part swept (sphere cast) from its previous sample
 *    and from the pelvis to it, against the world's static and prop bodies; a hit on a surface steeper than walkable
 *    (normal y < groundCos) blocks the clip at that time, with that part. The ground itself never blocks.
 */
import type { QueryFilter, QueryHit } from '../../../backend/types.js';
import { STATE_STRIDE, type Vec3 } from '../../../core/types.js';
import type { RigInfo } from '../../../rig/types.js';
import { forwardKinematics } from '../../kinematics.js';
import { angleBetween, mulInto, normalizeAt, rotateInto, slerpInto } from '../../quat.js';
import { measurePose } from '../falls/fall.js';
import { buildClip } from './author.js';
import { classifyFeatures, classifyParts, makeFeatures, measureFeatures, type GetUpPose } from './classify.js';
import { createGetUpSample, mirrorGetUpSource, type GetUpPoseSource } from './clip.js';
import { BUILTIN_CLIPS } from './clips.js';
import { partShapes } from './geom.js';
import type { GetUpPlacement } from './player.js';

const PS = 7;
const UP = Float64Array.of(0, 1, 0);

const LIBS = new WeakMap<RigInfo, GetUpPoseSource[]>();

/** The built-in clips baked for this rig, each followed by its mirror image (cached per rig). */
export function builtinLibrary(rig: RigInfo): GetUpPoseSource[] {
  let lib = LIBS.get(rig);
  if (!lib) {
    lib = [];
    for (const spec of BUILTIN_CLIPS) {
      const c = buildClip(rig, spec).clip;
      lib.push(c, mirrorGetUpSource(rig, c));
    }
    LIBS.set(rig, lib);
  }
  return lib;
}

/** A host's sources with their mirror images (mirror = false: as given). */
export function libraryOf(rig: RigInfo, sources: readonly GetUpPoseSource[], mirror = true): GetUpPoseSource[] {
  const out: GetUpPoseSource[] = [];
  for (const s of sources) { out.push(s); if (mirror) out.push(mirrorGetUpSource(rig, s)); }
  return out;
}

export interface GetUpCandidate {
  readonly source: GetUpPoseSource;
  readonly cost: number;
  readonly yaw: number;
  readonly ox: number;
  readonly oz: number;
  readonly rootErr: number;
  readonly jointErr: number;
}

export interface SelectOptions {
  /** -1 none, 0 left, 1 right. */
  disabledLeg: number;
  disabledArm: number;
  /** The weakest of strength and the four limb capabilities, 0..1 (default 1: healthy). */
  vigour?: number;
}

/** Below this vigour a 'fit' clip is ranked out; at or above it a 'tired' clip is less likely. */
export const FIT_VIGOUR = 0.9;
export const VARY_MARGIN = 0.3;
export const VARY_TEMP = 0.15;
export const REPEAT_WEIGHT = 0.25;
export const TIRED_WEIGHT_WEAK = 3;
export const TIRED_WEIGHT_FIT = 0.5;
export const FORCE_MARGIN = 0.6;

export interface VarietyOptions {
  /** Any 32-bit integer; the same seed and ranking give the same order. */
  seed: number;
  /** Name of the clip played last time ('' = none; a mirror image counts as the same clip). */
  last: string;
  vigour: number;
  /** Clip names to play first when they fit (an authored name covers its mirror image too: 'supineSit' = 'supineSit~m'). */
  force?: readonly string[];
  /** Clip names never to play (same naming). */
  exclude?: readonly string[];
  /** False: no draw, the cost order (force and exclude still apply). Default true. */
  draw?: boolean;
}

/** An authored clip's name for a source (its mirror image's '~m' dropped). */
export const baseClipName = (name: string): string => (name.endsWith('~m') ? name.slice(0, -2) : name);
const named = (list: readonly string[] | undefined, name: string): boolean => !!list && (list.includes(name) || list.includes(baseClipName(name)));

/** mulberry32: a small deterministic PRNG in [0, 1). */
function rng(seed: number): () => number {
  let a = seed >>> 0;
  return () => {
    a = (a + 0x6d2b79f5) >>> 0;
    let t = a;
    t = Math.imul(t ^ (t >>> 15), t | 1);
    t ^= t + Math.imul(t ^ (t >>> 7), t | 61);
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}

/**
 * The order in which to try the ranked candidates (see the file comment): forced ones that fit, then the varied draw
 * among those near the best, then the rest by cost; excluded ones dropped. `ranked` is rank()'s output (best first).
 * Each entry keeps its index in `ranked` (the cost rank). Allocates (once per attempt).
 */
export function varyOrder(ranked: readonly GetUpCandidate[], opt: VarietyOptions): { cand: GetUpCandidate; costRank: number; how: 'forced' | 'drawn' | 'next' }[] {
  const out: { cand: GetUpCandidate; costRank: number; how: 'forced' | 'drawn' | 'next' }[] = [];
  const pool = ranked.map((cand, costRank) => ({ cand, costRank })).filter((e) => !named(opt.exclude, e.cand.source.name));
  if (pool.length === 0) return out;
  const best = pool[0]!.cand.cost;
  const used = new Set<number>();
  for (const e of pool) {
    if (named(opt.force, e.cand.source.name) && e.cand.cost <= best + FORCE_MARGIN) { out.push({ ...e, how: 'forced' }); used.add(e.costRank); }
  }
  const near = opt.draw === false ? [] : pool.filter((e) => !used.has(e.costRank) && e.cand.cost <= best + VARY_MARGIN);
  const w = near.map((e) => {
    let x = Math.exp(-(e.cand.cost - best) / VARY_TEMP);
    if (opt.last && baseClipName(e.cand.source.name) === baseClipName(opt.last)) x *= REPEAT_WEIGHT;
    if (e.cand.source.demand === 'tired') x *= opt.vigour < FIT_VIGOUR ? TIRED_WEIGHT_WEAK : TIRED_WEIGHT_FIT;
    return x;
  });
  const r = rng(opt.seed);
  while (near.length > 0) {
    let sum = 0;
    for (const x of w) sum += x;
    let u = r() * sum, k = 0;
    while (k < near.length - 1 && u >= w[k]!) { u -= w[k]!; k++; }
    out.push({ ...near[k]!, how: 'drawn' });
    used.add(near[k]!.costRank);
    near.splice(k, 1); w.splice(k, 1);
  }
  for (const e of pool) if (!used.has(e.costRank)) out.push({ ...e, how: 'next' });
  return out;
}

/** Joint weights for the start-pose distance (by name prefix). */
function jointWeight(name: string): number {
  if (name.startsWith('hip') || name.startsWith('knee')) return 1;
  if (name.startsWith('shoulder') || name.startsWith('elbow')) return 0.7;
  if (name === 'lumbar' || name === 'thoracic') return 1;
  if (name.startsWith('lumbar') || name.startsWith('thoracic')) return 0;
  if (name.startsWith('neck') || name.startsWith('head')) return 0.2;
  return 0.1;
}

export class GetUpSelector {
  readonly rig: RigInfo;
  readonly classify = makeFeatures();
  private readonly parts: ReturnType<typeof classifyParts>;
  private readonly mPose: Float32Array;
  private readonly smp: ReturnType<typeof createGetUpSample>;
  private readonly wts: Float64Array;
  private readonly q = new Float64Array(12);
  /** Class of the last rank() call. */
  pose: GetUpPose = 'other';

  constructor(rig: RigInfo) {
    this.rig = rig;
    this.parts = classifyParts(rig);
    this.mPose = new Float32Array(4 * rig.jointCount);
    this.smp = createGetUpSample(rig);
    this.wts = Float64Array.from(rig.jointNames.map(jointWeight));
  }

  /** Classify the body (states: STATE_STRIDE) and rank the library's clips; best first. */
  rank(states: Float32Array, force: ArrayLike<number> | undefined, groundY: number, lib: readonly GetUpPoseSource[], opt: SelectOptions): GetUpCandidate[] {
    const rig = this.rig;
    measureFeatures(this.parts, rig.partRestRotation, states, force, groundY, this.classify);
    this.pose = classifyFeatures(this.classify, this.parts.heightScale ?? 1);
    measurePose(rig, states, this.mPose);
    const ps = STATE_STRIDE * rig.pelvis, q = this.q;
    for (let k = 0; k < 4; k++) q[k] = states[ps + 3 + k]!;
    normalizeAt(q, 0);
    const out: GetUpCandidate[] = [];
    for (const src of lib) {
      src.sample(0, this.smp);
      // twist about Y of q_meas · q_clip⁻¹
      const r = this.smp.rootRotation;
      q[4] = -r[0]!; q[5] = -r[1]!; q[6] = -r[2]!; q[7] = r[3]!;
      mulInto(q, 8, q, 0, q, 4);
      const yaw = 2 * Math.atan2(q[9]!, q[11]!);
      // residual: angle between q_meas and Ry(yaw)·q_clip
      q[4] = 0; q[5] = Math.sin(0.5 * yaw); q[6] = 0; q[7] = Math.cos(0.5 * yaw);
      mulInto(q, 8, q, 4, r, 0);
      const rootErr = angleBetween(q, 0, q, 8);
      let jw = 0, js = 0;
      for (let j = 0; j < rig.jointCount; j++) {
        const w = this.wts[j]!;
        if (w === 0) continue;
        js += w * angleBetween(this.mPose, 4 * j, this.smp.pose, 4 * j);
        jw += w;
      }
      const jointErr = jw > 0 ? js / jw : 0;
      let cost = rootErr + 0.3 * jointErr + (src.startPose === this.pose ? 0 : 0.8);
      if (opt.disabledLeg >= 0 && (src.stepLeg === null || src.stepLeg === (opt.disabledLeg === 0 ? 'l' : 'r'))) cost += 5;
      if (src.demand === 'fit' && (opt.vigour ?? 1) < FIT_VIGOUR) cost += 5;
      if (opt.disabledArm >= 0 && (src.supportArm === 'both' || src.supportArm === (opt.disabledArm === 0 ? 'l' : 'r'))) cost += 0.5;
      // origin: the clip's first pelvis over the measured pelvis
      const cp = this.smp.rootPosition, c = Math.cos(yaw), s = Math.sin(yaw);
      const wx = c * cp[0]! + s * cp[2]!, wz = -s * cp[0]! + c * cp[2]!;
      out.push({ source: src, cost, yaw, ox: states[ps]! - wx, oz: states[ps + 2]! - wz, rootErr, jointErr });
    }
    out.sort((a, b) => a.cost - b.cost);
    return out;
  }
}

export interface SweepResult {
  blocked: boolean;
  time: number;
  part: string;
}

/**
 * Sweep an aligned clip through the world (see the file comment). `placement` gives the alignment and ground plane.
 * Allocates a little (called once per get-up attempt and candidate).
 */
export function sweepClip(
  rig: RigInfo, cast: {
    sphereCast(origin: Vec3, radius: number, direction: Vec3, maxDistance: number, filter: QueryFilter | null, out: QueryHit): boolean;
    raycast(origin: Vec3, direction: Vec3, maxDistance: number, filter: QueryFilter | null, out: QueryHit): boolean;
  },
  pl: GetUpPlacement, groundCos = 0.6, sweepDt = 0.1,
): SweepResult {
  const P = rig.partCount, src = pl.source, sh = partShapes(rig);
  const smp = createGetUpSample(rig);
  const st = new Float64Array(PS * P), prev = new Float64Array(PS * P);
  const pos = new Float64Array(3), rot = new Float64Array(4), yawQ = Float64Array.of(0, Math.sin(0.5 * pl.yaw), 0, Math.cos(0.5 * pl.yaw));
  const n = pl.normal, tilt = new Float64Array(8), tv = new Float64Array(6);
  const w = 1 + n[1]!;
  if (w < 1e-6) tilt.set([1, 0, 0, 0]); else { tilt[0] = n[2]!; tilt[1] = 0; tilt[2] = -n[0]!; tilt[3] = w; normalizeAt(tilt, 0); }
  const filter: QueryFilter = { layers: ['world', 'prop'] };
  const hit: QueryHit = { body: -1, userData: -1, distance: 0, point: [0, 0, 0], normal: [0, 1, 0] };
  const o3: [number, number, number] = [0, 0, 0], d3: [number, number, number] = [0, 0, 0];
  const radius = (i: number): number => {
    const k = sh.kind[i]!, d = 3 * i;
    const r = k === 0 ? Math.min(sh.dims[d]!, sh.dims[d + 1]!, sh.dims[d + 2]!) : sh.dims[d + (k === 1 ? 1 : 0)]!;
    return Math.max(0.02, 0.8 * r);
  };
  const planeY = (x: number, z: number): number => pl.groundY - (n[0]! * (x - pl.ox) + n[2]! * (z - pl.oz)) / Math.max(0.2, n[1]!);
  // an end point is kept r + 1 cm above walkable ground under it (a ray from 0.25 m above, 0.6 m down): the clip's feet are
  // placed on the real ground at play time, not on the plane (on a slope the plane cuts into the uphill side)
  const ray: [number, number, number] = [0, 0, 0], down: [number, number, number] = [0, -1, 0];
  const above = (x: number, y: number, z: number, r: number): number => {
    ray[0] = x; ray[1] = y + 0.25; ray[2] = z;
    if (cast.raycast(ray, down, 0.6, filter, hit) && hit.normal[1] >= groundCos) return Math.max(y, hit.point[1] + r + 0.01);
    return y;
  };
  const castSeg = (ax: number, ay: number, az: number, bx: number, by: number, bz: number, r: number): boolean => {
    ay = above(ax, ay, az, r); by = above(bx, by, bz, r);
    const dx = bx - ax, dy = by - ay, dz = bz - az, L = Math.hypot(dx, dy, dz);
    if (L < 1e-4) return false;
    o3[0] = ax; o3[1] = ay; o3[2] = az; d3[0] = dx / L; d3[1] = dy / L; d3[2] = dz / L;
    if (!cast.sphereCast(o3, r, d3, L, filter, hit)) return false;
    return hit.normal[1] < groundCos;
  };
  const end = Math.min(src.duration, pl.holdAt);
  let first = true;
  for (let t = 0; ; t = Math.min(end, t + sweepDt)) {
    src.sample(t, smp);
    mulInto(rot, 0, yawQ, 0, smp.rootRotation, 0);
    rotateInto(tv, 0, smp.rootRotation, 0, UP, 0);
    const lie = Math.max(0, Math.min(1, (0.8 - tv[1]!) / 0.5));
    tilt[4] = 0; tilt[5] = 0; tilt[6] = 0; tilt[7] = 1;
    slerpInto(tilt, 4, tilt, 4, tilt, 0, lie);
    mulInto(rot, 0, tilt, 4, rot, 0);
    tv[0] = smp.rootPosition[0]!; tv[1] = 0; tv[2] = smp.rootPosition[2]!;
    rotateInto(tv, 3, yawQ, 0, tv, 0);
    const gx = pl.ox + tv[3]!, gz = pl.oz + tv[5]!;
    tv[0] = 0; tv[1] = smp.rootPosition[1]!; tv[2] = 0;
    rotateInto(tv, 3, tilt, 4, tv, 0);
    pos[0] = gx + tv[3]!; pos[1] = planeY(gx, gz) + tv[4]!; pos[2] = gz + tv[5]!;
    forwardKinematics(rig, smp.pose, pos, rot, st, PS);
    const pl0 = PS * rig.pelvis;
    for (let i = 0; i < P; i++) {
      const o = PS * i, r = radius(i);
      // from the pelvis (lifted a little off the ground) to the part: nothing solid in between
      if (i !== rig.pelvis && castSeg(st[pl0]!, st[pl0 + 1]! + 0.05, st[pl0 + 2]!, st[o]!, st[o + 1]!, st[o + 2]!, 0.03)) {
        return { blocked: true, time: t, part: rig.partNames[i] ?? String(i) };
      }
      if (!first && castSeg(prev[o]!, prev[o + 1]!, prev[o + 2]!, st[o]!, st[o + 1]!, st[o + 2]!, r)) {
        return { blocked: true, time: t, part: rig.partNames[i] ?? String(i) };
      }
    }
    prev.set(st);
    first = false;
    if (t >= end) break;
  }
  return { blocked: false, time: Number.NaN, part: '' };
}
