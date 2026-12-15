/**
 * Authoring of the built-in get-up clips: timed key poses (clips.ts) → solved keys → dense baked frames (KeyframeClip).
 *
 * A key gives the pelvis (clip-frame x, z and a rotation [yaw, pitch, twist] in degrees, q = Ry(yaw)·Rx(pitch)·Ry(twist):
 * pitch +90 lies face down with the head toward +Z, twist turns the body about its own long axis), joint angles
 * (anatomical degrees, falls/poses.ts convention; spine angles on the leader joints), the contacts that bear weight
 * from this key to the next, and IK targets for planted hands and feet (clip-frame x, z on the ground, or 'hold': where
 * it was at the previous key). Solving a key:
 *   1. joint angles (clamped into the limits), pelvis rotation;
 *   2. `anchor`: the pelvis x, z shifted so that the named contact (a knee, a foot, a hand) is where it was at the previous
 *      key (a knee that stays down does not slide between keys);
 *   3. pelvis height: `y`, or 'auto' = the lowest point of the body (the IK limbs left out) on y = 0;
 *   4. IK: feet (analytic leg IK, sole on y = 0, flat, yaw = footYaw or the pelvis yaw), hands (arm solver, palm down,
 *      the hand's lowest point on y = 0, the arm kept out of the body).
 * Baking (30 frames/s): pelvis position and every rotation by cubic Hermite (Catmull-Rom tangents, zero at the first and
 * last key and at keys marked `still`), joints clamped into their limits, then every frame the planted hands and feet of the
 * segment are solved again onto their key's targets (so they do not slide between keys), and any part below y = 0 lifts
 * the pelvis (reported in the stats; the clips are authored so that this is ~0).
 */
import type { PoseArray, RigInfo } from '../../../rig/types.js';
import { writeJointDofs } from '../../anatomy.js';
import { ArmSolver, ARM_DOFS } from '../../ik/armSolver.js';
import { createLegIk, type LegIk } from '../../ik/leg.js';
import { forwardKinematics, jointWorldPosition } from '../../kinematics.js';
import { clampPoseToLimits } from '../../pose.js';
import { mulInto, normalizeAt, rotateInto } from '../../quat.js';
import type { GetUpPose } from './classify.js';
import { CONTACT_FOOT_L, CONTACT_FOOT_R, CONTACT_HAND_L, CONTACT_HAND_R, CONTACT_KNEE_L, CONTACT_KNEE_R, CONTACT_NAMES, KeyframeClip, type BakedFrames, type ContactName, type GetUpDemand, type GetUpStageMark } from './clip.js';
import { bodyCom, partLowestY, partShapes } from './geom.js';

/** Debug printing (GU_DEBUG=1 under node). Guarded: there is no `process` in a browser. */
const GU_DEBUG = typeof process !== 'undefined' && !!process.env?.GU_DEBUG;

export type Dofs = readonly [number, number?, number?];

/**
 * Rig dimensions the built-in clips are authored against (rest pose, metres, measured by FK of the rig; see rigDims).
 * Clip values that depend on the body's proportions (hand and foot targets, stance width, standing height) are written as
 * functions of these (`Rel<T>`), so a clip re-bakes correctly on a rig with other proportions (e.g. narrower shoulders).
 */
export interface RigDims {
  /** Shoulder joint centre: lateral offset from the midline; height above the pelvis COM. */
  readonly shoulderX: number;
  readonly shoulderUp: number;
  /** Hip joint centre: lateral offset; depth below the pelvis COM. */
  readonly hipX: number;
  readonly hipDown: number;
  /** Hip → knee, knee → ankle, ankle above the sole (rest). */
  readonly thigh: number;
  readonly shin: number;
  readonly ankleY: number;
  /** Shoulder → elbow, elbow → hand COM. */
  readonly upperArm: number;
  readonly forearm: number;
  /** Pelvis COM height when standing at rest. */
  readonly standY: number;
}

/** A value given directly or as a function of the rig's dimensions. */
export type Rel<T> = T | ((d: RigDims) => T);

const DIMS = new WeakMap<RigInfo, RigDims>();

/** The rig's dimensions (rest-pose FK; cached per rig). */
export function rigDims(rig: RigInfo): RigDims {
  let d = DIMS.get(rig);
  if (d) return d;
  const st = new Float64Array(PS * rig.partCount), pose = new Float32Array(4 * rig.jointCount);
  for (let j = 0; j < rig.jointCount; j++) pose[4 * j + 3] = 1;
  const rp = rig.partRestPosition, pl = rig.pelvis;
  forwardKinematics(rig, pose, [rp[3 * pl]!, rp[3 * pl + 1]!, rp[3 * pl + 2]!], [0, 0, 0, 1], st, PS);
  const jp = (n: string): Float64Array => jointWorldPosition(rig, st, rig.jointIndex(n), new Float64Array(3), PS);
  const sh = jp('shoulder_l'), el = jp('elbow_l'), hip = jp('hip_l'), kn = jp('knee_l'), an = jp('ankle_l');
  const hand = rig.partIndex('hand_l'), foot = rig.partIndex('foot_l');
  const py = st[PS * pl + 1]!;
  const footHy = (rig.def.parts[foot]!.shape as { halfExtents?: readonly number[] }).halfExtents?.[1] ?? 0.035;
  const sole = st[PS * foot + 1]! - footHy;
  d = {
    shoulderX: sh[0]!, shoulderUp: sh[1]! - py, hipX: hip[0]!, hipDown: py - hip[1]!,
    thigh: Math.hypot(hip[0]! - kn[0]!, hip[1]! - kn[1]!, hip[2]! - kn[2]!), shin: Math.hypot(kn[0]! - an[0]!, kn[1]! - an[1]!, kn[2]! - an[2]!),
    ankleY: an[1]! - sole,
    upperArm: Math.hypot(sh[0]! - el[0]!, sh[1]! - el[1]!, sh[2]! - el[2]!),
    forearm: Math.hypot(el[0]! - st[PS * hand]!, el[1]! - st[PS * hand + 1]!, el[2]! - st[PS * hand + 2]!),
    standY: py - sole,
  };
  DIMS.set(rig, d);
  return d;
}

function rel<T>(v: Rel<T>, d: RigDims): T {
  return typeof v === 'function' ? (v as (d: RigDims) => T)(d) : v;
}
export type PoseSpec = Readonly<Record<string, Dofs>>;
/** [x, z] or [x, z, yawDeg] or [x, z, yawDeg, heelLiftDeg] (then x, z = the sole's front edge), or 'hold'. */
export type IkTarget = readonly [number, number] | readonly [number, number, number] | readonly [number, number, number, number] | 'hold';

export interface KeySpec {
  readonly t: number;
  readonly stage?: string;
  /** Pelvis clip-frame x (left), z (forward), m. */
  readonly at: Rel<readonly [number, number]>;
  /** Pelvis rotation [yaw, pitch, twist, roll?] deg: q = Ry(yaw)·Rx(pitch)·Rz(roll)·Ry(twist). */
  readonly rot: readonly [number, number, number, number?];
  /** Pelvis height (m); default auto. */
  readonly y?: Rel<number>;
  readonly pose: PoseSpec;
  readonly contacts: readonly ContactName[];
  /** Planted effector targets: [x, z] or [x, z, footYawDeg]; 'hold' = the previous key's. */
  readonly ik?: Partial<Record<'handL' | 'handR' | 'footL' | 'footR', Rel<IkTarget>>>;
  readonly anchor?: ContactName;
  /** Contacts planted at this key that leave the ground during the following segment (solved at the key, free after). */
  readonly release?: readonly ContactName[];
  /** Zero velocity at this key (a pause). */
  readonly still?: boolean;
}

export interface ClipSpec {
  readonly name: string;
  readonly startPose: GetUpPose;
  readonly stepLeg: 'l' | 'r' | null;
  readonly supportArm: 'l' | 'r' | 'both' | 'none';
  readonly endsStanding?: boolean;
  /** Stage name from whose key on the body stands. */
  readonly standStage?: string;
  /** Leg IK knee direction from the authored leg pose (default: the pelvis' levelled forward direction). */
  readonly kneeFromPose?: boolean;
  /**
   * A planted hand's per-frame IK starts from the arm of the previous frame (while that hand stays planted) instead of
   * the interpolated key pose: the elbow then cannot jump between two solutions from one frame to the next when the
   * keys' arm poses are far from what the IK makes of them. When the hand lifts, the arm eases from its last planted
   * pose into the keyed one over 0.3 s.
   */
  readonly armFromPrev?: boolean;
  /** What the clip asks of the body (selection; default 'normal'). */
  readonly demand?: GetUpDemand;
  /** Steepest ground (deg) the clip is played on (selection; default any). */
  readonly maxSlope?: number;
  readonly keys: readonly KeySpec[];
}

/** Validation numbers of a built clip (all m unless noted). */
export interface ClipStats {
  /** Per key: lowest point of the body (should be ~0), highest flagged contact above the ground, COM margin inside the support (< 0 outside; NaN: lying / no polygon). */
  readonly keyLowest: number[];
  readonly keyContactHeight: number[];
  readonly keyComMargin: number[];
  readonly keyLowestPart: string[];
  /** Per key: contact points (x, y, z) of all six contacts and the COM (x, y, z): 21 numbers. */
  readonly keyPoints: number[][];
  /** Largest pelvis lift the bake needed to keep every part above the ground. */
  maxRaise: number;
  /** Largest frame-to-frame movement of a planted hand / foot / knee contact point (m per frame). */
  maxSlipHand: number;
  maxSlipFoot: number;
  maxSlipKnee: number;
  /** Largest IK residual of a planted effector in the bake. */
  maxIkError: number;
  /** Largest joint clamp of the interpolated pose (rad). */
  maxClamp: number;
}

export interface BuiltClip {
  readonly clip: KeyframeClip;
  readonly stats: ClipStats;
  /** Solved keys (pose, pelvis pos, rot) for tools. */
  readonly keys: readonly { pose: Float32Array; pos: Float64Array; rot: Float64Array; t: number; contacts: readonly ContactName[] }[];
}

const DEG = Math.PI / 180;
const RATE = 30;
/** Target height of the hand's centre of mass on the floor before the lowest-point correction (m). */
const HAND_Y = 0.04;
const PS = 7;
const DOWN = Float64Array.of(0, -1, 0);

/** q = Ry(yaw)·Rx(pitch)·Rz(roll)·Ry(twist), degrees. */
export function eulerYPT(yaw: number, pitch: number, twist: number, out: Float64Array, o = 0, roll = 0): void {
  const a = Float64Array.of(0, Math.sin(0.5 * yaw * DEG), 0, Math.cos(0.5 * yaw * DEG));
  const b = Float64Array.of(Math.sin(0.5 * pitch * DEG), 0, 0, Math.cos(0.5 * pitch * DEG));
  const r = Float64Array.of(0, 0, Math.sin(0.5 * roll * DEG), Math.cos(0.5 * roll * DEG));
  const c = Float64Array.of(0, Math.sin(0.5 * twist * DEG), 0, Math.cos(0.5 * twist * DEG));
  const t = new Float64Array(4);
  mulInto(t, 0, a, 0, b, 0);
  mulInto(t, 0, t, 0, r, 0);
  mulInto(out, o, t, 0, c, 0);
  normalizeAt(out, o);
}

interface Solved {
  pose: Float32Array;
  pos: Float64Array;
  rot: Float64Array;
  /** achieved effector points: hand COM L, R; sole L, R (3 each); foot rotations L, R (4 each) */
  eff: Float64Array;
  footQ: Float64Array;
  ikMask: number; // bit 0 handL, 1 handR, 2 footL, 3 footR
}

class Builder {
  readonly rig: RigInfo;
  readonly st: Float64Array;
  readonly arms: [ArmSolver, ArmSolver];
  readonly legs: [LegIk, LegIk];
  readonly q = new Float64Array(ARM_DOFS);
  readonly qRef = new Float64Array(ARM_DOFS);
  readonly qW = new Float64Array(ARM_DOFS).fill(0.02);
  readonly armParts: [Set<number>, Set<number>];
  readonly legParts: [Set<number>, Set<number>];
  readonly kneeJ: [number, number];
  readonly ankleJ: [number, number];
  readonly handP: [number, number];
  readonly footP: [number, number];
  readonly shinP: [number, number];
  readonly foreP: [number, number];
  readonly v3 = new Float64Array(3);

  constructor(rig: RigInfo) {
    this.rig = rig;
    this.st = new Float64Array(PS * rig.partCount);
    this.arms = [new ArmSolver(rig, 'left'), new ArmSolver(rig, 'right')];
    for (const a of this.arms) { a.allowPart = -1; a.margin = 0.01; }
    this.legs = [createLegIk(rig, 'l'), createLegIk(rig, 'r')];
    const pi = (n: string): number => rig.partIndex(n);
    this.armParts = [new Set([pi('upperarm_l'), pi('forearm_l'), pi('hand_l')]), new Set([pi('upperarm_r'), pi('forearm_r'), pi('hand_r')])];
    this.legParts = [new Set([pi('thigh_l'), pi('shin_l'), pi('foot_l')]), new Set([pi('thigh_r'), pi('shin_r'), pi('foot_r')])];
    this.kneeJ = [rig.jointIndex('knee_l'), rig.jointIndex('knee_r')];
    this.ankleJ = [rig.jointIndex('ankle_l'), rig.jointIndex('ankle_r')];
    this.handP = [pi('hand_l'), pi('hand_r')];
    this.footP = [pi('foot_l'), pi('foot_r')];
    this.shinP = [pi('shin_l'), pi('shin_r')];
    this.foreP = [pi('forearm_l'), pi('forearm_r')];
  }

  fk(pose: PoseArray, pos: ArrayLike<number>, rot: ArrayLike<number>): void {
    forwardKinematics(this.rig, pose, pos, rot, this.st, PS);
  }

  /** Ground point (x, y, z) of contact c in the current FK states. */
  contactPoint(c: number, out: Float64Array): void {
    const st = this.st;
    if (c === 0 || c === 1) { const o = PS * this.handP[c]!; out[0] = st[o]!; out[1] = st[o + 1]!; out[2] = st[o + 2]!; return; }
    if (c === 2 || c === 3) { jointWorldPosition(this.rig, st, this.kneeJ[c - 2]!, out, PS); return; }
    const o = PS * this.footP[c - 4]!;
    out[0] = st[o]!; out[1] = st[o + 1]!; out[2] = st[o + 2]!;
  }

  lowest(skip: (i: number) => boolean): number {
    let m = Infinity;
    for (let i = 0; i < this.rig.partCount; i++) {
      if (skip(i)) continue;
      const y = partLowestY(this.rig, this.st, PS, i);
      if (y < m) m = y;
    }
    return m;
  }

  /** Arm IK for side a onto target (x, z) on the floor (hand COM), palm down; refines the height so the hand's lowest point is on y = 0. */
  solveHand(a: number, pose: Float32Array, pos: Float64Array, rot: Float64Array, tx: number, tz: number, iters: number, ty0 = HAND_Y): number {
    const sv = this.arms[a]!, t = this.v3;
    let ty = ty0;
    sv.readPose(pose, this.q);
    for (let round = 0; round < 3; round++) {
      this.fk(pose, pos, rot);
      t[0] = tx; t[1] = ty; t[2] = tz;
      sv.setTarget(this.st, t, DOWN, PS);
      this.qRef.set(this.q);
      sv.solve(this.q, this.qRef, this.qW, iters);
      sv.writePose(this.q, pose);
      this.fk(pose, pos, rot);
      const low = partLowestY(this.rig, this.st, PS, this.handP[a]!);
      if (Math.abs(low) < 0.002) break;
      ty -= low;
    }
    return sv.out[0]!;
  }

  /** Knee direction from the posed leg (this.kneeFromPose) instead of the pelvis' forward direction. */
  kneeFromPose = false;
  private readonly jh = new Float64Array(3);
  private readonly jk = new Float64Array(3);
  private readonly ja = new Float64Array(3);

  solveFoot(k: number, pose: Float32Array, pos: Float64Array, rot: Float64Array, sole: ArrayLike<number>, so: number, fq: ArrayLike<number>, fo: number): number {
    const ik = this.legs[k]!;
    // the knee points along the pelvis' forward direction, levelled (a tucked or pointed foot says little about it); with
    // kneeFromPose, where the knee of the posed leg points away from the hip-ankle line (a sitter's knees point up, a
    // squatter's forward and out)
    const knee = this.v3;
    let fromPose = false;
    if (this.kneeFromPose) {
      this.fk(pose, pos, rot);
      const h = this.jh, n = this.jk, a = this.ja, rig = this.rig;
      jointWorldPosition(rig, this.st, rig.jointIndex(k === 0 ? 'hip_l' : 'hip_r'), h, PS);
      jointWorldPosition(rig, this.st, this.kneeJ[k]!, n, PS);
      jointWorldPosition(rig, this.st, this.ankleJ[k]!, a, PS);
      knee[0] = n[0]! - 0.5 * (h[0]! + a[0]!); knee[1] = n[1]! - 0.5 * (h[1]! + a[1]!); knee[2] = n[2]! - 0.5 * (h[2]! + a[2]!);
      fromPose = Math.hypot(knee[0]!, knee[1]!, knee[2]!) > 0.03;
    }
    if (!fromPose) {
      rotateInto(knee, 0, rot, 0, FWD, 0);
      knee[1] = 0;
      if (knee[0]! * knee[0]! + knee[2]! * knee[2]! < 1e-6) rotateInto(knee, 0, fq, fo, FWD, 0);
    }
    const r = ik.solve(pos, 0, rot, 0, sole, so, fq, fo, knee, 0, pose, true, 0.999);
    return r.shortfall;
  }
}

const FWD = Float64Array.of(0, 0, 1);

function writeSpec(rig: RigInfo, spec: PoseSpec, pose: Float32Array): void {
  const v = new Float64Array(3);
  for (let j = 0; j < rig.jointCount; j++) {
    const name = rig.jointNames[j]!;
    if (name === 'lumbar_upper' || name === 'thoracic_upper') { pose[4 * j] = 0; pose[4 * j + 1] = 0; pose[4 * j + 2] = 0; pose[4 * j + 3] = 1; continue; }
    const a = spec[name];
    v[0] = (a?.[0] ?? 0) * DEG; v[1] = (a?.[1] ?? 0) * DEG; v[2] = (a?.[2] ?? 0) * DEG;
    writeJointDofs(rig, pose, j, v, true);
  }
}

/** Convex-hull margin of point (px, pz) inside the polygon of pts (x, z pairs): > 0 inside (distance to the nearest edge). */
export function hullMargin(pts: number[], px: number, pz: number): number {
  const n = pts.length / 2;
  if (n < 3) {
    if (n === 2) {
      // a line: distance to the segment, negative
      const ax = pts[0]!, az = pts[1]!, bx = pts[2]!, bz = pts[3]!;
      const dx = bx - ax, dz = bz - az, L = dx * dx + dz * dz;
      const u = L > 0 ? Math.max(0, Math.min(1, ((px - ax) * dx + (pz - az) * dz) / L)) : 0;
      return -Math.hypot(px - (ax + u * dx), pz - (az + u * dz));
    }
    if (n === 1) return -Math.hypot(px - pts[0]!, pz - pts[1]!);
    return Number.NaN;
  }
  // monotone chain hull
  const idx = Array.from({ length: n }, (_, i) => i).sort((a, b) => pts[2 * a]! - pts[2 * b]! || pts[2 * a + 1]! - pts[2 * b + 1]!);
  const cross = (o: number, a: number, b: number): number => (pts[2 * a]! - pts[2 * o]!) * (pts[2 * b + 1]! - pts[2 * o + 1]!) - (pts[2 * a + 1]! - pts[2 * o + 1]!) * (pts[2 * b]! - pts[2 * o]!);
  const lower: number[] = [], upper: number[] = [];
  for (const i of idx) { while (lower.length >= 2 && cross(lower[lower.length - 2]!, lower[lower.length - 1]!, i) <= 0) lower.pop(); lower.push(i); }
  for (let k = idx.length - 1; k >= 0; k--) { const i = idx[k]!; while (upper.length >= 2 && cross(upper[upper.length - 2]!, upper[upper.length - 1]!, i) <= 0) upper.pop(); upper.push(i); }
  const hull = lower.slice(0, -1).concat(upper.slice(0, -1));
  if (hull.length < 3) return hullMargin(hull.flatMap((i) => [pts[2 * i]!, pts[2 * i + 1]!]), px, pz);
  let m = Infinity;
  for (let k = 0; k < hull.length; k++) {
    const a = hull[k]!, b = hull[(k + 1) % hull.length]!;
    const ax = pts[2 * a]!, az = pts[2 * a + 1]!, dx = pts[2 * b]! - ax, dz = pts[2 * b + 1]! - az;
    const L = Math.hypot(dx, dz) || 1;
    // counter-clockwise hull: inside is to the left of each edge
    const d = (dx * (pz - az) - dz * (px - ax)) / L;
    if (d < m) m = d;
  }
  return m;
}

const CONTACT_INDEX: Record<ContactName, number> = { handL: 0, handR: 1, kneeL: 2, kneeR: 3, footL: 4, footR: 5 };

/** Build (solve and bake) a clip for a rig. */
export function buildClip(rig: RigInfo, spec: ClipSpec): BuiltClip {
  const B = new Builder(rig);
  B.kneeFromPose = spec.kneeFromPose ?? false;
  const sh = partShapes(rig);
  const J = rig.jointCount, P = rig.partCount;
  const dims = rigDims(rig);
  const keys = spec.keys;
  if (keys.length < 2) throw new Error(`getup clip ${spec.name}: needs at least two keys`);
  for (let i = 1; i < keys.length; i++) if (!(keys[i]!.t > keys[i - 1]!.t)) throw new Error(`getup clip ${spec.name}: key times must increase`);
  const stats: ClipStats = { keyLowest: [], keyContactHeight: [], keyComMargin: [], keyLowestPart: [], keyPoints: [], maxRaise: 0, maxSlipHand: 0, maxSlipFoot: 0, maxSlipKnee: 0, maxIkError: 0, maxClamp: 0 };
  const solved: Solved[] = [];
  const pt = new Float64Array(3), com = new Float64Array(3);
  for (let ki = 0; ki < keys.length; ki++) {
    const k = keys[ki]!, prev = solved[ki - 1];
    const pose = new Float32Array(4 * J);
    writeSpec(rig, k.pose, pose);
    const rot = new Float64Array(4);
    eulerYPT(k.rot[0], k.rot[1], k.rot[2], rot, 0, k.rot[3] ?? 0);
    const at = rel(k.at, dims);
    const pos = Float64Array.of(at[0], 1, at[1]);
    const eff = new Float64Array(12), footQ = new Float64Array(8);
    // IK legs first move the feet only; the hands' IK is done after the height is known
    const ikOf = (n: 'handL' | 'handR' | 'footL' | 'footR'): IkTarget | undefined => { const v = k.ik?.[n]; return v === undefined ? undefined : rel(v, dims); };
    const handIk = [ikOf('handL'), ikOf('handR')], footIk = [ikOf('footL'), ikOf('footR')];
    let mask = 0;
    for (let a = 0; a < 2; a++) if (handIk[a] !== undefined) mask |= 1 << a;
    for (let a = 0; a < 2; a++) if (footIk[a] !== undefined) mask |= 1 << (a + 2);
    // anchor
    if (k.anchor && prev) {
      B.fk(pose, pos, rot);
      const c = CONTACT_INDEX[k.anchor];
      B.contactPoint(c, pt);
      const px = pt[0]!, pz = pt[2]!;
      B.fk(prev.pose, prev.pos, prev.rot);
      B.contactPoint(c, pt);
      pos[0] = pos[0]! + pt[0]! - px; pos[2] = pos[2]! + pt[2]! - pz;
    }
    // foot targets
    for (let a = 0; a < 2; a++) {
      const tg = footIk[a];
      if (tg === undefined) continue;
      let sx: number, sz: number, sy: number;
      if (tg === 'hold') {
        if (!prev) throw new Error(`getup clip ${spec.name}: 'hold' on the first key`);
        sx = prev.eff[6 + 3 * a]!; sy = prev.eff[7 + 3 * a]!; sz = prev.eff[8 + 3 * a]!;
        for (let c = 0; c < 4; c++) footQ[4 * a + c] = prev.footQ[4 * a + c]!;
      } else {
        sx = tg[0]; sz = tg[1];
        const yaw = tg[2] ?? k.rot[0], pitch = tg[3] ?? 0;
        eulerYPT(yaw, pitch, 0, footQ, 4 * a);
        sy = 0;
        if (pitch !== 0) {
          // (x, z) is the front edge of the sole on the ground (heel raised, toes tucked)
          const hz = sh.dims[3 * B.footP[a]! + 2]!;
          sx -= Math.sin(yaw * DEG) * Math.cos(pitch * DEG) * hz;
          sz -= Math.cos(yaw * DEG) * Math.cos(pitch * DEG) * hz;
          sy = Math.sin(pitch * DEG) * hz;
        }
      }
      eff[6 + 3 * a] = sx; eff[7 + 3 * a] = sy; eff[8 + 3 * a] = sz;
    }
    const solveFeet = (): void => {
      for (let a = 0; a < 2; a++) {
        if (footIk[a] === undefined) continue;
        const short = B.solveFoot(a, pose, pos, rot, eff, 6 + 3 * a, footQ, 4 * a);
        if (short > 0.005) stats.maxIkError = Math.max(stats.maxIkError, short);
      }
    };
    // height: explicit, or the lowest point of the posed body (the IK limbs left out: they reach the floor afterwards) on y = 0
    // (a kneeling leg — knee flagged, no IK — sets the height by its knee and shin; its foot is then turned at the ankle
    // so that it rests on the floor: toes tucked or instep down, whichever is nearer the authored angle)
    const kneeling = [k.contacts.includes('kneeL') && footIk[0] === undefined, k.contacts.includes('kneeR') && footIk[1] === undefined];
    if (k.y !== undefined) pos[1] = rel(k.y, dims);
    else {
      B.fk(pose, pos, rot);
      pos[1] = pos[1]! - B.lowest((i) => (((mask & 1) !== 0) && B.armParts[0].has(i)) || (((mask & 2) !== 0) && B.armParts[1].has(i))
        || (((mask & 4) !== 0) && B.legParts[0].has(i)) || (((mask & 8) !== 0) && B.legParts[1].has(i))
        || (kneeling[0]! && i === B.footP[0]) || (kneeling[1]! && i === B.footP[1]));
    }
    for (let a = 0; a < 2; a++) {
      if (!kneeling[a]) continue;
      const j = B.ankleJ[a]!, spec0 = (k.pose[rig.jointNames[j]!]?.[0] ?? 0);
      let best = spec0, bestCost = Infinity;
      for (let d = -70; d <= 40; d += 2) {
        B.v3[0] = d * DEG; B.v3[1] = 0; B.v3[2] = 0;
        writeJointDofs(rig, pose, j, B.v3, true);
        B.fk(pose, pos, rot);
        const low = partLowestY(rig, B.st, PS, B.footP[a]!);
        // resting on the floor (within 5 mm), nearest the authored angle
        const cost = (low < -0.002 ? 100 + (-low) * 100 : low > 0.005 ? 10 + low : 0) + Math.abs(d - spec0) * 0.001;
        if (cost < bestCost) { bestCost = cost; best = d; }
      }
      B.v3[0] = best * DEG; B.v3[1] = 0; B.v3[2] = 0;
      writeJointDofs(rig, pose, j, B.v3, true);
    }
    solveFeet();
    // hands
    for (let a = 0; a < 2; a++) {
      const tg = handIk[a];
      if (tg === undefined) continue;
      let hx: number, hz: number, hy = HAND_Y;
      if (tg === 'hold') {
        if (!prev) throw new Error(`getup clip ${spec.name}: 'hold' on the first key`);
        hx = prev.eff[3 * a]!; hz = prev.eff[3 * a + 2]!; hy = prev.eff[3 * a + 1]!;
      } else { hx = tg[0]; hz = tg[1]; }
      const err = B.solveHand(a, pose, pos, rot, hx, hz, 40, hy);
      if (GU_DEBUG) console.log(`  key ${ki} hand ${a} target (${hx.toFixed(2)}, ${hz.toFixed(2)}) err ${err.toFixed(3)} pen ${B.arms[a]!.out[1]!.toFixed(3)} pelvis (${pos[0]!.toFixed(2)}, ${pos[1]!.toFixed(2)}, ${pos[2]!.toFixed(2)})`);
      stats.maxIkError = Math.max(stats.maxIkError, err);
      B.fk(pose, pos, rot);
      const o = PS * B.handP[a]!;
      eff[3 * a] = B.st[o]!; eff[3 * a + 1] = B.st[o + 1]!; eff[3 * a + 2] = B.st[o + 2]!;
    }
    // record achieved effectors of non-IK limbs too (for a later 'hold')
    B.fk(pose, pos, rot);
    for (let a = 0; a < 2; a++) {
      if (handIk[a] === undefined) { const o = PS * B.handP[a]!; eff[3 * a] = B.st[o]!; eff[3 * a + 1] = B.st[o + 1]!; eff[3 * a + 2] = B.st[o + 2]!; }
      if (footIk[a] === undefined) {
        const o = PS * B.footP[a]!;
        // sole centre
        const hy = (rig.def.parts[B.footP[a]!]!.shape as { halfExtents?: readonly number[] }).halfExtents?.[1] ?? 0.035;
        const d = Float64Array.of(0, -hy, 0);
        rotateInto(d, 0, B.st, o + 3, d, 0);
        eff[6 + 3 * a] = B.st[o]! + d[0]!; eff[7 + 3 * a] = B.st[o + 1]! + d[1]!; eff[8 + 3 * a] = B.st[o + 2]! + d[2]!;
        for (let c = 0; c < 4; c++) footQ[4 * a + c] = B.st[o + 3 + c]!;
      }
    }
    // validation
    stats.keyLowest.push(B.lowest(() => false));
    {
      let lp = -1, ly = Infinity;
      for (let i = 0; i < P; i++) { const y = partLowestY(rig, B.st, PS, i); if (y < ly) { ly = y; lp = i; } }
      stats.keyLowestPart.push(rig.partNames[lp] ?? '?');
    }
    let ch = 0;
    const sup: number[] = [];
    for (const cn of k.contacts) {
      const c = CONTACT_INDEX[cn];
      B.contactPoint(c, pt);
      const part = c < 2 ? B.handP[c]! : c < 4 ? rig.partIndex(c === 2 ? 'shin_l' : 'shin_r') : B.footP[c - 4]!;
      ch = Math.max(ch, partLowestY(rig, B.st, PS, part));
      if (c >= 4) {
        // a foot supports over its sole: the four bottom corners
        const o = PS * part, hx = sh.dims[3 * part]!, hz = sh.dims[3 * part + 2]!;
        for (let m = 0; m < 4; m++) {
          const d = Float64Array.of((m & 1 ? 1 : -1) * hx, 0, (m & 2 ? 1 : -1) * hz);
          rotateInto(d, 0, B.st, o + 3, d, 0);
          sup.push(B.st[o]! + d[0]!, B.st[o + 2]! + d[2]!);
        }
      } else sup.push(pt[0]!, pt[2]!);
    }
    // trunk on the ground counts as support (lying): margin NaN
    let lying = false;
    for (let i = 0; i < P; i++) {
      const r = rig.partRegion[i];
      if ((r === 'pelvis' || r === 'spine') && partLowestY(rig, B.st, PS, i) < 0.06) lying = true;
    }
    stats.keyContactHeight.push(ch);
    bodyCom(rig, B.st, PS, com);
    {
      const kp: number[] = [];
      for (let c = 0; c < 6; c++) { B.contactPoint(c, pt); kp.push(pt[0]!, pt[1]!, pt[2]!); }
      kp.push(com[0]!, com[1]!, com[2]!);
      stats.keyPoints.push(kp);
    }
    stats.keyComMargin.push(lying ? Number.NaN : hullMargin(sup, com[0]!, com[2]!));
    solved.push({ pose, pos, rot, eff, footQ, ikMask: mask });
  }

  // ---------------- bake ----------------
  const T = keys[keys.length - 1]!.t;
  const N = Math.round(T * RATE) + 1;
  const frames: BakedFrames = {
    rate: RATE, count: N, pose: new Float32Array(N * 4 * J), rootPosition: new Float64Array(3 * N), rootRotation: new Float64Array(4 * N),
    contact: new Float32Array(6 * N), stage: new Int16Array(N),
  };
  const K = keys.length;
  // aligned quaternion key tracks: root (index J) and joints 0..J-1
  const tracks: Float64Array[] = [];
  for (let j = 0; j <= J; j++) {
    const tr = new Float64Array(4 * K);
    for (let i = 0; i < K; i++) {
      const src = j < J ? solved[i]!.pose : solved[i]!.rot, o = j < J ? 4 * j : 0;
      let s = 1;
      if (i > 0) {
        const d = tr[4 * (i - 1)]! * src[o]! + tr[4 * (i - 1) + 1]! * src[o + 1]! + tr[4 * (i - 1) + 2]! * src[o + 2]! + tr[4 * (i - 1) + 3]! * src[o + 3]!;
        if (d < 0) s = -1;
      }
      for (let c = 0; c < 4; c++) tr[4 * i + c] = s * src[o + c]!;
    }
    tracks.push(tr);
  }
  const posTrack = new Float64Array(3 * K);
  for (let i = 0; i < K; i++) for (let c = 0; c < 3; c++) posTrack[3 * i + c] = solved[i]!.pos[c]!;
  const tangent = (tr: Float64Array, dim: number, i: number, c: number): number => {
    if (i === 0 || i === K - 1 || keys[i]!.still) return 0;
    return (tr[dim * (i + 1) + c]! - tr[dim * (i - 1) + c]!) / (keys[i + 1]!.t - keys[i - 1]!.t);
  };
  const herm = (tr: Float64Array, dim: number, i: number, c: number, u: number, dt: number): number => {
    const u2 = u * u, u3 = u2 * u;
    return (2 * u3 - 3 * u2 + 1) * tr[dim * i + c]! + (u3 - 2 * u2 + u) * dt * tangent(tr, dim, i, c)
      + (-2 * u3 + 3 * u2) * tr[dim * (i + 1) + c]! + (u3 - u2) * dt * tangent(tr, dim, i + 1, c);
  };
  const stageNames: GetUpStageMark[] = [];
  const stageOfKey: number[] = [];
  for (const k of keys) {
    if (k.stage) stageNames.push({ name: k.stage, time: k.t });
    stageOfKey.push(stageNames.length - 1);
  }
  const pose = new Float32Array(4 * J), pos = new Float64Array(3), rot = new Float64Array(4);
  const prevPts = new Float64Array(18).fill(Number.NaN);
  const liftP = new Float64Array(3), liftQ = new Float64Array(4);
  const prevSeg = new Int32Array(6).fill(-1);
  const armJ = [0, 1].map((a) => ['clavicle', 'shoulder', 'elbow', 'wrist'].map((n) => rig.jointIndex(`${n}_${a === 0 ? 'l' : 'r'}`)));
  const prevArm = new Float32Array(2 * 16), prevArmOn = [false, false], armFade = [0, 0];
  const armFromPrev = spec.armFromPrev ?? false;
  for (let f = 0; f < N; f++) {
    const t = Math.min(T, f / RATE);
    let i = 0;
    while (i < K - 2 && t >= keys[i + 1]!.t) i++;
    const dt = keys[i + 1]!.t - keys[i]!.t;
    const u = Math.max(0, Math.min(1, (t - keys[i]!.t) / dt));
    const seg = u >= 1 && i + 1 === K - 1 ? K - 1 : i;
    for (let c = 0; c < 3; c++) pos[c] = herm(posTrack, 3, i, c, u, dt);
    for (let j = 0; j <= J; j++) {
      const tr = tracks[j]!, out = j < J ? pose : rot, o = j < J ? 4 * j : 0;
      for (let c = 0; c < 4; c++) out[o + c] = herm(tr, 4, i, c, u, dt);
      normalizeAt(out, o);
    }
    const clamp = clampPoseToLimits(rig, pose);
    if (clamp > stats.maxClamp) stats.maxClamp = clamp;
    const ks = solved[seg]!, kspec = keys[seg]!;
    const flags = kspec.release ? kspec.contacts.filter((c) => !kspec.release!.includes(c)) : kspec.contacts;
    const solveIk = (): void => {
      for (let a = 0; a < 2; a++) {
        if ((ks.ikMask & (4 << a)) !== 0 && flags.includes(a === 0 ? 'footL' : 'footR')) {
          const short = B.solveFoot(a, pose, pos, rot, ks.eff, 6 + 3 * a, ks.footQ, 4 * a);
          if (GU_DEBUG && short > 0.02) console.log(`  bake f${f} seg ${seg} foot ${a} short ${short.toFixed(3)}`);
          if (short > 0.005) stats.maxIkError = Math.max(stats.maxIkError, short);
        }
        if ((ks.ikMask & (1 << a)) !== 0 && flags.includes(a === 0 ? 'handL' : 'handR')) {
          if (armFromPrev && prevArmOn[a]) for (let q = 0; q < 4; q++) for (let c = 0; c < 4; c++) pose[4 * armJ[a]![q]! + c] = prevArm[16 * a + 4 * q + c]!;
          const err = B.solveHand(a, pose, pos, rot, ks.eff[3 * a]!, ks.eff[3 * a + 2]!, 30, ks.eff[3 * a + 1]!);
          if (GU_DEBUG && err > 0.02) console.log(`  bake f${f} seg ${seg} hand ${a} err ${err.toFixed(3)} pen ${B.arms[a]!.out[1]!.toFixed(3)}`);
          stats.maxIkError = Math.max(stats.maxIkError, err);
        }
      }
    };
    // a hand just lifted: its arm eases out of the last planted pose
    if (armFromPrev) for (let a = 0; a < 2; a++) {
      const on = (ks.ikMask & (1 << a)) !== 0 && flags.includes(a === 0 ? 'handL' : 'handR');
      if (on) { armFade[a] = 0; continue; }
      if (prevArmOn[a]) armFade[a] = 1;
      prevArmOn[a] = false;
      armFade[a] = Math.max(0, armFade[a]! - 1 / (0.3 * RATE));
      if (armFade[a]! <= 0) continue;
      const w = armFade[a]! * armFade[a]! * (3 - 2 * armFade[a]!);
      for (let q = 0; q < 4; q++) {
        const o = 4 * armJ[a]![q]!, po = 16 * a + 4 * q;
        let d = 0;
        for (let c = 0; c < 4; c++) d += pose[o + c]! * prevArm[po + c]!;
        const sg = d < 0 ? -1 : 1;
        for (let c = 0; c < 4; c++) pose[o + c] = (1 - w) * pose[o + c]! + w * sg * prevArm[po + c]!;
        normalizeAt(pose, o);
      }
    }
    solveIk();
    B.fk(pose, pos, rot);
    // swinging (unflagged) hands and feet that would pass through the floor are lifted clear by their IK
    for (let a = 0; a < 2; a++) {
      if (!flags.includes(a === 0 ? 'footL' : 'footR')) {
        const fp = B.footP[a]!, low = Math.min(partLowestY(rig, B.st, PS, fp), partLowestY(rig, B.st, PS, B.shinP[a]!));
        if (low < -0.001) {
          const o = PS * fp, hy = sh.dims[3 * fp + 1]!;
          liftQ[0] = 0; liftQ[1] = -hy; liftQ[2] = 0;
          rotateInto(liftQ, 0, B.st, o + 3, liftQ, 0);
          liftP[0] = B.st[o]! + liftQ[0]!; liftP[1] = B.st[o + 1]! + liftQ[1]! - low + 0.003; liftP[2] = B.st[o + 2]! + liftQ[2]!;
          for (let c = 0; c < 4; c++) liftQ[c] = B.st[o + 3 + c]!;
          B.solveFoot(a, pose, pos, rot, liftP, 0, liftQ, 0);
          B.fk(pose, pos, rot);
        }
      }
      if (!flags.includes(a === 0 ? 'handL' : 'handR')) {
        const hp = B.handP[a]!, low = Math.min(partLowestY(rig, B.st, PS, hp), partLowestY(rig, B.st, PS, B.foreP[a]!));
        if (low < -0.001) {
          const o = PS * hp, sv = B.arms[a]!;
          liftP[0] = B.st[o]!; liftP[1] = B.st[o + 1]! - low + 0.003; liftP[2] = B.st[o + 2]!;
          sv.readPose(pose, B.q);
          sv.setTarget(B.st, liftP, null, PS);
          B.qRef.set(B.q);
          sv.solve(B.q, B.qRef, B.qW, 15);
          sv.writePose(B.q, pose);
          B.fk(pose, pos, rot);
        }
      }
    }
    const low = B.lowest(() => false);
    if (low < -0.001) {
      if (GU_DEBUG && low < -0.02) {
        let lp = 0, ly = Infinity;
        for (let p2 = 0; p2 < P; p2++) { const y = partLowestY(rig, B.st, PS, p2); if (y < ly) { ly = y; lp = p2; } }
        console.log(`  bake f${f} seg ${seg} raise ${(-low).toFixed(3)} by ${rig.partNames[lp]}`);
      }
      pos[1] = pos[1]! - low;
      if (-low > stats.maxRaise) stats.maxRaise = -low;
      solveIk();
      B.fk(pose, pos, rot);
    }
    // slip of flagged contacts (same segment flags as the previous frame)
    for (let c = 0; c < 6; c++) {
      const on = flags.includes(CONTACT_NAMES[c]!);
      frames.contact[6 * f + c] = on ? 1 : 0;
      if (!on) { prevSeg[c] = -1; continue; }
      B.contactPoint(c, pt);
      if (prevSeg[c]! >= 0) {
        const d = Math.hypot(pt[0]! - prevPts[3 * c]!, pt[2]! - prevPts[3 * c + 2]!);
        if (GU_DEBUG && d > 0.002) console.log(`  bake f${f} seg ${seg} slip ${CONTACT_NAMES[c]} ${d.toFixed(4)}`);
        if (c < 2) stats.maxSlipHand = Math.max(stats.maxSlipHand, d);
        else if (c < 4) stats.maxSlipKnee = Math.max(stats.maxSlipKnee, d);
        else stats.maxSlipFoot = Math.max(stats.maxSlipFoot, d);
      }
      prevPts[3 * c] = pt[0]!; prevPts[3 * c + 1] = pt[1]!; prevPts[3 * c + 2] = pt[2]!;
      prevSeg[c] = seg;
    }
    for (let a = 0; a < 2; a++) {
      prevArmOn[a] = (ks.ikMask & (1 << a)) !== 0 && flags.includes(a === 0 ? 'handL' : 'handR');
      if (prevArmOn[a] || armFade[a]! > 0) for (let q = 0; q < 4; q++) for (let c = 0; c < 4; c++) prevArm[16 * a + 4 * q + c] = pose[4 * armJ[a]![q]! + c]!;
    }
    frames.pose.set(pose, f * 4 * J);
    frames.rootPosition.set(pos, 3 * f);
    frames.rootRotation.set(rot, 4 * f);
    frames.stage[f] = stageOfKey[seg]!;
  }
  smoothFreeLimbs(rig, frames, J);
  let standTime = T;
  if (spec.standStage) { const m = stageNames.find((s) => s.name === spec.standStage); if (m) standTime = m.time; }
  const clip = new KeyframeClip({
    name: spec.name, startPose: spec.startPose, stages: stageNames, stepLeg: spec.stepLeg, supportArm: spec.supportArm,
    standTime, endsStanding: spec.endsStanding ?? true, demand: spec.demand, maxSlope: spec.maxSlope,
  }, frames, J);
  return { clip, stats, keys: solved.map((s, i) => ({ pose: s.pose, pos: s.pos, rot: s.rot, t: keys[i]!.t, contacts: keys[i]!.contacts })) };
}

/**
 * Light temporal smoothing of the free limbs' joints (an arm whose hand, a leg whose foot and knee bear no weight in that
 * frame): 3 passes of a [1 2 1] / 4 filter on the sign-aligned joint quaternions. The per-frame ground lift of a swinging
 * hand or foot (an IK correction that switches on and off) otherwise leaves one-frame kicks in the motion.
 */
function smoothFreeLimbs(rig: RigInfo, fr: BakedFrames, J: number): void {
  const N = fr.count, jn = (n: string): number => rig.jointIndex(n);
  const limbs: { joints: number[]; contacts: number[] }[] = [
    { joints: ['clavicle_l', 'shoulder_l', 'elbow_l', 'wrist_l'].map(jn), contacts: [CONTACT_HAND_L] },
    { joints: ['clavicle_r', 'shoulder_r', 'elbow_r', 'wrist_r'].map(jn), contacts: [CONTACT_HAND_R] },
    { joints: ['hip_l', 'knee_l', 'ankle_l'].map(jn), contacts: [CONTACT_FOOT_L, CONTACT_KNEE_L] },
    { joints: ['hip_r', 'knee_r', 'ankle_r'].map(jn), contacts: [CONTACT_FOOT_R, CONTACT_KNEE_R] },
  ];
  const tmp = new Float32Array(4 * N);
  for (const limb of limbs) {
    const free = new Uint8Array(N);
    for (let f = 1; f < N - 1; f++) {
      let on = false;
      for (let d = -1; d <= 1; d++) for (const c of limb.contacts) if (fr.contact[6 * (f + d) + c]! > 0.5) on = true;
      free[f] = on ? 0 : 1;
    }
    for (const j of limb.joints) {
      if (j < 0) continue;
      for (let pass = 0; pass < 3; pass++) {
        for (let f = 0; f < N; f++) for (let c = 0; c < 4; c++) tmp[4 * f + c] = fr.pose[(f * J + j) * 4 + c]!;
        for (let f = 1; f < N - 1; f++) {
          if (!free[f]) continue;
          const o = (f * J + j) * 4;
          let x = 0, y = 0, z = 0, w = 0;
          for (let d = -1; d <= 1; d++) {
            const k = 4 * (f + d), wt = d === 0 ? 0.5 : 0.25;
            const sg = tmp[k]! * tmp[4 * f]! + tmp[k + 1]! * tmp[4 * f + 1]! + tmp[k + 2]! * tmp[4 * f + 2]! + tmp[k + 3]! * tmp[4 * f + 3]! < 0 ? -wt : wt;
            x += sg * tmp[k]!; y += sg * tmp[k + 1]!; z += sg * tmp[k + 2]!; w += sg * tmp[k + 3]!;
          }
          const n = Math.hypot(x, y, z, w) || 1;
          fr.pose[o] = x / n; fr.pose[o + 1] = y / n; fr.pose[o + 2] = z / n; fr.pose[o + 3] = w / n;
        }
      }
    }
  }
}
