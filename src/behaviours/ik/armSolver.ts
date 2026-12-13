/**
 * Numerical arm solver: clavicle (3 DOFs) + shoulder (3) + elbow (1) + wrist (3)
 * so that the hand's contact point (palm centre or finger pad) reaches a world
 * point with the palm facing a given direction, keeping the arm out of the rest
 * of the body. A damped Gauss-Newton (Levenberg-Marquardt) iteration on the ten
 * joint parameters, warm-started by the caller (previous step, a seed), with a
 * quadratic pull toward a reference configuration (continuity, joint-space
 * interpolation). Complements the analytic solver in arm.ts, which gets stuck
 * where the joint limits cut its solution set (opposite shoulder, neck side, back
 * of the head, flank): there a pose exists (checked by search), but not on the
 * analytic solver's elbow circle.
 *
 * Parameters live in the PHYSICS limit model's own box (src/rig/limits.ts): a
 * swing-twist joint is D = CS1 · swing(ay, az) · twist(t) · CS2⁻¹ with the swing
 * given by its pyramid angles ay = 2·atan2(s_y, s_w), az = 2·atan2(s_z, s_w)
 * (|ay| ≤ halfPlane, |az| ≤ halfNormal, t in [twistMin, twistMax]), a hinge by its
 * angle in [min, max]. So every iterate is inside the limits exactly as the Jolt
 * constraint and clampJointInto define them, and the box projection is the clamp.
 * (Pyramid swing limits only, as the humanoid's arm joints.)
 *
 * Residuals (metres): contact point − target (3), orientWeight · (palm normal −
 * desired) (3), penetrationWeight · √Σ penetration² (1) and, linear,
 * regWeight[k] · (q − qRef) (10). Penetration: sample points on the upper arm,
 * forearm and hand axes against every other part's collision shape, from the
 * measured states (surfaceDistance), with a clearance margin; the hand may sink
 * `allowDepth` into `allowPart` (the part it presses on). Allocation-free.
 */
import { STATE_STRIDE } from '../../core/types.js';
import type { PoseArray, RigInfo } from '../../rig/types.js';
import { surfaceDistance } from '../bodySurface.js';
import { conjInto, mulInto, rotateInto } from '../quat.js';
import { KIND_HINGE, rigCache, type RigCache } from '../rigCache.js';
import { armChainGeometry, type ArmChainGeometry, type ArmSide } from './arm.js';

/** Parameters that change sign between an arm configuration and its mirror image on the other arm. */
const MIRROR_FLIP = Uint8Array.of(0, 1, 1, 0, 1, 1, 0, 0, 1, 1);
/** Number of solver parameters: clavicle 3, shoulder 3, elbow 1, wrist 3. */
export const ARM_DOFS = 10;
/** Parameter offset of each joint (clavicle, shoulder, elbow, wrist). */
const OFF = Int32Array.of(0, 3, 6, 7);
const NRES = 7;
const NSAMP = 9;

export class ArmSolver {
  readonly rig: RigInfo;
  readonly side: ArmSide;
  readonly chain: ArmChainGeometry;
  private readonly c: RigCache;
  private readonly joints: Int32Array;
  /** Box limits of the parameters. */
  readonly lo = new Float64Array(ARM_DOFS);
  readonly hi = new Float64Array(ARM_DOFS);
  /** Options (set before solve). */
  fingerOffset = 0.0;
  orientWeight = 0.04;
  penetrationWeight = 1.0;
  /** Clearance kept between the arm segments and the body (m). */
  margin = 0.01;
  /** Part the hand may press into (target), -1 none; and how deep (m). */
  allowPart = -1;
  allowDepth = 0.0;
  /** How deep the hand may sink into the parts adjacent to allowPart (a hand on a site near a joint also lies on the next segment; the physics keeps them apart). */
  adjacentDepth = 0.015;
  avoidBody = true;
  /**
   * Results of the last solve: 0 position error (m), 1 deepest penetration (m), 2 palm
   * facing (cos between palm normal and desired), 3 cost, 4 iterations used.
   */
  readonly out = new Float64Array(5);
  /** Achieved contact point, elbow, shoulder (world) of the last evaluated solution. */
  readonly hand = new Float64Array(3);
  readonly elbow = new Float64Array(3);
  // ---- scratch
  private readonly A = new Float64Array(8); // chest rotation (0), inverse (4)
  private readonly X = new Float64Array(6); // chest position (0), rest position (3)
  private readonly T = new Float64Array(6); // target (rest), desired palm normal (rest)
  private readonly Qd = new Float64Array(16); // joint quaternions
  private readonly Gq = new Float64Array(16); // cumulative rotations G1..G4
  private readonly V = new Float64Array(24); // S 0, E 3, W 6, H 9, f 12, n 15, point 18, tmp 21
  private readonly R = new Float64Array(NRES);
  private readonly R0 = new Float64Array(NRES);
  private readonly Jm = new Float64Array(NRES * ARM_DOFS);
  private readonly H = new Float64Array(ARM_DOFS * ARM_DOFS);
  private readonly L = new Float64Array(ARM_DOFS * ARM_DOFS);
  private readonly g = new Float64Array(ARM_DOFS);
  private readonly d = new Float64Array(ARM_DOFS);
  private readonly qt = new Float64Array(ARM_DOFS);
  private readonly qk = new Float64Array(ARM_DOFS);
  private readonly gm = new Float64Array(ARM_DOFS);
  private readonly mask = new Uint8Array(ARM_DOFS);
  private readonly sc = new Float64Array(8); // scalars: 0 pen max, 1 facing, 2 cost
  private readonly pw = new Float64Array(3);
  private readonly sd = new Float64Array(4);
  private readonly tq = new Float64Array(8);
  /** Obstacle parts and their bounding radii. */
  private readonly obst: Int32Array;
  private readonly obstR: Float64Array;
  private readonly upperR: number;
  private readonly foreR: number;
  private readonly handR: number;
  private readonly handHH: number;
  private readonly upperLen: number;
  private readonly foreLen: number;
  private states: ArrayLike<number> = new Float32Array(0);
  private stride = 13;
  private hasNormal = 0;

  /**
   * Finite-difference step sign per parameter: the parameters that change sign between the two
   * arms in the mirror image (clavicle 1, 2; shoulder 1, 2; wrist 1, 2 — checked: mirrored
   * parameters give the mirrored hand and elbow to 1e-15 m) step the other way on the left arm,
   * so the numerical Jacobian of a mirrored problem is the mirror image of the right one. (A one-sided
   * difference in the same direction on both sides differs across the non-smooth penetration
   * terms and sent mirrored reaches into different solution branches.)
   */
  private readonly fdSign = new Float64Array(ARM_DOFS);

  constructor(rig: RigInfo, side: ArmSide) {
    this.rig = rig;
    this.side = side;
    for (let k = 0; k < ARM_DOFS; k++) this.fdSign[k] = side === 'left' && MIRROR_FLIP[k] ? -1 : 1;
    this.c = rigCache(rig);
    const ch = armChainGeometry(rig, side);
    this.chain = ch;
    this.joints = Int32Array.of(ch.clavicle, ch.shoulder, ch.elbow, ch.wrist);
    const c = this.c;
    for (let i = 0; i < 4; i++) {
      const j = this.joints[i]!, o = OFF[i]!;
      if (c.kind[j] === KIND_HINGE) { this.lo[o] = c.lim[6 * j]!; this.hi[o] = c.lim[6 * j + 1]!; }
      else {
        if (c.cone[j] === 1) throw new Error('ArmSolver: cone swing limits are not supported');
        this.lo[o] = -c.halfP[j]!; this.hi[o] = c.halfP[j]!;
        this.lo[o + 1] = -c.halfN[j]!; this.hi[o + 1] = c.halfN[j]!;
        this.lo[o + 2] = c.lim[6 * j + 4]!; this.hi[o + 2] = c.lim[6 * j + 5]!;
      }
    }
    const own = new Set<number>([rig.jointChild[ch.clavicle]!, rig.jointChild[ch.shoulder]!, rig.jointChild[ch.elbow]!, ch.hand]);
    const ob: number[] = [], br: number[] = [];
    for (let p = 0; p < rig.partCount; p++) {
      if (own.has(p)) continue;
      const sh = rig.def.parts[p]!.shape;
      const r = sh.kind === 'sphere' ? sh.radius : sh.kind === 'capsule' ? sh.halfHeight + sh.radius
        : sh.kind === 'box' ? Math.hypot(sh.halfExtents[0], sh.halfExtents[1], sh.halfExtents[2]) : 0.05;
      ob.push(p); br.push(r);
    }
    this.obst = Int32Array.from(ob);
    this.obstR = Float64Array.from(br);
    const rad = (p: number): number => { const sh = rig.def.parts[p]!.shape; return sh.kind === 'capsule' || sh.kind === 'sphere' ? sh.radius : 0.04; };
    this.upperR = rad(rig.jointChild[ch.shoulder]!);
    this.foreR = rad(rig.jointChild[ch.elbow]!);
    this.handR = rad(ch.hand);
    const hs = rig.def.parts[ch.hand]!.shape;
    this.handHH = hs.kind === 'capsule' ? hs.halfHeight : 0.06;
    this.upperLen = ch.upperLength;
    this.foreLen = ch.forearmLength;
  }

  /** Clavicle share 0..1: scales the clavicle's box (0 = clavicle at rest). */
  setClavicleShare(share: number): void {
    const c = this.c, j = this.joints[0]!;
    const k = share < 0 ? 0 : share > 1 ? 1 : share;
    this.lo[0] = -c.halfP[j]! * k; this.hi[0] = c.halfP[j]! * k;
    this.lo[1] = -c.halfN[j]! * k; this.hi[1] = c.halfN[j]! * k;
    this.lo[2] = c.lim[6 * j + 4]! * k; this.hi[2] = c.lim[6 * j + 5]! * k;
  }

  /** Box parameters of the arm joints in `pose` into q (clamped into the box). */
  readPose(pose: ArrayLike<number>, q: Float64Array): void {
    const c = this.c;
    for (let i = 0; i < 4; i++) {
      const j = this.joints[i]!, o = OFF[i]!, b = 4 * j;
      if (c.kind[j] === KIND_HINGE) {
        const ax = c.axis[3 * j]!, ay = c.axis[3 * j + 1]!, az = c.axis[3 * j + 2]!;
        const p = pose[b]! * ax + pose[b + 1]! * ay + pose[b + 2]! * az;
        let a = 2 * Math.atan2(p, pose[b + 3]!);
        if (a > Math.PI) a -= 2 * Math.PI; else if (a < -Math.PI) a += 2 * Math.PI;
        q[o] = a;
      } else {
        // qc = CS1⁻¹ · D · CS2
        const tq = this.tq;
        conjInto(tq, 0, c.cs1, b);
        mulInto(tq, 4, tq, 0, pose, b);
        mulInto(tq, 0, tq, 4, c.cs2, b);
        const qx = tq[0]!, qy = tq[1]!, qz = tq[2]!, qw = tq[3]!;
        let tx = qx, tw = qw;
        const tl = Math.sqrt(tx * tx + tw * tw);
        if (tl > 1e-12) { tx /= tl; tw /= tl; } else { tx = 0; tw = 1; }
        let sy = qy * tw - qz * tx, sz = qy * tx + qz * tw, sw = qw * tw + qx * tx;
        if (sw < 0) { sy = -sy; sz = -sz; sw = -sw; tx = -tx; tw = -tw; }
        q[o] = 2 * Math.atan2(sy, sw);
        q[o + 1] = 2 * Math.atan2(sz, sw);
        let t = 2 * Math.atan2(tx, tw);
        if (t > Math.PI) t -= 2 * Math.PI; else if (t < -Math.PI) t += 2 * Math.PI;
        q[o + 2] = t;
      }
    }
    this.project(q);
  }

  /** Clamp q into the box. */
  project(q: Float64Array): void {
    for (let k = 0; k < ARM_DOFS; k++) {
      const v = q[k]!, l = this.lo[k]!, h = this.hi[k]!;
      q[k] = v < l ? l : v > h ? h : v;
    }
  }

  /** Joint quaternions of q into Qd (4 per joint). */
  private quats(q: Float64Array): void {
    const c = this.c, Qd = this.Qd;
    for (let i = 0; i < 4; i++) {
      const j = this.joints[i]!, o = OFF[i]!, b = 4 * j, qo = 4 * i;
      if (c.kind[j] === KIND_HINGE) {
        const h = q[o]! / 2, s = Math.sin(h);
        Qd[qo] = c.axis[3 * j]! * s; Qd[qo + 1] = c.axis[3 * j + 1]! * s; Qd[qo + 2] = c.axis[3 * j + 2]! * s; Qd[qo + 3] = Math.cos(h);
      } else {
        const ty = Math.tan(q[o]! / 2), tz = Math.tan(q[o + 1]! / 2);
        const k = 1 / Math.sqrt(1 + ty * ty + tz * tz);
        const sy = ty * k, sz = tz * k, sw = k;
        const ht = q[o + 2]! / 2, tx = Math.sin(ht), tw = Math.cos(ht);
        // qc = swing · twist (swing has no x part)
        const tq = this.tq;
        tq[4] = sw * tx; tq[5] = sy * tw + sz * tx; tq[6] = sz * tw - sy * tx; tq[7] = sw * tw;
        // D = CS1 · qc · CS2⁻¹
        mulInto(tq, 0, c.cs1, b, tq, 4);
        conjInto(tq, 4, c.cs2, b);
        mulInto(Qd, qo, tq, 0, tq, 4);
      }
    }
  }

  /** Write q into the arm joints of `pose`. */
  writePose(q: Float64Array, pose: PoseArray): void {
    this.quats(q);
    for (let i = 0; i < 4; i++) {
      const o = 4 * this.joints[i]!;
      pose[o] = this.Qd[4 * i]!; pose[o + 1] = this.Qd[4 * i + 1]!; pose[o + 2] = this.Qd[4 * i + 2]!; pose[o + 3] = this.Qd[4 * i + 3]!;
    }
  }

  /** Load the chest transform and the target (world) / desired palm normal (world or null). */
  setTarget(states: ArrayLike<number>, target: ArrayLike<number>, normal: ArrayLike<number> | null, stride = STATE_STRIDE): void {
    const rig = this.rig, ch = this.chain, A = this.A, X = this.X, T = this.T, V = this.V;
    this.states = states; this.stride = stride;
    const s = stride * ch.chest;
    conjInto(A, 4, rig.partRestRotation, 4 * ch.chest);
    mulInto(A, 0, states, s + 3, A, 4);
    const l = Math.sqrt(A[0]! * A[0]! + A[1]! * A[1]! + A[2]! * A[2]! + A[3]! * A[3]!);
    for (let k = 0; k < 4; k++) A[k] = A[k]! / l;
    conjInto(A, 4, A, 0);
    X[0] = states[s]!; X[1] = states[s + 1]!; X[2] = states[s + 2]!;
    X[3] = rig.partRestPosition[3 * ch.chest]!; X[4] = rig.partRestPosition[3 * ch.chest + 1]!; X[5] = rig.partRestPosition[3 * ch.chest + 2]!;
    V[21] = target[0]! - X[0]!; V[22] = target[1]! - X[1]!; V[23] = target[2]! - X[2]!;
    rotateInto(T, 0, A, 4, V, 21);
    T[0] = T[0]! + X[3]!; T[1] = T[1]! + X[4]!; T[2] = T[2]! + X[5]!;
    if (normal) {
      V[21] = normal[0]!; V[22] = normal[1]!; V[23] = normal[2]!;
      rotateInto(T, 3, A, 4, V, 21);
      const nl = Math.sqrt(T[3]! * T[3]! + T[4]! * T[4]! + T[5]! * T[5]!) || 1;
      T[3] = T[3]! / nl; T[4] = T[4]! / nl; T[5] = T[5]! / nl;
      this.hasNormal = 1;
    } else this.hasNormal = 0;
  }

  /** Rest point V[vi] → world into pw. */
  private toWorld(vi: number): void {
    const V = this.V, X = this.X, pw = this.pw;
    pw[0] = V[vi]! - X[3]!; pw[1] = V[vi + 1]! - X[4]!; pw[2] = V[vi + 2]! - X[5]!;
    rotateInto(pw, 0, this.A, 0, pw, 0);
    pw[0] = pw[0]! + X[0]!; pw[1] = pw[1]! + X[1]!; pw[2] = pw[2]! + X[2]!;
  }

  /** Penetration of the sample point (world pw), segment radius r, into the obstacles; adds squares to sc[3], max to sc[0]. */
  private penPoint(r: number, isHand: number): void {
    const st = this.states, stride = this.stride, pw = this.pw, sd = this.sd, sc = this.sc;
    const ob = this.obst, obR = this.obstR, m = isHand ? 0.002 : this.margin;
    for (let i = 0; i < ob.length; i++) {
      const p = ob[i]!, s = stride * p;
      const dx = pw[0]! - st[s]!, dy = pw[1]! - st[s + 1]!, dz = pw[2]! - st[s + 2]!;
      const lim = obR[i]! + r + m;
      if (dx * dx + dy * dy + dz * dz > lim * lim) continue;
      surfaceDistance(this.rig, st, p, pw, sd, stride);
      let pen = r + m - sd[0]!;
      if (isHand && p === this.allowPart) pen -= this.allowDepth + m;
      else if (isHand && this.allowPart >= 0 && (this.rig.partParent[p] === this.allowPart || this.rig.partParent[this.allowPart] === p)) pen -= this.adjacentDepth;
      if (pen > 0) {
        sc[3] = sc[3]! + pen * pen;
        if (pen > sc[0]!) sc[0] = pen;
      }
    }
  }

  /** Residual vector of q into R (and the FK points into V). */
  private evalQ(q: Float64Array, R: Float64Array): void {
    const ch = this.chain, geo = ch.geo, dirs = ch.dirs, V = this.V, G = this.Gq, Qd = this.Qd, T = this.T, sc = this.sc;
    this.quats(q);
    G[0] = Qd[0]!; G[1] = Qd[1]!; G[2] = Qd[2]!; G[3] = Qd[3]!;
    mulInto(G, 4, G, 0, Qd, 4);
    mulInto(G, 8, G, 4, Qd, 8);
    mulInto(G, 12, G, 8, Qd, 12);
    // S = clav + G1·(sh − clav)
    V[21] = geo[3]! - geo[0]!; V[22] = geo[4]! - geo[1]!; V[23] = geo[5]! - geo[2]!;
    rotateInto(V, 0, G, 0, V, 21);
    V[0] = V[0]! + geo[0]!; V[1] = V[1]! + geo[1]!; V[2] = V[2]! + geo[2]!;
    V[21] = geo[6]! - geo[3]!; V[22] = geo[7]! - geo[4]!; V[23] = geo[8]! - geo[5]!;
    rotateInto(V, 3, G, 4, V, 21);
    V[3] = V[3]! + V[0]!; V[4] = V[4]! + V[1]!; V[5] = V[5]! + V[2]!;
    V[21] = geo[9]! - geo[6]!; V[22] = geo[10]! - geo[7]!; V[23] = geo[11]! - geo[8]!;
    rotateInto(V, 6, G, 8, V, 21);
    V[6] = V[6]! + V[3]!; V[7] = V[7]! + V[4]!; V[8] = V[8]! + V[5]!;
    V[21] = geo[12]! - geo[9]!; V[22] = geo[13]! - geo[10]!; V[23] = geo[14]! - geo[11]!;
    rotateInto(V, 9, G, 12, V, 21);
    V[9] = V[9]! + V[6]!; V[10] = V[10]! + V[7]!; V[11] = V[11]! + V[8]!;
    rotateInto(V, 12, G, 12, dirs, 15); // fingers
    rotateInto(V, 15, G, 12, dirs, 18); // palm normal
    const fo = this.fingerOffset;
    V[18] = V[9]! + fo * V[12]!; V[19] = V[10]! + fo * V[13]!; V[20] = V[11]! + fo * V[14]!;
    R[0] = V[18]! - T[0]!; R[1] = V[19]! - T[1]!; R[2] = V[20]! - T[2]!;
    if (this.hasNormal) {
      const w = this.orientWeight;
      R[3] = w * (V[15]! - T[3]!); R[4] = w * (V[16]! - T[4]!); R[5] = w * (V[17]! - T[5]!);
      sc[1] = V[15]! * T[3]! + V[16]! * T[4]! + V[17]! * T[5]!;
    } else { R[3] = 0; R[4] = 0; R[5] = 0; sc[1] = 1; }
    sc[0] = 0; sc[3] = 0;
    if (this.avoidBody) {
      const ur = this.upperR, fr = this.foreR, hr = this.handR;
      // upper arm and forearm: their capsule axes (S→E and E→W shortened by the radius at each
      // end, where the end spheres' centres are), 4 samples each; hand: proximal end, centre, distal end
      const lu = this.upperLen, lf = this.foreLen;
      for (let k = 0; k < 4; k++) {
        const tu = (ur + (lu - 2 * ur) * (k / 3)) / lu, tf = (fr + (lf - 2 * fr) * (k / 3)) / lf;
        V[21] = V[0]! + (V[3]! - V[0]!) * tu; V[22] = V[1]! + (V[4]! - V[1]!) * tu; V[23] = V[2]! + (V[5]! - V[2]!) * tu;
        this.toWorld(21); this.penPoint(ur, 0);
        V[21] = V[3]! + (V[6]! - V[3]!) * tf; V[22] = V[4]! + (V[7]! - V[4]!) * tf; V[23] = V[5]! + (V[8]! - V[5]!) * tf;
        this.toWorld(21); this.penPoint(fr, 0);
      }
      const hh = this.handHH;
      for (let k = -1; k <= 1; k++) {
        V[21] = V[9]! + k * hh * V[12]!; V[22] = V[10]! + k * hh * V[13]!; V[23] = V[11]! + k * hh * V[14]!;
        this.toWorld(21); this.penPoint(hr, 1);
      }
    }
    R[6] = this.penetrationWeight * Math.sqrt(sc[3]!);
  }

  /** Cost of q: |R|² + Σ (w_k (q_k − ref_k))² (R evaluated into the given buffer). */
  private cost(q: Float64Array, R: Float64Array, ref: Float64Array, w: Float64Array): void {
    this.evalQ(q, R);
    let c = 0;
    for (let i = 0; i < NRES; i++) c += R[i]! * R[i]!;
    for (let k = 0; k < ARM_DOFS; k++) { const e = w[k]! * (q[k]! - ref[k]!); c += e * e; }
    this.sc[2] = c;
  }

  /**
   * Levenberg-Marquardt from q (in/out, kept inside the box) toward the target set by
   * setTarget, pulled toward `ref` with per-parameter weights `w` (m/rad). Fills `out`,
   * `hand` and `elbow`. Allocation-free.
   */
  solve(q: Float64Array, ref: Float64Array, w: Float64Array, iterations: number): void {
    const Jm = this.Jm, R0 = this.R0, R = this.R, H = this.H, g = this.g, d = this.d, qt = this.qt, qk = this.qk, sc = this.sc, mask = this.mask;
    this.project(q);
    this.cost(q, R0, ref, w);
    let c0 = sc[2]!;
    let lambda = 1e-3;
    let it = 0;
    for (; it < iterations; it++) {
      // numerical Jacobian of the nonlinear residuals
      for (let k = 0; k < ARM_DOFS; k++) {
        for (let i = 0; i < ARM_DOFS; i++) qk[i] = q[i]!;
        let h = 1e-3 * this.fdSign[k]!;
        if (qk[k]! + h > this.hi[k]! || qk[k]! + h < this.lo[k]!) h = -h;
        qk[k] = qk[k]! + h;
        this.evalQ(qk, R);
        for (let i = 0; i < NRES; i++) Jm[i * ARM_DOFS + k] = (R[i]! - R0[i]!) / h;
      }
      this.evalQ(q, R0); // restore V / sc for q
      // H = JᵀJ + diag(w²), g = JᵀR + w²(q − ref)
      for (let a = 0; a < ARM_DOFS; a++) {
        let ga = 0;
        for (let i = 0; i < NRES; i++) ga += Jm[i * ARM_DOFS + a]! * R0[i]!;
        g[a] = ga + w[a]! * w[a]! * (q[a]! - ref[a]!);
        for (let b = a; b < ARM_DOFS; b++) {
          let h = 0;
          for (let i = 0; i < NRES; i++) h += Jm[i * ARM_DOFS + a]! * Jm[i * ARM_DOFS + b]!;
          if (a === b) h += w[a]! * w[a]!;
          H[a * ARM_DOFS + b] = h; H[b * ARM_DOFS + a] = h;
        }
      }
      let accepted = false;
      for (let tries = 0; tries < 6; tries++) {
        // active set: a parameter on a bound whose step points out of the box is held there
        // (projecting such a step instead would distort the others and stall the iteration)
        sc[4] = lambda;
        mask.fill(0);
        this.solveDamped();
        let held = 0;
        for (let k = 0; k < ARM_DOFS; k++) {
          if ((q[k]! <= this.lo[k]! + 1e-9 && d[k]! > 0) || (q[k]! >= this.hi[k]! - 1e-9 && d[k]! < 0)) { mask[k] = 1; held++; }
        }
        if (held > 0) this.solveDamped();
        for (let k = 0; k < ARM_DOFS; k++) qt[k] = q[k]! - d[k]!;
        this.project(qt);
        this.cost(qt, R, ref, w);
        if (sc[2]! < c0) {
          c0 = sc[2]!;
          for (let k = 0; k < ARM_DOFS; k++) q[k] = qt[k]!;
          for (let i = 0; i < NRES; i++) R0[i] = R[i]!;
          lambda = lambda * 0.3 < 1e-6 ? 1e-6 : lambda * 0.3;
          accepted = true;
          break;
        }
        lambda *= 6;
      }
      if (!accepted) break;
    }
    this.evalQ(q, R0);
    const out = this.out;
    out[0] = Math.sqrt(R0[0]! * R0[0]! + R0[1]! * R0[1]! + R0[2]! * R0[2]!);
    out[1] = sc[0]!;
    out[2] = sc[1]!;
    out[3] = c0;
    out[4] = it;
    this.toWorld(18); this.hand[0] = this.pw[0]!; this.hand[1] = this.pw[1]!; this.hand[2] = this.pw[2]!;
    this.toWorld(3); this.elbow[0] = this.pw[0]!; this.elbow[1] = this.pw[1]!; this.elbow[2] = this.pw[2]!;
  }

  /** Evaluate q (no iteration): fills out / hand / elbow like solve. */
  evaluate(q: Float64Array, ref: Float64Array, w: Float64Array): void {
    this.solve(q, ref, w, 0);
  }

  /** d = (H + λ·(diag H + 1e-6)) ⁻¹ g by Cholesky (λ in sc[4]); parameters with mask 1 are held (d = 0). */
  private solveDamped(): void {
    const n = ARM_DOFS, H = this.H, L = this.L, g = this.g, d = this.d, mask = this.mask, lambda = this.sc[4]!, gm = this.gm;
    for (let i = 0; i < n; i++) {
      gm[i] = mask[i] ? 0 : g[i]!;
      for (let j = 0; j < n; j++) L[i * n + j] = mask[i] || mask[j] ? (i === j ? 1 : 0) : H[i * n + j]!;
    }
    for (let i = 0; i < n; i++) L[i * n + i] = L[i * n + i]! * (1 + lambda) + 1e-6 + lambda * 1e-4;
    for (let j = 0; j < n; j++) {
      let s = L[j * n + j]!;
      for (let k = 0; k < j; k++) s -= L[j * n + k]! * L[j * n + k]!;
      const djj = Math.sqrt(s > 1e-12 ? s : 1e-12);
      L[j * n + j] = djj;
      for (let i = j + 1; i < n; i++) {
        let t = L[i * n + j]!;
        for (let k = 0; k < j; k++) t -= L[i * n + k]! * L[j * n + k]!;
        L[i * n + j] = t / djj;
      }
    }
    // forward: L y = g ; back: Lᵀ d = y
    for (let i = 0; i < n; i++) {
      let t = gm[i]!;
      for (let k = 0; k < i; k++) t -= L[i * n + k]! * d[k]!;
      d[i] = t / L[i * n + i]!;
    }
    for (let i = n - 1; i >= 0; i--) {
      let t = d[i]!;
      for (let k = i + 1; k < n; k++) t -= L[k * n + i]! * d[k]!;
      d[i] = t / L[i * n + i]!;
    }
  }
}
