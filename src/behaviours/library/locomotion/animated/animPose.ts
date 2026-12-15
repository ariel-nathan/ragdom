/**
 * Animated pose solver: turns one GaitPoseSource sample per step into world targets for every part of the body.
 *
 *   1. Root motion: heading += yawRate·dt; root (x, z) += R(heading)·rootVelocity·dt (the source's root motion, exact).
 *   2. The clip in the heading frame: forward kinematics of the sampled pose from the clip pelvis (pelvisPosition, or, when
 *      the source gives none, the height that puts the lower stance foot on y = 0) → clip soles and foot rotations.
 *   3. Feet. A foot the clip has down is PLANTED: its target is the clip foot plus an offset (x, z and yaw) that is updated
 *      every step so that the foot's contact point (heel, sole centre or toe: whichever the clip has lowest) does not move
 *      in the world and its yaw does not change. The clip's own roll-over (heel strike, heel rise about the toe) is kept;
 *      any slip of the clip (turning, a root speed that does not match its stance feet, blending) is removed. A swinging
 *      foot follows the clip and sheds the offset with time constant footRelease. Height: the ground under the foot (a
 *      ray down) plus the clip's sole height; a swinging foot also looks 12 cm ahead (a step riser) and is limited to
 *      stepUpMax / stepDownMax around the current ground. Planted feet are tilted onto the ground normal (slopes).
 *   4. Pelvis: the clip pelvis on the root, at the mean ground of the two feet, followed with a critically damped filter
 *      (groundRate), lowered where a planted leg would otherwise extend beyond maxLegExtension of its length.
 *   5. Legs by analytic IK (ik/leg.ts) from that pelvis to the foot targets; every other joint from the clip; an additive
 *      pose callback (the flinch of light hits); the spine4 pair split as the muscles do it; forward kinematics → part
 *      targets (body origin = centre of mass, rotation), POSE_STRIDE floats per part.
 *   Optional blend: from a measured body (joint rotations and pelvis pose read from the physics) to the animation over a
 *   time, pose-space (pelvis lerp / slerp, joint slerp), the legs re-solved to the planted feet every step.
 *
 * Flags of the last step (read by the controller): groundLost (a foot came down with no ground within stepDownMax),
 * slopeTooSteep (ground under a planted foot steeper than maxSlope). Allocation-free per step.
 *
 * Absolute root (GaitSample.anchor, a host's own animation): step 1 puts the root at the anchor's x, z and heading instead
 * of integrating (a stagger's extra root velocity is integrated into an offset on top of it that decays with
 * ANCHOR_OFFSET_TAU); with the anchor's ground y the pelvis height is that y + pelvisPosition.y (no ground filter).
 * Follow mode (`follow`, set for a source whose plantFeet is false): steps 3-5 are skipped. Every joint comes from the
 * sample, the pelvis from pelvisPosition on the root (or, without a pelvis height, the lower contact foot of the clip on
 * the filtered ground under the root), no planting, no leg IK, no ground clamp, no extra drop or stagger offset: the
 * kinematic body is the source's pose. `planted` then mirrors the sample's contact flags.
 */
import type { QueryFilter, QueryHit } from '../../../../backend/types.js';
import { hypot2 } from '../../../../core/math.js';
import type { Vec3 } from '../../../../core/types.js';
import { STATE_STRIDE } from '../../../../core/types.js';
import type { PoseArray, RigInfo } from '../../../../rig/types.js';
import { spineSplitOf } from '../../../../rig/variants.js';
import { forwardKinematics } from '../../../kinematics.js';
import { createLegIk, type LegIk } from '../../../ik/leg.js';
import { conjInto, mulInto, normalizeAt, rotateInto, slerpInto } from '../../../quat.js';
import type { GaitSample } from '../gaitSource.js';
import type { AnimParams } from './params.js';

export interface GroundQuery {
  raycast(origin: Vec3, direction: Vec3, maxDistance: number, out: QueryHit, filter?: QueryFilter): boolean;
}

const PS = 7;
/** Lowest clip sole corner height (m) under which a clip foot in contact is planted, and over which it is released. */
const DROP_MAX = 0.05;
/** Heel / toe ground this much above the plane under the sole centre = a step edge under the foot (m). */
const STEP_EDGE = 0.01;
/** How far ahead of the toe a swinging foot looks for a riser (m), and the rate its ground may change (m/s). */
const LOOKAHEAD = 0.2, SWING_GROUND_RATE = 4;
/** Hip-ankle distance (fraction of the leg length) beyond which a planted foot is released. */
const RELEASE_EXT = 1.0;
const PLANT_ON = 0.008, PLANT_OFF = 0.008;
/** Decay time (s) of a stagger's root offset over an absolute (anchored) root. */
const ANCHOR_OFFSET_TAU = 0.6;
const RAY_UP = 0.8, RAY_LEN = 4;

export class AnimPoseSolver {
  readonly rig: RigInfo;
  /** Root: x, z, heading (rad, 0 = +Z, + toward +X). */
  readonly root = new Float64Array(3);
  /** Final joint deltas of the last step (pose convention). */
  readonly pose: PoseArray;
  /** World part targets of the last step, POSE_STRIDE per part. */
  readonly targets: Float64Array;
  /** Pelvis world position / rotation of the last step. */
  readonly pelvisPos = new Float64Array(3);
  readonly pelvisRot = Float64Array.of(0, 0, 0, 1);
  /** Per foot (left, right): target sole (world xyz), planted flag, ground height under it. */
  readonly sole = new Float64Array(6);
  readonly footQ = new Float64Array(8);
  readonly planted = new Uint8Array(2);
  /** 0 after a foot was released with the clip still in contact (a dragging toe): no re-plant before its next touchdown. */
  private readonly canPlant = Uint8Array.of(1, 1);
  readonly ground = new Float64Array(2);
  readonly groundNy = Float64Array.of(1, 1);
  /** Ground plane under each foot: normal (xyz per foot) and the (x, z) where `ground` was probed. */
  private readonly gN = Float64Array.of(0, 1, 0, 0, 1, 0);
  private readonly gP = new Float64Array(4);
  /** Ground reference of the pelvis (filtered) and its rate. */
  readonly gref = new Float64Array(2);
  /** Reach drop of the pelvis (m) and its rate (filtered). */
  private readonly drop = new Float64Array(2);
  /** Debug: per foot [clip sole height, lowest corner offset, hip-ankle / leg length] (left 0..2, right 3..5), drop. */
  readonly dbg = new Float64Array(8);
  groundLost = false;
  /** Ground height under the last planted foot (the ledge check compares a touchdown with it, not with the filtered
   *  reference, which a swinging foot's ground already pulls down). */
  private gStance = Number.NaN;
  slopeTooSteep = false;
  /** Joints written by the leg IK (excluded from the clip copy). */
  private readonly legJoint: Uint8Array;
  private readonly ik: readonly LegIk[];
  private readonly feet: Int32Array;
  private readonly soleBody = new Float64Array(3);
  private readonly footHZ: number;
  private readonly footHX: number;
  private readonly clip: Float64Array;
  private readonly pairL: Int32Array;
  private readonly pairF: Int32Array;
  // foot lock state, per foot: offset x, z, yaw; locked yaw; last contact point x, z; its edge (−1 heel, 0 centre, 1 toe; 9 none)
  private readonly off = new Float64Array(6);
  private readonly yawLock = new Float64Array(2);
  private readonly lowPrev = new Float64Array(4);
  private readonly edge = Int8Array.of(9, 9);
  private readonly clipSole = new Float64Array(6);
  private readonly clipH = new Float64Array(2);
  private readonly clipQ = new Float64Array(8);
  private readonly qh = Float64Array.of(0, 0, 0, 1);
  private readonly t3 = new Float64Array(3);
  private readonly t4 = new Float64Array(4);
  private readonly u4 = new Float64Array(4);
  private readonly cpel = new Float64Array(3);
  private readonly knee = new Float64Array(3);
  private readonly hip = new Float64Array(3);
  private readonly ray: [number, number, number] = [0, 0, 0];
  private readonly down: Vec3 = [0, -1, 0];
  private readonly hit: QueryHit = { body: -1, userData: -1, distance: 0, point: [0, 0, 0], normal: [0, 1, 0] };
  private readonly filter: QueryFilter = { layers: ['world', 'prop'] };
  // blend from a measured body
  private blendT = 0;
  private blendDur = 0;
  private readonly bPose: PoseArray;
  private readonly bPel = new Float64Array(7);
  /** Additive pose hook (flinch), applied after the legs, before the spine split. */
  additive: ((pose: PoseArray, qh: Float64Array) => void) | null = null;
  /** Extra root velocity (world x, z; m/s) added to the source's root motion this step (a stagger), and an extra pelvis
   *  drop (m; a buckling leg, a limp): the planted feet stay where they are, the legs follow by IK. 0 = off. */
  readonly rootOffset = new Float64Array(2);
  extraDrop = 0;
  /** Follow mode (see the header): the body is the sample's pose, no planting or leg IK. */
  follow = false;
  /** Integrated stagger offset (world x, z) over an anchored root. */
  private readonly anchorOff = new Float64Array(2);

  constructor(rig: RigInfo, private readonly world: GroundQuery, private readonly params: AnimParams) {
    this.rig = rig;
    const J = rig.jointCount, P = rig.partCount;
    this.pose = new Float32Array(4 * J);
    for (let j = 0; j < J; j++) this.pose[4 * j + 3] = 1;
    this.bPose = new Float32Array(4 * J);
    this.targets = new Float64Array(PS * P);
    this.clip = new Float64Array(PS * P);
    this.ik = [createLegIk(rig, 'l'), createLegIk(rig, 'r')];
    this.legJoint = new Uint8Array(J);
    for (const k of this.ik) { this.legJoint[k.hipJoint] = 1; this.legJoint[k.kneeJoint] = 1; this.legJoint[k.ankleJoint] = 1; }
    this.feet = Int32Array.of(rig.footL, rig.footR);
    const fs = rig.def.parts[rig.footL]!.shape;
    const hy = fs.kind === 'box' ? fs.halfExtents[1] : fs.kind === 'capsule' ? fs.halfHeight + fs.radius : fs.kind === 'sphere' ? fs.radius : 0;
    this.footHZ = fs.kind === 'box' ? fs.halfExtents[2] : 0.12;
    this.footHX = fs.kind === 'box' ? fs.halfExtents[0] : 0.05;
    // sole centre in the foot body frame: Rf0⁻¹ · (Rf0 · (0, −hy, 0)) = (0, −hy, 0)
    this.soleBody[1] = -hy;
    const split = spineSplitOf(rig.def);
    const pl: number[] = [], pf: number[] = [];
    if (split) for (const pr of split.pairs) { const l = rig.jointIndex(pr.leader), f = rig.jointIndex(pr.follower); if (l >= 0 && f >= 0) { pl.push(l); pf.push(f); } }
    this.pairL = Int32Array.from(pl);
    this.pairF = Int32Array.from(pf);
  }

  /** Ground height and normal y under (x, z), probed from y0 down; NaN when nothing within range. */
  private probe(x: number, z: number, y0: number): number {
    const r = this.ray;
    r[0] = x; r[1] = y0 + RAY_UP; r[2] = z;
    if (!this.world.raycast(r, this.down, RAY_LEN, this.hit, this.filter)) { this.probeNy = 1; return Number.NaN; }
    this.probeNy = this.hit.normal[1];
    this.probeN[0] = this.hit.normal[0]; this.probeN[1] = this.hit.normal[1]; this.probeN[2] = this.hit.normal[2];
    return this.hit.point[1];
  }
  private probeNy = 1;
  private readonly probeN = Float64Array.of(0, 1, 0);
  /** Ground normal used for the current foot. */
  private readonly nC = Float64Array.of(0, 1, 0);
  /** Ground height of each foot last step (a swinging foot's follows a riser at a limited rate). */
  private readonly gSwing = Float64Array.of(Number.NaN, Number.NaN);

  /** Sole centre (world) and foot rotation of part `fi` from POSE_STRIDE / STATE_STRIDE states into out (xyz) / q. */
  soleOf(states: ArrayLike<number>, stride: number, fi: number, out: Float64Array, oo: number): void {
    const o = stride * fi;
    this.t4[0] = states[o + 3]!; this.t4[1] = states[o + 4]!; this.t4[2] = states[o + 5]!; this.t4[3] = states[o + 6]!;
    rotateInto(this.t3, 0, this.t4, 0, this.soleBody, 0);
    out[oo] = states[o]! + this.t3[0]!; out[oo + 1] = states[o + 1]! + this.t3[1]!; out[oo + 2] = states[o + 2]! + this.t3[2]!;
  }

  /** Sole corner `idx` (0..3; -1 = the lowest) of a foot with rotation q[o], relative to its sole centre: out = [dx, dy, dz,
   *  clearance offset (height above the ground plane of foot k through the sole centre), index]. */
  private corner(q: Float64Array, o: number, k: number, idx: number, out: Float64Array): void {
    const n = this.gN, o3 = 3 * k;
    let m = Infinity;
    for (let c = 0; c < 4; c++) {
      if (idx >= 0 && c !== idx) continue;
      this.t3[0] = (c & 1 ? -1 : 1) * this.footHX; this.t3[1] = 0; this.t3[2] = (c & 2 ? -1 : 1) * this.footHZ;
      rotateInto(this.t3, 0, q, o, this.t3, 0);
      const cl = this.t3[1]! + (n[o3]! * this.t3[0]! + n[o3 + 2]! * this.t3[2]!) / n[o3 + 1]!;
      if (cl < m) { m = cl; out[0] = this.t3[0]!; out[1] = this.t3[1]!; out[2] = this.t3[2]!; out[3] = cl; out[4] = c; }
    }
  }
  private readonly cw = new Float64Array(5);

  /** Lowest sole corner of foot k in `targets` above the ground plane under it (m; < 0 below). */
  private clearance(k: number): number {
    const fo = PS * this.feet[k]!, t = this.targets, q = this.u4, n = this.gN, o3 = 3 * k;
    q[0] = t[fo + 3]!; q[1] = t[fo + 4]!; q[2] = t[fo + 5]!; q[3] = t[fo + 6]!;
    let m = Infinity;
    for (let ix = -1; ix <= 1; ix += 2) {
      for (let iz = -1; iz <= 1; iz += 2) {
        this.t3[0] = ix * this.footHX; this.t3[1] = this.soleBody[1]!; this.t3[2] = iz * this.footHZ;
        rotateInto(this.t3, 0, q, 0, this.t3, 0);
        const x = t[fo]! + this.t3[0]!, y = t[fo + 1]! + this.t3[1]!, z = t[fo + 2]! + this.t3[2]!;
        let gy = this.ground[k]! - (n[o3]! * (x - this.gP[2 * k]!) + n[o3 + 2]! * (z - this.gP[2 * k + 1]!)) / n[o3 + 1]!;
        // the real ground under the corner (a heel or toe over a step edge); the probe starts just above the corner
        if (y - gy < 0.15) { const gc = this.probe(x, z, y - RAY_UP + 0.05); if (gc === gc && gc > gy) gy = gc; }
        if (y - gy < m) m = y - gy;
      }
    }
    return m;
  }

  /** Clip FK in the heading frame (pelvis from the sample) → clipSole (heading frame), clipH, clipQ (heading frame). */
  private clipFeet(s: GaitSample): void {
    const pp = s.pelvisPosition;
    const known = pp !== undefined && pp[1] === pp[1];
    const cp = this.cpel;
    cp[0] = known ? pp![0]! : 0; cp[1] = known ? pp![1]! : 0; cp[2] = known ? pp![2]! : 0;
    forwardKinematics(this.rig, s.pose, cp, s.pelvisRotation, this.clip, PS);
    for (let k = 0; k < 2; k++) {
      this.soleOf(this.clip, PS, this.feet[k]!, this.clipSole, 3 * k);
      const o = PS * this.feet[k]!;
      for (let c = 0; c < 4; c++) this.clipQ[4 * k + c] = this.clip[o + 3 + c]!;
    }
    if (!known) {
      // put the lower stance foot (or the lower foot) on the ground
      let lo = Infinity;
      for (let k = 0; k < 2; k++) if (s.contact[k]! > 0.5 && this.clipSole[3 * k + 1]! < lo) lo = this.clipSole[3 * k + 1]!;
      if (lo === Infinity) lo = Math.min(this.clipSole[1]!, this.clipSole[4]!);
      cp[1] = -lo;
      this.clipSole[1] = this.clipSole[1]! - lo; this.clipSole[4] = this.clipSole[4]! - lo;
    }
    this.clipH[0] = this.clipSole[1]!; this.clipH[1] = this.clipSole[4]!;
  }

  private setHeading(): void {
    const h = this.root[2]!;
    this.qh[0] = 0; this.qh[1] = Math.sin(0.5 * h); this.qh[2] = 0; this.qh[3] = Math.cos(0.5 * h);
  }

  /** Yaw (rad, 0 = +Z) of the forward axis of quaternion q at o. */
  private yawOf(q: ArrayLike<number>, o: number): number {
    const x = q[o]!, y = q[o + 1]!, z = q[o + 2]!, w = q[o + 3]!;
    // R·(0,0,1)
    const fx = 2 * (x * z + w * y), fz = 1 - 2 * (x * x + y * y);
    return Math.atan2(fx, fz);
  }

  /**
   * Start from a measured body (STATE_STRIDE states): heading `heading`, the source's first sample `s` (already taken),
   * planted feet where the body's feet are, the pelvis ground at their ground. Sets `targets` to the measured part poses.
   */
  initFromBody(states: Float32Array, heading: number, s: GaitSample): void {
    const rig = this.rig;
    this.root[2] = heading;
    this.setHeading();
    this.clipFeet(s);
    const ps = STATE_STRIDE * rig.pelvis;
    // root so that the clip pelvis lands on the body's pelvis (x, z)
    rotateInto(this.t3, 0, this.qh, 0, this.cpel, 0);
    this.root[0] = states[ps]! - this.t3[0]!;
    this.root[1] = states[ps + 2]! - this.t3[2]!;
    let gs = 0, gn = 0;
    for (let k = 0; k < 2; k++) {
      this.soleOf(states, STATE_STRIDE, this.feet[k]!, this.sole, 3 * k);
      const fo = STATE_STRIDE * this.feet[k]!;
      for (let c = 0; c < 4; c++) this.footQ[4 * k + c] = states[fo + 3 + c]!;
      // clip foot in the world
      rotateInto(this.t3, 0, this.qh, 0, this.clipSole, 3 * k);
      this.off[3 * k] = this.sole[3 * k]! - (this.root[0]! + this.t3[0]!);
      this.off[3 * k + 1] = this.sole[3 * k + 2]! - (this.root[1]! + this.t3[2]!);
      mulInto(this.t4, 0, this.qh, 0, this.clipQ, 4 * k);
      const yb = this.yawOf(this.footQ, 4 * k);
      this.off[3 * k + 2] = wrap(yb - this.yawOf(this.t4, 0));
      this.yawLock[k] = yb;
      this.planted[k] = 1;
      this.edge[k] = 9;
      const g = this.probe(this.sole[3 * k]!, this.sole[3 * k + 2]!, this.sole[3 * k + 1]!);
      this.ground[k] = g === g ? g : this.sole[3 * k + 1]!;
      this.gSwing[k] = this.ground[k]!;
      this.canPlant[k] = 1;
      gs += this.ground[k]!; gn++;
    }
    this.gref[0] = gs / gn; this.gref[1] = 0; this.gStance = this.gref[0]!;
    for (let i = 0; i < rig.partCount; i++) {
      const o = STATE_STRIDE * i, t = PS * i;
      for (let c = 0; c < 7; c++) this.targets[t + c] = states[o + c]!;
    }
    for (let c = 0; c < 3; c++) this.pelvisPos[c] = states[ps + c]!;
    for (let c = 0; c < 4; c++) this.pelvisRot[c] = states[ps + 3 + c]!;
    this.blendT = 0; this.blendDur = 0;
  }

  /** Blend from the measured body (STATE_STRIDE states) to the animation over `duration` s. */
  startBlend(states: Float32Array, duration: number): void {
    const rig = this.rig;
    const ps = STATE_STRIDE * rig.pelvis;
    for (let c = 0; c < 7; c++) this.bPel[c] = states[ps + c]!;
    // measured joint deltas: D = Rp0 · R_parent⁻¹ · R_child · Rc0⁻¹
    const rr = rig.partRestRotation, a = this.t4, b = this.u4;
    for (let j = 0; j < rig.jointCount; j++) {
      const ch = rig.jointChild[j]!, pa = rig.partParent[ch]!;
      conjInto(a, 0, states, STATE_STRIDE * pa + 3);
      mulInto(a, 0, a, 0, states, STATE_STRIDE * ch + 3);
      conjInto(b, 0, rr, 4 * ch);
      mulInto(a, 0, a, 0, b, 0);
      mulInto(a, 0, rr, 4 * pa, a, 0);
      normalizeAt(a, 0);
      for (let c = 0; c < 4; c++) this.bPose[4 * j + c] = a[c]!;
    }
    this.blendT = 0; this.blendDur = duration;
  }

  get blending(): boolean { return this.blendDur > 0 && this.blendT < this.blendDur; }

  /**
   * Move everything the solver keeps in world coordinates (planted feet, contact points, ground references, the pelvis,
   * the targets, the blend's start pose) by (dx, dy, dz): a teleport of the root, so the feet stay planted relative to it.
   */
  shift(dx: number, dy: number, dz: number): void {
    this.root[0] = this.root[0]! + dx; this.root[1] = this.root[1]! + dz;
    for (let k = 0; k < 2; k++) {
      this.sole[3 * k] = this.sole[3 * k]! + dx; this.sole[3 * k + 1] = this.sole[3 * k + 1]! + dy; this.sole[3 * k + 2] = this.sole[3 * k + 2]! + dz;
      this.lowPrev[2 * k] = this.lowPrev[2 * k]! + dx; this.lowPrev[2 * k + 1] = this.lowPrev[2 * k + 1]! + dz;
      this.gP[2 * k] = this.gP[2 * k]! + dx; this.gP[2 * k + 1] = this.gP[2 * k + 1]! + dz;
      this.ground[k] = this.ground[k]! + dy; this.gSwing[k] = this.gSwing[k]! + dy;
    }
    this.gStance += dy; this.gref[0] = this.gref[0]! + dy;
    this.pelvisPos[0] = this.pelvisPos[0]! + dx; this.pelvisPos[1] = this.pelvisPos[1]! + dy; this.pelvisPos[2] = this.pelvisPos[2]! + dz;
    this.bPel[0] = this.bPel[0]! + dx; this.bPel[1] = this.bPel[1]! + dy; this.bPel[2] = this.bPel[2]! + dz;
    const t = this.targets;
    for (let i = 0; i < this.rig.partCount; i++) { t[PS * i] = t[PS * i]! + dx; t[PS * i + 1] = t[PS * i + 1]! + dy; t[PS * i + 2] = t[PS * i + 2]! + dz; }
  }

  /** One step: advance the root by `dt` with sample `s` and write the new targets. */
  step(s: GaitSample, dt: number): void {
    const rig = this.rig, p = this.params, root = this.root;
    this.groundLost = false; this.slopeTooSteep = false;
    const an = s.anchor;
    const anchored = an !== undefined && an[0] === an[0];
    if (anchored) {
      // absolute root (a host's animation): no integration, no drift; a stagger's push decays on top of it
      const ao = this.anchorOff, f = Math.exp(-dt / ANCHOR_OFFSET_TAU);
      if (this.follow) { ao[0] = 0; ao[1] = 0; } else { ao[0] = ao[0]! * f + this.rootOffset[0]! * dt; ao[1] = ao[1]! * f + this.rootOffset[1]! * dt; }
      root[0] = an![0]! + ao[0]!; root[1] = an![2]! + ao[1]!; root[2] = wrap(an![3]!);
      this.setHeading();
    } else {
      root[2] = wrap(root[2]! + s.yawRate * dt);
      this.setHeading();
      rotateInto(this.t3, 0, this.qh, 0, s.rootVelocity, 0);
      root[0] = root[0]! + (this.t3[0]! + this.rootOffset[0]!) * dt; root[1] = root[1]! + (this.t3[2]! + this.rootOffset[1]!) * dt;
    }
    const qh = this.qh;
    // the root's ground: the anchor's ground height when given (exact), else the filtered ground reference
    const anchorY = anchored && an![1]! === an![1]! ? an![1]! : Number.NaN;
    if (this.follow) { this.stepFollow(s, dt, anchorY); return; }
    this.clipFeet(s);
    const gr = this.gref[0]!;
    // ---- feet ----
    let gsum = 0, gn = 0;
    for (let k = 0; k < 2; k++) {
      const o3 = 3 * k, o4 = 4 * k;
      // clip foot in the world (x, z), its rotation, its sole height
      rotateInto(this.t3, 0, qh, 0, this.clipSole, o3);
      const cx = root[0]! + this.t3[0]!, cz = root[1]! + this.t3[2]!;
      mulInto(this.t4, 0, qh, 0, this.clipQ, o4);
      const clipYaw = this.yawOf(this.t4, 0);
      const h = this.clipH[k]!;
      // planted: the clip says contact AND its lowest sole corner is on the ground (the clip's contact flags may lead or
      // lag the foot's actual touchdown / lift-off; locking a foot the clip is already lifting stretches the leg)
      let mc = Infinity;
      for (let ix = -1; ix <= 1; ix += 2) {
        for (let iz = -1; iz <= 1; iz += 2) {
          this.t3[0] = ix * this.footHX; this.t3[1] = 0; this.t3[2] = iz * this.footHZ;
          rotateInto(this.t3, 0, this.t4, 0, this.t3, 0);
          if (this.t3[1]! < mc) mc = this.t3[1]!;
        }
      }
      const clear = h + mc;
      const flag = s.contact[k]! > 0.5;
      if (!flag) this.canPlant[k] = 1;
      const contact = flag && this.canPlant[k] === 1 && clear < (this.planted[k] === 1 ? PLANT_OFF : PLANT_ON);
      // released while the clip still reports contact: no re-plant before the clip's next touchdown
      if (flag && this.planted[k] === 1 && !contact) this.canPlant[k] = 0;
      if (contact) {
        if (this.planted[k] === 0) {
          // touchdown: lock the yaw where the foot comes down
          this.planted[k] = 1;
          this.yawLock[k] = wrap(clipYaw + this.off[o3 + 2]!);
          this.edge[k] = 9;
          const g = this.probe(cx + this.off[o3]!, cz + this.off[o3 + 1]!, gr);
          const ref = this.gStance === this.gStance ? this.gStance : gr;
          if (!(g === g) || ref - g > p.stepDownMax) this.groundLost = true;
        }
        this.off[o3 + 2] = wrap(this.yawLock[k]! - clipYaw);
      } else {
        if (this.planted[k] === 1) this.planted[k] = 0;
        const f = Math.exp(-dt / Math.max(1e-3, p.footRelease));
        this.off[o3] = this.off[o3]! * f; this.off[o3 + 1] = this.off[o3 + 1]! * f; this.off[o3 + 2] = this.off[o3 + 2]! * f;
      }
      // target rotation: yaw offset · clip
      const yo = this.off[o3 + 2]!;
      this.u4[0] = 0; this.u4[1] = Math.sin(0.5 * yo); this.u4[2] = 0; this.u4[3] = Math.cos(0.5 * yo);
      mulInto(this.footQ, o4, this.u4, 0, this.t4, 0);
      let sx = cx + this.off[o3]!, sz = cz + this.off[o3 + 1]!;
      if (contact) {
        // contact point of the clip foot: heel, centre or toe, whichever is lowest
        this.t3[0] = 0; this.t3[1] = 0; this.t3[2] = this.footHZ;
        rotateInto(this.t3, 0, this.footQ, o4, this.t3, 0);
        const toeY = this.t3[1]!;
        const e = toeY < -0.003 ? 1 : toeY > 0.003 ? -1 : 0;
        const lx = sx + e * this.t3[0]!, lz = sz + e * this.t3[2]!;
        if (e === this.edge[k]) {
          this.off[o3] = this.off[o3]! + this.lowPrev[2 * k]! - lx;
          this.off[o3 + 1] = this.off[o3 + 1]! + this.lowPrev[2 * k + 1]! - lz;
          sx += this.lowPrev[2 * k]! - lx; sz += this.lowPrev[2 * k + 1]! - lz;
        } else {
          this.edge[k] = e;
          this.lowPrev[2 * k] = lx; this.lowPrev[2 * k + 1] = lz;
        }
      }
      // ground: under the sole centre, the heel and the toe (a foot over a step edge rests flat on the higher tread)
      rotateInto(this.t3, 0, this.footQ, o4, FWD, 0);
      let fx = this.t3[0]!, fz = this.t3[2]!;
      const fl = hypot2(fx, fz);
      if (fl > 1e-6) { fx /= fl; fz /= fl; } else { fx = 0; fz = 1; }
      const top = gr + Math.max(0, h), hz = this.footHZ, nC = this.nC;
      let g = this.probe(sx, sz, top);
      let ny = this.probeNy;
      nC[0] = this.probeN[0]!; nC[1] = this.probeN[1]!; nC[2] = this.probeN[2]!;
      const gt = this.probe(sx + hz * fx, sz + hz * fz, top);
      const gh = this.probe(sx - hz * fx, sz - hz * fz, top);
      if (!(g === g)) {
        g = Math.max(gt === gt ? gt : -Infinity, gh === gh ? gh : -Infinity);
        if (!(g > -Infinity)) g = gr - p.stepDownMax;
        ny = 1; nC[0] = 0; nC[1] = 1; nC[2] = 0;
      } else if (nC[1]! > 0.2) {
        const dt2 = -((nC[0]! * fx + nC[2]! * fz) * hz) / nC[1]!;
        if ((gt === gt && gt > g + dt2 + STEP_EDGE) || (gh === gh && gh > g - dt2 + STEP_EDGE)) {
          if (gt === gt && gt > g) g = gt;
          if (gh === gh && gh > g) g = gh;
          ny = 1; nC[0] = 0; nC[1] = 1; nC[2] = 0;
        }
      }
      if (contact) {
        if (ny < Math.cos((p.maxSlope * Math.PI) / 180)) this.slopeTooSteep = true;
      } else {
        // a swinging foot: also the ground ahead of the toe (a riser), within the step limits, at a limited rate
        const la = hz + LOOKAHEAD;
        const ga = this.probe(sx + la * fx, sz + la * fz, top);
        if (ga === ga && ga > g + STEP_EDGE) { g = ga; ny = 1; nC[0] = 0; nC[1] = 1; nC[2] = 0; }
        if (g < gr - p.stepDownMax) g = gr - p.stepDownMax;
        if (g > gr + p.stepUpMax) g = gr + p.stepUpMax;
        const gp = this.gSwing[k]!;
        if (gp === gp) g = gp + Math.max(-SWING_GROUND_RATE * dt, Math.min(SWING_GROUND_RATE * dt, g - gp));
      }
      this.gSwing[k] = g;
      if (contact) this.gStance = g;
      this.ground[k] = g; this.groundNy[k] = ny;
      // tilt onto the ground normal (planted; a swinging foot near the ground in proportion)
      const tw = contact ? 1 : Math.max(0, 1 - h / 0.05);
      const n = this.nC;
      if (!(ny === ny) || ny <= 0.2) { n[0] = 0; n[1] = 1; n[2] = 0; }
      if (tw > 0 && n[1]! < 0.99999) {
        // shortest rotation from +Y to n, scaled by tw
        let ax = n[2]!, az = -n[0]!; // (0,1,0) x n
        const sa = hypot2(ax, az);
        if (sa > 1e-9) {
          const ang = tw * Math.atan2(sa, n[1]!);
          ax /= sa; az /= sa;
          const hs = Math.sin(0.5 * ang);
          this.u4[0] = ax * hs; this.u4[1] = 0; this.u4[2] = az * hs; this.u4[3] = Math.cos(0.5 * ang);
          mulInto(this.footQ, o4, this.u4, 0, this.footQ, o4);
        }
      }
      // lowest sole corner above the ground plane: a planted foot rests on it, a swinging one never goes below
      let m = Infinity;
      for (let ix = -1; ix <= 1; ix += 2) {
        for (let iz = -1; iz <= 1; iz += 2) {
          this.t3[0] = ix * this.footHX; this.t3[1] = 0; this.t3[2] = iz * this.footHZ;
          rotateInto(this.t3, 0, this.footQ, o4, this.t3, 0);
          const cl = this.t3[1]! + (n[0]! * this.t3[0]! + n[2]! * this.t3[2]!) / n[1]!;
          if (cl < m) m = cl;
        }
      }
      this.sole[o3] = sx; this.sole[o3 + 2] = sz;
      this.gN[o3] = n[0]!; this.gN[o3 + 1] = n[1]!; this.gN[o3 + 2] = n[2]!; this.gP[2 * k] = sx; this.gP[2 * k + 1] = sz;
      this.sole[o3 + 1] = contact ? g - m : Math.max(g + h, g - m);
      this.dbg[3 * k] = h; this.dbg[3 * k + 1] = m;
      gsum += g; gn++;
    }
    // ---- pelvis ----
    const gt = gsum / gn;
    const w = p.groundRate;
    const acc = w * w * (gt - this.gref[0]!) - 2 * w * this.gref[1]!;
    this.gref[1] = this.gref[1]! + acc * dt;
    this.gref[0] = this.gref[0]! + this.gref[1]! * dt;
    rotateInto(this.t3, 0, qh, 0, this.cpel, 0);
    const pp = this.pelvisPos, pq = this.pelvisRot;
    pp[0] = root[0]! + this.t3[0]!; pp[1] = (anchorY === anchorY ? anchorY : this.gref[0]!) + this.t3[1]!; pp[2] = root[1]! + this.t3[2]!;
    mulInto(pq, 0, qh, 0, s.pelvisRotation, 0);
    normalizeAt(pq, 0);
    // blend from the measured body
    const u = this.blendPelvis(dt);
    // the host's extra drop first (a buckling knee): the reach below measures the legs from the lowered pelvis (added on
    // top of a reach drop computed without it, both lowered the pelvis for the same over-extension, and the reach drop's
    // fast filter swung back when that foot lifted: a 0.55 m/s step in the pelvis velocity, measured)
    pp[1] = pp[1]! - this.extraDrop;
    // reach: lower the pelvis where a planted leg would over-extend
    let drop = 0;
    for (let k = 0; k < 2; k++) {
      if (this.planted[k] === 0) continue;
      const ik = this.ik[k]!;
      ik.hipWorld(pp, 0, pq, 0, this.hip, 0);
      rotateInto(this.t3, 0, this.footQ, 4 * k, ik.soleOffset, 0);
      const ax = this.sole[3 * k]! - this.t3[0]!, ay = this.sole[3 * k + 1]! - this.t3[1]!, az = this.sole[3 * k + 2]! - this.t3[2]!;
      const L = p.maxLegExtension * (ik.thighLength + ik.shinLength);
      const hx = this.hip[0]! - ax, hz = this.hip[2]! - az, hy = this.hip[1]! - ay;
      const hor2 = hx * hx + hz * hz;
      this.dbg[3 * k + 2] = Math.sqrt(hor2 + hy * hy) / (ik.thighLength + ik.shinLength);
      if (hor2 + hy * hy > L * L && hor2 < L * L) { const d = hy - Math.sqrt(L * L - hor2); if (d > drop) drop = d; }
    }
    // the drop is followed with a fast critically damped filter (a step change would pop the pelvis), capped
    if (drop > DROP_MAX) drop = DROP_MAX;
    const wd = 25, ad = wd * wd * (drop - this.drop[0]!) - 2 * wd * this.drop[1]!;
    this.drop[1] = this.drop[1]! + ad * dt;
    this.drop[0] = Math.max(0, this.drop[0]! + this.drop[1]! * dt);
    pp[1] = pp[1]! - this.drop[0]!;
    // a planted foot the leg cannot reach any more (the clip's stance outlasts the leg) is released: it lifts early
    for (let k = 0; k < 2; k++) {
      if (this.planted[k] === 0) continue;
      const ik = this.ik[k]!;
      ik.hipWorld(pp, 0, pq, 0, this.hip, 0);
      rotateInto(this.t3, 0, this.footQ, 4 * k, ik.soleOffset, 0);
      const dx = this.hip[0]! - this.sole[3 * k]! + this.t3[0]!, dy = this.hip[1]! - this.sole[3 * k + 1]! + this.t3[1]!, dz = this.hip[2]! - this.sole[3 * k + 2]! + this.t3[2]!;
      if (Math.sqrt(dx * dx + dy * dy + dz * dz) > (ik.thighLength + ik.shinLength) * RELEASE_EXT) {
        this.planted[k] = 0; this.edge[k] = 9;
        if (s.contact[k]! > 0.5) this.canPlant[k] = 0;
      }
    }
    this.dbg[6] = drop; this.dbg[7] = this.drop[0]!;
    // ---- pose ----
    const pose = this.pose, sp = s.pose, J = rig.jointCount;
    for (let j = 0; j < J; j++) {
      if (this.legJoint[j] === 1) continue;
      const o = 4 * j;
      if (s.weight[j]! > 0) { pose[o] = sp[o]!; pose[o + 1] = sp[o + 1]!; pose[o + 2] = sp[o + 2]!; pose[o + 3] = sp[o + 3]!; }
      else { pose[o] = 0; pose[o + 1] = 0; pose[o + 2] = 0; pose[o + 3] = 1; }
      if (u < 1) slerpInto(pose, o, this.bPose, o, pose, o, u);
    }
    for (let k = 0; k < 2; k++) {
      rotateInto(this.knee, 0, this.footQ, 4 * k, FWD, 0);
      this.ik[k]!.solve(pp, 0, pq, 0, this.sole, 3 * k, this.footQ, 4 * k, this.knee, 0, pose, true, 0.999);
    }
    if (this.additive) this.additive(pose, qh);
    splitPairs(pose, this.pairL, this.pairF);
    forwardKinematics(rig, pose, pp, pq, this.targets, PS);
    // Joint-limit clamping in the IK (an ankle at its dorsiflexion limit in a deep stance) rotates the foot about the ankle
    // and moves the sole: a planted foot then slides and dips a toe or heel below the ground. Keep the planted foot's
    // contact corner where it was meant to be with the rotation the leg can reach, and lift any corner below the ground.
    for (let it = 0; it < 3; it++) {
      let redo = false;
      for (let k = 0; k < 2; k++) {
        const o3 = 3 * k, o4 = 4 * k, fo = PS * this.feet[k]!, t = this.targets;
        this.soleOf(t, PS, this.feet[k]!, this.t3, 0);
        const ex = this.t3[0]! - this.sole[o3]!, ey = this.t3[1]! - this.sole[o3 + 1]!, ez = this.t3[2]! - this.sole[o3 + 2]!;
        if (this.planted[k] === 1 && ex * ex + ey * ey + ez * ez > 4e-6) {
          // desired contact corner (lowest corner of the wanted rotation), then the reachable rotation's lowest corner on it
          this.corner(this.footQ, o4, k, -1, this.cw);
          const pdx = this.sole[o3]! + this.cw[0]!, pdz = this.sole[o3 + 2]! + this.cw[2]!, idx = this.cw[4]!;
          for (let c = 0; c < 4; c++) this.footQ[o4 + c] = t[fo + 3 + c]!;
          this.corner(this.footQ, o4, k, idx, this.cw);
          this.sole[o3] = pdx - this.cw[0]!; this.sole[o3 + 2] = pdz - this.cw[2]!;
          this.sole[o3 + 1] = this.ground[k]! - this.cw[3]!;
          redo = true;
        } else {
          const cl = this.clearance(k);
          if (cl < -0.001) { this.sole[o3 + 1] = this.sole[o3 + 1]! - cl; redo = true; } else continue;
        }
        rotateInto(this.knee, 0, this.footQ, o4, FWD, 0);
        this.ik[k]!.solve(pp, 0, pq, 0, this.sole, o3, this.footQ, o4, this.knee, 0, pose, true, 0.999);
      }
      if (!redo) break;
      forwardKinematics(rig, pose, pp, pq, this.targets, PS);
    }
  }

  /** The blend from the measured body (startBlend) applied to pelvisPos / pelvisRot; returns its weight u (1 = done). */
  private blendPelvis(dt: number): number {
    if (!(this.blendDur > 0 && this.blendT < this.blendDur)) return 1;
    const pp = this.pelvisPos, pq = this.pelvisRot;
    this.blendT += dt;
    const x = Math.min(1, this.blendT / this.blendDur);
    const u = x * x * (3 - 2 * x);
    const b = this.bPel;
    pp[0] = b[0]! + (pp[0]! - b[0]!) * u; pp[1] = b[1]! + (pp[1]! - b[1]!) * u; pp[2] = b[2]! + (pp[2]! - b[2]!) * u;
    slerpInto(pq, 0, b, 3, pq, 0, u);
    return u;
  }

  /** Follow mode (header): the sample's pose on its pelvis, nothing planted or solved. */
  private stepFollow(s: GaitSample, dt: number, anchorY: number): void {
    const rig = this.rig, root = this.root, qh = this.qh;
    this.clipFeet(s);
    let base = anchorY;
    if (!(base === base)) {
      // no ground height from the source: the filtered ground under the root
      const g = this.probe(root[0]!, root[1]!, this.gref[0]!);
      const gt = g === g ? g : this.gref[0]!, w = this.params.groundRate;
      const acc = w * w * (gt - this.gref[0]!) - 2 * w * this.gref[1]!;
      this.gref[1] = this.gref[1]! + acc * dt;
      this.gref[0] = this.gref[0]! + this.gref[1]! * dt;
      base = this.gref[0]!;
    }
    rotateInto(this.t3, 0, qh, 0, this.cpel, 0);
    const pp = this.pelvisPos, pq = this.pelvisRot;
    pp[0] = root[0]! + this.t3[0]!; pp[1] = base + this.t3[1]!; pp[2] = root[1]! + this.t3[2]!;
    mulInto(pq, 0, qh, 0, s.pelvisRotation, 0);
    normalizeAt(pq, 0);
    const u = this.blendPelvis(dt);
    const pose = this.pose, sp = s.pose, J = rig.jointCount;
    for (let j = 0; j < J; j++) {
      const o = 4 * j;
      if (s.weight[j]! > 0) { pose[o] = sp[o]!; pose[o + 1] = sp[o + 1]!; pose[o + 2] = sp[o + 2]!; pose[o + 3] = sp[o + 3]!; }
      else { pose[o] = 0; pose[o + 1] = 0; pose[o + 2] = 0; pose[o + 3] = 1; }
      if (u < 1) slerpInto(pose, o, this.bPose, o, pose, o, u);
    }
    if (this.additive) this.additive(pose, qh);
    splitPairs(pose, this.pairL, this.pairF);
    forwardKinematics(rig, pose, pp, pq, this.targets, PS);
    for (let k = 0; k < 2; k++) {
      this.planted[k] = s.contact[k]! > 0.5 ? 1 : 0;
      this.soleOf(this.targets, PS, this.feet[k]!, this.sole, 3 * k);
      const fo = PS * this.feet[k]!;
      for (let c = 0; c < 4; c++) this.footQ[4 * k + c] = this.targets[fo + 3 + c]!;
    }
    this.dbg.fill(0);
  }
}

const FWD = Float64Array.of(0, 0, 1);

function wrap(a: number): number {
  if (a > Math.PI || a <= -Math.PI) a -= 2 * Math.PI * Math.floor((a + Math.PI) / (2 * Math.PI));
  return a;
}

/** Split spine: each joint of a leader / follower pair gets sqrt(D_l · D_f) (as muscles.ts splitSpine). */
function splitPairs(pose: PoseArray, pairL: Int32Array, pairF: Int32Array): void {
  for (let i = 0; i < pairL.length; i++) {
    const a = 4 * pairL[i]!, b = 4 * pairF[i]!;
    const ax = pose[a]!, ay = pose[a + 1]!, az = pose[a + 2]!, aw = pose[a + 3]!;
    const bx = pose[b]!, by = pose[b + 1]!, bz = pose[b + 2]!, bw = pose[b + 3]!;
    let x = aw * bx + ax * bw + ay * bz - az * by;
    let y = aw * by - ax * bz + ay * bw + az * bx;
    let z = aw * bz + ax * by - ay * bx + az * bw;
    let w = aw * bw - ax * bx - ay * by - az * bz;
    const n = Math.sqrt(x * x + y * y + z * z + w * w);
    if (n > 1e-9) { x /= n; y /= n; z /= n; w /= n; } else { x = 0; y = 0; z = 0; w = 1; }
    if (w < 0) { x = -x; y = -y; z = -z; w = -w; }
    const m = Math.sqrt(x * x + y * y + z * z + (1 + w) * (1 + w));
    x /= m; y /= m; z /= m; w = (1 + w) / m;
    pose[a] = x; pose[a + 1] = y; pose[a + 2] = z; pose[a + 3] = w;
    pose[b] = x; pose[b + 1] = y; pose[b + 2] = z; pose[b + 3] = w;
  }
}
