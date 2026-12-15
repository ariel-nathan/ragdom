/**
 * GetUpPlayer: plays one get-up clip (a GetUpPoseSource) on a body, as the KinematicClipProvider of
 * AnimatedLocomotion.playClip. Per step:
 *   1. clip time: during the blend-in the clip advances at a rate ramping from blendRate0 to 1 (the motion starts
 *      gently while the body is still being blended into it), then at 1;
 *   2. root to the world: the clip frame is turned to the alignment heading (yaw) and placed at the alignment origin
 *      (select.ts: matched to the resting body), on the ground plane measured at the start; while the clip's trunk lies
 *      (all fours, lying) the body is also tilted with the ground's slope (weight from the trunk's lean), upright phases
 *      stay vertical;
 *   3. joint pose from the clip; a disabled arm is held in a guard pose; the additive (flinch) layer;
 *   4. ground fit: the flagged contacts (or, with none, the lowest part) are put on the ground plane;
 *   5. contacts: a hand or foot whose flag rises is locked where it touched down (its height re-measured with a ray), and
 *      held there by IK (arm solver, analytic leg IK) while flagged; released over releaseTime;
 *   6. blend-in (first blendTime s): joint-space blend from the measured pose (joint rotations, pelvis position and
 *      rotation) to the clip pose; an arm trapped under the trunk at the start is instead slid out along the ground beside
 *      the shoulder and then into the clip's arm (arm solver, which keeps the arm out of the body);
 *   7. forward kinematics to the part targets; a final guard lifts the body if any part is below the ground plane (the
 *      start allows the measured penetration, fading out with the blend).
 * Measured (stats): worst ground penetration and the guard lifts, the largest per-step part speed during the blend and
 * after, the first-step position jump, and the slip of locked hands / feet.
 * Allocation-free per step.
 */
import type { QueryFilter, QueryHit } from '../../../backend/types.js';
import { STATE_STRIDE, type Vec3 } from '../../../core/types.js';
import type { RigInfo } from '../../../rig/types.js';
import { hypot2, hypot3 } from '../../../core/math.js';
import { writeJointDofs } from '../../anatomy.js';
import { ArmSolver, ARM_DOFS } from '../../ik/armSolver.js';
import { createLegIk, type LegIk } from '../../ik/leg.js';
import { forwardKinematics, jointWorldPosition } from '../../kinematics.js';
import { mulInto, normalizeAt, rotateInto, slerpInto, slerpRun, smoothstep01 } from '../../quat.js';
import type { KinematicClipProvider } from '../locomotion/animated/animatedLocomotion.js';
import { measurePose } from '../falls/fall.js';
import { createGetUpSample, type GetUpPoseSource, type GetUpSample } from './clip.js';
import { partClearance, partShapes } from './geom.js';

const PS = 7;
const DEBUG = typeof process !== 'undefined' && !!process.env?.GU_DEBUG;
const DEG = Math.PI / 180;
/** Hand centre height kept above the ground plane while it moves free (m). */
const HAND_CLEAR = 0.05;
/** A free hand / foot (and forearm / shin) is kept this far above the ground plane (m). */
const LIFT_MARGIN = 0.003;
/** Largest change of the arm's joint vector (norm, rad) per step while the arm follows its blend path. */
const MAX_DQ = 0.06;
const UP = Float64Array.of(0, 1, 0);
const FWD = Float64Array.of(0, 0, 1);

export interface GroundQueryLike {
  raycast(origin: Vec3, direction: Vec3, maxDistance: number, out: QueryHit, filter?: QueryFilter): boolean;
}

export interface GetUpPlayerParams {
  /** Blend from the measured body into the clip (s). */
  blendTime: number;
  /** Clip rate at the start of the blend (ramps to 1 over blendTime). */
  blendRate0: number;
  /** Release of a locked hand / foot after its flag drops (s). */
  releaseTime: number;
  /** Playback speed (1 = authored). */
  timeScale: number;
}

/** Arm give-back at the end of the blend-in: share of the blend it takes, least / most / per radian of joint-space gap. */
const BACK_MIN = 0.3;
const BACK_MAX = 0.8;
const BACK_PER_RAD = 0.5;

export const GETUP_PLAYER_PARAMS: GetUpPlayerParams = { blendTime: 0.9, blendRate0: 0.25, releaseTime: 0.15, timeScale: 1 };

/** Where and how to play: from select.ts. */
export interface GetUpPlacement {
  source: GetUpPoseSource;
  /** World = Ry(yaw) · clip (rad). */
  yaw: number;
  /** World x, z of the clip frame's origin. */
  ox: number;
  oz: number;
  /** Ground plane: height at (ox, oz) and unit normal. */
  groundY: number;
  readonly normal: Float64Array;
  /** Disabled arm (-1 none, 0 left, 1 right): held in a guard pose, its hand never bears weight. */
  disabledArm: number;
  /** End at this clip time and hold (a variant that ends kneeling); Infinity = play to the end. */
  holdAt: number;
}

export function createPlacement(): GetUpPlacement {
  return { source: null as unknown as GetUpPoseSource, yaw: 0, ox: 0, oz: 0, groundY: 0, normal: Float64Array.of(0, 1, 0), disabledArm: -1, holdAt: Number.POSITIVE_INFINITY };
}

export interface GetUpPlayerStats {
  /** Largest part position change between the measured body and the first target (m). */
  firstStepJump: number;
  /** Largest per-step part speed (|Δ target| / dt) during the blend-in and after it (m/s). */
  blendMaxSpeed: number;
  playMaxSpeed: number;
  /** Deepest part below the ground plane in the targets (m, ≥ 0) during the blend and after (after the guard). */
  blendPenetration: number;
  playPenetration: number;
  /** Largest guard lift (what the raw pose would have penetrated), blend / play (m). */
  blendGuardLift: number;
  playGuardLift: number;
  /** Largest per-step horizontal movement of a fully locked hand / foot (m per step). */
  slipHand: number;
  slipFoot: number;
  /** Arms found trapped under the trunk at the start (bit 0 left, bit 1 right). */
  trapped: number;
}

export class GetUpPlayer implements KinematicClipProvider {
  readonly rig: RigInfo;
  readonly params: GetUpPlayerParams;
  readonly targets: Float64Array;
  readonly pose: Float32Array;
  additive: ((pose: Float32Array) => void) | null = null;
  readonly stats: GetUpPlayerStats = { firstStepJump: 0, blendMaxSpeed: 0, playMaxSpeed: 0, blendPenetration: 0, playPenetration: 0, blendGuardLift: 0, playGuardLift: 0, slipHand: 0, slipFoot: 0, trapped: 0 };
  readonly placement: GetUpPlacement = createPlacement();
  /** Clip time (s) and time since begin (s). */
  t = 0;
  elapsed = 0;
  /** Stage index of the clip at the current time (-1 before the first). */
  stage = -1;
  private readonly world: GroundQueryLike;
  private readonly smp: GetUpSample;
  private readonly prevTargets: Float64Array;
  private readonly fkSt: Float64Array;
  // measured start
  private readonly m0Pose: Float32Array;
  private readonly m0Pos = new Float64Array(3);
  private readonly m0Rot = new Float64Array(4);
  private m0Pen = 0;
  private readonly m0Res: Float64Array;
  private readonly m0Hand = new Float64Array(6);
  private readonly m0Foot = new Float64Array(6);
  private readonly m0FootQ = new Float64Array(8);
  private readonly clipFoot = new Float64Array(6);
  private readonly clipFootQ = new Float64Array(8);
  private readonly legTmp = new Float32Array(12);
  // root of the clip pose in the world
  private readonly rootPos = new Float64Array(3);
  private readonly rootRot = new Float64Array(4);
  private readonly yawQ = new Float64Array(4);
  private readonly tiltQ = new Float64Array(4);
  private readonly tq = new Float64Array(8);
  private readonly tv = new Float64Array(6);
  /** Blend progress at which each arm began to go back to the clip pose (-1: not yet). */
  private readonly backStart = new Float64Array([-1, -1]);
  private readonly blendRot = new Float64Array(4);
  private readonly blendPos = new Float64Array(3);
  private readonly side3 = new Float64Array(6);
  // contact locks: 0 handL, 1 handR, 2 footL, 3 footR
  private readonly lockOn = new Uint8Array(4);
  private readonly lockW = new Float64Array(4);
  private readonly lockPos = new Float64Array(12);
  private readonly lockRot = new Float64Array(16);
  private readonly lockLast = new Float64Array(12);
  private readonly arms: [ArmSolver, ArmSolver];
  private readonly legs: [LegIk, LegIk];
  private readonly q = new Float64Array(ARM_DOFS);
  private readonly qRef = new Float64Array(ARM_DOFS);
  private readonly qTmp = new Float64Array(ARM_DOFS);
  private readonly qPrev = new Float64Array(ARM_DOFS);
  private readonly qW = new Float64Array(ARM_DOFS).fill(0.03);
  private readonly trapQ = [new Float64Array(ARM_DOFS), new Float64Array(ARM_DOFS)];
  private readonly ikPt = new Float64Array(3);
  private readonly ikQ = new Float64Array(4);
  private readonly kneeDir = new Float64Array(3);
  private readonly jHip = new Float64Array(3);
  private readonly jKnee = new Float64Array(3);
  private readonly jAnkle = new Float64Array(3);
  private readonly legJ: Int32Array;
  private readonly palm = new Float64Array(3);
  private readonly handP: [number, number];
  private readonly footP: [number, number];
  private readonly shinP: [number, number];
  private readonly armJoints: [Int32Array, Int32Array];
  private readonly guard: Float32Array;
  private readonly trunkParts: Int32Array;
  private readonly armParts: [Int32Array, Int32Array];
  private readonly hit: QueryHit = { body: -1, userData: -1, distance: 0, point: [0, 0, 0], normal: [0, 1, 0] };
  private readonly rayO: [number, number, number] = [0, 0, 0];
  private readonly rayD: Vec3 = [0, -1, 0];
  private readonly filter: QueryFilter = { layers: ['world', 'prop'] };
  private trapped = 0;
  private readonly shapes: ReturnType<typeof partShapes>;
  private started = false;
  private finished = false;

  constructor(rig: RigInfo, world: GroundQueryLike, params: Partial<GetUpPlayerParams> = {}) {
    this.rig = rig;
    this.world = world;
    this.params = { ...GETUP_PLAYER_PARAMS, ...params };
    const J = rig.jointCount, P = rig.partCount;
    this.targets = new Float64Array(PS * P);
    this.prevTargets = new Float64Array(PS * P);
    this.fkSt = new Float64Array(PS * P);
    this.m0Res = new Float64Array(3 * P);
    this.pose = new Float32Array(4 * J);
    this.m0Pose = new Float32Array(4 * J);
    this.smp = createGetUpSample(rig);
    this.arms = [new ArmSolver(rig, 'left'), new ArmSolver(rig, 'right')];
    for (const a of this.arms) { a.allowPart = -1; a.margin = 0.015; }
    this.legs = [createLegIk(rig, 'l'), createLegIk(rig, 'r')];
    const pi = (n: string): number => rig.partIndex(n);
    this.handP = [pi('hand_l'), pi('hand_r')];
    this.footP = [pi('foot_l'), pi('foot_r')];
    this.shinP = [pi('shin_l'), pi('shin_r')];
    this.legJ = Int32Array.from(['hip_l', 'knee_l', 'ankle_l', 'hip_r', 'knee_r', 'ankle_r'].map((n) => rig.jointIndex(n)));
    const jn = (names: string[]): Int32Array => Int32Array.from(names.map((n) => rig.jointIndex(n)).filter((j) => j >= 0));
    this.armJoints = [jn(['clavicle_l', 'shoulder_l', 'elbow_l', 'wrist_l']), jn(['clavicle_r', 'shoulder_r', 'elbow_r', 'wrist_r'])];
    // guard pose of a disabled arm: upper arm at the side, forearm across the belly
    this.guard = new Float32Array(4 * J);
    for (let j = 0; j < J; j++) this.guard[4 * j + 3] = 1;
    const v = new Float64Array(3);
    const put = (n: string, a: number, b = 0, c = 0): void => { const j = rig.jointIndex(n); if (j < 0) return; v[0] = a * DEG; v[1] = b * DEG; v[2] = c * DEG; writeJointDofs(rig, this.guard, j, v, true); };
    put('shoulder_l', 15, 10, 40); put('shoulder_r', 15, 10, 40); put('elbow_l', 100); put('elbow_r', 100);
    const trunk: number[] = [];
    for (let i = 0; i < P; i++) { const r = rig.partRegion[i]; if (r === 'pelvis' || r === 'spine') trunk.push(i); }
    this.trunkParts = Int32Array.from(trunk);
    this.armParts = [Int32Array.from([pi('upperarm_l'), pi('forearm_l'), pi('hand_l')]), Int32Array.from([pi('upperarm_r'), pi('forearm_r'), pi('hand_r')])];
    this.shapes = partShapes(rig);
  }

  get name(): string { return this.placement.source?.name ?? 'getUp'; }
  /** True from the clip's standTime on (a take-over then hands to the balancer). */
  get standing(): boolean { return this.started && this.t >= this.placement.source.standTime; }
  /** True when the clip has been played to its end (or to its hold point). */
  get done(): boolean { return this.finished; }

  /** Ground plane height at (x, z). */
  planeY(x: number, z: number): number {
    const pl = this.placement, n = pl.normal;
    return pl.groundY - (n[0]! * (x - pl.ox) + n[2]! * (z - pl.oz)) / Math.max(0.2, n[1]!);
  }

  /** Reset the statistics (begin does). */
  private resetStats(): void {
    const s = this.stats;
    s.firstStepJump = 0; s.blendMaxSpeed = 0; s.playMaxSpeed = 0; s.blendPenetration = 0; s.playPenetration = 0;
    s.blendGuardLift = 0; s.playGuardLift = 0; s.slipHand = 0; s.slipFoot = 0; s.trapped = 0;
  }

  begin(states: Float32Array): void {
    const rig = this.rig, P = rig.partCount, pl = this.placement;
    if (!pl.source) throw new Error('GetUpPlayer: no placement');
    this.resetStats();
    measurePose(rig, states, this.m0Pose);
    const ps = STATE_STRIDE * rig.pelvis;
    for (let k = 0; k < 3; k++) this.m0Pos[k] = states[ps + k]!;
    for (let k = 0; k < 4; k++) this.m0Rot[k] = states[ps + 3 + k]!;
    normalizeAt(this.m0Rot, 0);
    // previous targets = the measured part poses (the first step's jump and speeds are measured against them)
    let pen = 0;
    const n = pl.normal;
    for (let i = 0; i < P; i++) {
      const so = STATE_STRIDE * i, o = PS * i;
      for (let k = 0; k < 7; k++) this.prevTargets[o + k] = states[so + k]!;
      const c = partClearance(rig, this.prevTargets, PS, i, states[so]!, this.planeY(states[so]!, states[so + 2]!), states[so + 2]!, n[0]!, n[1]!, n[2]!);
      if (c < pen) pen = c;
    }
    this.m0Pen = pen;
    // residual of each part between the body as measured and the measured joint pose put through FK (the joints of a
    // limp or pressed body sit apart by up to a few cm): added back, fading out with the blend, so the first step
    // starts exactly where the body is
    forwardKinematics(rig, this.m0Pose, this.m0Pos, this.m0Rot, this.fkSt, PS);
    for (let i = 0; i < P; i++) {
      const so = STATE_STRIDE * i, o = PS * i;
      for (let k = 0; k < 3; k++) this.m0Res[3 * i + k] = states[so + k]! - this.fkSt[o + k]!;
    }
    // arms trapped under the trunk: a forearm or hand below a trunk part that lies over it
    this.trapped = 0;
    for (let a = 0; a < 2; a++) {
      const ap = this.armParts[a]!;
      for (let k = 1; k < ap.length && (this.trapped & (1 << a)) === 0; k++) {
        const o = STATE_STRIDE * ap[k]!;
        for (let m = 0; m < this.trunkParts.length; m++) {
          const to = STATE_STRIDE * this.trunkParts[m]!;
          const dx = states[to]! - states[o]!, dz = states[to + 2]! - states[o + 2]!, dy = states[to + 1]! - states[o + 1]!;
          if (dx * dx + dz * dz < 0.13 * 0.13 && dy > 0.03) { this.trapped |= 1 << a; break; }
        }
      }
      const ho = STATE_STRIDE * this.handP[a]!;
      this.m0Hand[3 * a] = states[ho]!; this.m0Hand[3 * a + 1] = states[ho + 1]!; this.m0Hand[3 * a + 2] = states[ho + 2]!;
      const fo = STATE_STRIDE * this.footP[a]!;
      for (let k = 0; k < 3; k++) this.m0Foot[3 * a + k] = states[fo + k]!;
      for (let k = 0; k < 4; k++) this.m0FootQ[4 * a + k] = states[fo + 3 + k]!;
    }
    this.stats.trapped = this.trapped;
    // yaw quaternion
    this.yawQ[0] = 0; this.yawQ[1] = Math.sin(0.5 * pl.yaw); this.yawQ[2] = 0; this.yawQ[3] = Math.cos(0.5 * pl.yaw);
    // full tilt: shortest rotation from up to the ground normal
    const nx = n[0]!, ny = n[1]!, nz = n[2]!;
    const w = 1 + ny;
    if (w < 1e-6) { this.tiltQ[0] = 1; this.tiltQ[1] = 0; this.tiltQ[2] = 0; this.tiltQ[3] = 0; }
    else { this.tiltQ[0] = nz; this.tiltQ[1] = 0; this.tiltQ[2] = -nx; this.tiltQ[3] = w; normalizeAt(this.tiltQ, 0); }
    this.lockOn.fill(0); this.lockW.fill(0);
    this.t = 0; this.elapsed = 0; this.stage = -1; this.backStart[0] = -1; this.backStart[1] = -1;
    this.started = true; this.finished = false;
    for (let a = 0; a < 2; a++) this.arms[a]!.readPose(this.m0Pose, this.trapQ[a]!);
  }

  step(dt: number): boolean {
    const rig = this.rig, pl = this.placement, src = pl.source, prm = this.params, smp = this.smp, P = rig.partCount;
    const J = rig.jointCount;
    this.elapsed += dt;
    const bt = prm.blendTime;
    const ub = bt > 0 ? Math.min(1, this.elapsed / bt) : 1;
    const rate = prm.blendRate0 + (1 - prm.blendRate0) * smoothstep01(ub);
    const tEnd = Math.min(src.duration, pl.holdAt);
    this.t = Math.min(tEnd, this.t + rate * prm.timeScale * dt);
    src.sample(this.t, smp);
    this.stage = smp.stage;
    // ---- 2. root to the world
    const rp = smp.rootPosition, tq = this.tq, tv = this.tv;
    mulInto(this.rootRot, 0, this.yawQ, 0, smp.rootRotation, 0);
    // lean of the clip's trunk: up axis of the root in the clip frame
    rotateInto(tv, 0, smp.rootRotation, 0, UP, 0);
    const lie = Math.max(0, Math.min(1, (0.8 - tv[1]!) / 0.5));
    // tilt by lie·(full tilt)
    tq[0] = 0; tq[1] = 0; tq[2] = 0; tq[3] = 1;
    slerpInto(tq, 4, tq, 0, this.tiltQ, 0, lie);
    mulInto(this.rootRot, 0, tq, 4, this.rootRot, 0);
    normalizeAt(this.rootRot, 0);
    tv[0] = rp[0]!; tv[1] = 0; tv[2] = rp[2]!;
    rotateInto(tv, 3, this.yawQ, 0, tv, 0);
    const gx = pl.ox + tv[3]!, gz = pl.oz + tv[5]!;
    // ground point under the root, then the height above it along the tilted up axis
    tv[0] = 0; tv[1] = rp[1]!; tv[2] = 0;
    rotateInto(tv, 3, tq, 4, tv, 0);
    this.rootPos[0] = gx + tv[3]!; this.rootPos[1] = this.planeY(gx, gz) + tv[4]!; this.rootPos[2] = gz + tv[5]!;
    // ---- 3. joint pose
    const pose = this.pose;
    pose.set(smp.pose);
    if (pl.disabledArm >= 0) {
      const js = this.armJoints[pl.disabledArm]!;
      for (let k = 0; k < js.length; k++) { const o = 4 * js[k]!; for (let c = 0; c < 4; c++) pose[o + c] = this.guard[o + c]!; }
    }
    this.additive?.(pose);
    // ---- 4. ground fit
    const st = this.fkSt, n = pl.normal;
    forwardKinematics(rig, pose, this.rootPos, this.rootRot, st, PS);
    if (lie < 1 && n[1]! < 0.9999) this.shearFeet(st, 1 - lie, gx, gz);
    let fit = Infinity, any = false;
    for (let c = 0; c < 6; c++) {
      if (smp.contact[c]! < 0.5) continue;
      if (c < 2 && pl.disabledArm === c) continue;
      const part = c < 2 ? this.handP[c]! : c < 4 ? rig.partIndex(c === 2 ? 'shin_l' : 'shin_r') : this.footP[c - 4]!;
      this.clearance(st, part);
      if (this.cl[0]! < fit) fit = this.cl[0]!;
      any = true;
    }
    if (!any) for (let i = 0; i < P; i++) { this.clearance(st, i); if (this.cl[0]! < fit) fit = this.cl[0]!; }
    if (Number.isFinite(fit) && Math.abs(fit) > 1e-5) this.shift(st, -fit / Math.max(0.2, n[1]!));
    // ---- 5. contacts: lock, IK
    this.contacts(st, dt);
    this.liftFree(st);
    // ---- 6. blend-in
    const pelX = st[PS * rig.pelvis]!, pelY = st[PS * rig.pelvis + 1]!, pelZ = st[PS * rig.pelvis + 2]!;
    let w = 1;
    if (ub < 1) {
      w = smoothstep01(ub);
      // the clip hand positions (targets of a trapped arm's second half)
      for (let a = 0; a < 2; a++) { const o = PS * this.handP[a]!; tv[3 * a] = st[o]!; tv[3 * a + 1] = st[o + 1]!; tv[3 * a + 2] = st[o + 2]!; }
      for (let a = 0; a < 2; a++) {
        const o = PS * this.footP[a]!;
        for (let k = 0; k < 3; k++) this.clipFoot[3 * a + k] = st[o + k]!;
        for (let k = 0; k < 4; k++) this.clipFootQ[4 * a + k] = st[o + 3 + k]!;
      }
      slerpRun(pose, 0, this.m0Pose, 0, pose, 0, J, w);
      // root: the clip pose's pelvis (after the ground fit and IK) blended from the measured one
      const br = this.blendRot, bp = this.blendPos;
      for (let k = 0; k < 4; k++) br[k] = st[PS * rig.pelvis + 3 + k]!;
      slerpInto(br, 0, this.m0Rot, 0, br, 0, w);
      bp[0] = this.m0Pos[0]! + (pelX - this.m0Pos[0]!) * w;
      bp[1] = this.m0Pos[1]! + (pelY - this.m0Pos[1]!) * w;
      bp[2] = this.m0Pos[2]! + (pelZ - this.m0Pos[2]!) * w;
      forwardKinematics(rig, pose, bp, br, st, PS);
      this.blendArms(st, ub, br);
      this.blendLegs(st, ub, br);
      const r = 1 - w, res = this.m0Res;
      for (let i = 0; i < P; i++) { const o = PS * i; st[o] = st[o]! + res[3 * i]! * r; st[o + 1] = st[o + 1]! + res[3 * i + 1]! * r; st[o + 2] = st[o + 2]! + res[3 * i + 2]! * r; }
    }
    // ---- 7. guard: no part below the ground plane (the measured start penetration allowed, fading with the blend)
    const allow = this.m0Pen * (1 - w);
    let low = Infinity, lowI = -1;
    for (let i = 0; i < P; i++) { this.clearance(st, i); if (this.cl[0]! < low) { low = this.cl[0]!; lowI = i; } }
    if (DEBUG && (low < allow - 0.005 || (ub < 1 && ub > 0.25 && ub < 0.5))) console.log(`gu lift t=${this.t.toFixed(2)} ub=${ub.toFixed(2)} part=${rig.partNames[lowI]} low=${low.toFixed(3)} allow=${allow.toFixed(3)}`);
    let lift = 0;
    if (low < allow - 1e-4) { lift = (allow - low) / Math.max(0.2, n[1]!); this.shift(st, lift); low = allow; }
    const blend = ub < 1;
    const s = this.stats;
    if (blend) { if (lift > s.blendGuardLift) s.blendGuardLift = lift; if (-low > s.blendPenetration) s.blendPenetration = -low; }
    else { if (lift > s.playGuardLift) s.playGuardLift = lift; if (-low > s.playPenetration) s.playPenetration = -low; }
    // speeds, the first jump
    let vmax = 0, vI = -1;
    for (let i = 0; i < P; i++) {
      const o = PS * i;
      const d = hypot3(st[o]! - this.prevTargets[o]!, st[o + 1]! - this.prevTargets[o + 1]!, st[o + 2]! - this.prevTargets[o + 2]!);
      if (d > vmax) { vmax = d; vI = i; }
    }
    if (DEBUG && vmax / dt > 2.5) console.log(`gu speed t=${this.t.toFixed(2)} ub=${ub.toFixed(2)} part=${rig.partNames[vI]} v=${(vmax / dt).toFixed(2)}`);
    if (this.elapsed <= dt + 1e-9) s.firstStepJump = vmax;
    vmax /= dt;
    if (blend) { if (vmax > s.blendMaxSpeed) s.blendMaxSpeed = vmax; } else if (vmax > s.playMaxSpeed) s.playMaxSpeed = vmax;
    this.targets.set(st);
    this.prevTargets.set(st);
    // the muscles hold the final joint pose
    const done = this.t >= tEnd && ub >= 1;
    if (done && pl.holdAt >= src.duration) this.finished = true;
    if (done && pl.holdAt < src.duration) { this.finished = true; return true; }
    return !done;
  }

  /**
   * The legs during the blend, as the arms: each foot follows a path from where it lay to the clip's foot (rotation slerped),
   * lifted over the ground on an arc (0.1 m when either end is near the ground) and never with its origin below 6 cm above
   * the plane, solved by the leg IK (knee kept in its current bend plane); faded in over the first 20 % of the blend and back
   * into the clip pose over the last 30 %. A joint-space blend swings a foot through the floor when the legs lay folded.
   */
  private blendLegs(st: Float64Array, ub: number, rootRot: Float64Array): void {
    const rig = this.rig, pp = this.ikPt, fq = this.ikQ, pose = this.pose, pel = PS * rig.pelvis, tmp = this.legTmp;
    const back = smoothstep01((ub - 0.7) / 0.3);
    const mix = 1 - smoothstep01(ub / 0.2) * (1 - back);
    if (mix >= 1) return;
    const u = smoothstep01(ub);
    for (let side = 0; side < 2; side++) {
      if (this.lockW[2 + side]! > 0) continue;
      const sx = this.m0Foot[3 * side]!, sy = this.m0Foot[3 * side + 1]!, sz = this.m0Foot[3 * side + 2]!;
      const ex = this.clipFoot[3 * side]!, ey = this.clipFoot[3 * side + 1]!, ez = this.clipFoot[3 * side + 2]!;
      const gs = sy - this.planeY(sx, sz), ge = ey - this.planeY(ex, ez);
      const lift = gs < 0.2 || ge < 0.2 ? 0.1 : 0;
      pp[0] = sx + (ex - sx) * u; pp[2] = sz + (ez - sz) * u;
      pp[1] = sy + (ey - sy) * u + lift * Math.sin(Math.PI * u);
      const fl = this.planeY(pp[0]!, pp[2]!) + 0.06;
      if (pp[1]! < fl && lift > 0) pp[1] = fl;
      slerpInto(fq, 0, this.m0FootQ, 4 * side, this.clipFootQ, 4 * side, u);
      // keep the blended pose of the three joints, solve, mix
      const js = 3 * side;
      for (let k = 0; k < 3; k++) { const o = 4 * this.legJ[js + k]!; for (let c = 0; c < 4; c++) tmp[4 * k + c] = pose[o + c]!; }
      this.soleOf(side, pp, fq, this.tv);
      this.kneeOf(st, side);
      this.legs[side]!.solve(st, pel, st, pel + 3, this.tv, 0, fq, 0, this.kneeDir, 0, pose, true, 0.999);
      if (mix > 0) for (let k = 0; k < 3; k++) { const o = 4 * this.legJ[js + k]!; slerpInto(pose, o, pose, o, tmp, 4 * k, mix); }
    }
    forwardKinematics(rig, pose, this.rootPosOf(st), rootRot, st, PS);
  }

  /**
   * On a slope the upright phases of a clip (not tilted with the ground) stand on the plane through the root's ground point:
   * each foot is moved up or down by the plane's height difference between under it and under the root (weight w = how
   * upright the clip is), by the leg IK, so a foot behind the body on the uphill side does not go into the slope.
   */
  private shearFeet(st: Float64Array, w: number, gx: number, gz: number): void {
    const rig = this.rig, pp = this.ikPt, fq = this.ikQ, pel = PS * rig.pelvis;
    const y0 = this.planeY(gx, gz);
    let any = false;
    for (let side = 0; side < 2; side++) {
      const o = PS * this.footP[side]!;
      const dy = w * (this.planeY(st[o]!, st[o + 2]!) - y0);
      if (Math.abs(dy) < 1e-4) continue;
      for (let k = 0; k < 4; k++) fq[k] = st[o + 3 + k]!;
      pp[0] = st[o]!; pp[1] = st[o + 1]! + dy; pp[2] = st[o + 2]!;
      this.soleOf(side, pp, fq, this.tv);
      this.kneeOf(st, side);
      this.legs[side]!.solve(st, pel, st, pel + 3, this.tv, 0, fq, 0, this.kneeDir, 0, this.pose, true, 0.999);
      any = true;
    }
    if (any) forwardKinematics(rig, this.pose, this.rootPosOf(st), this.rootRotOf(st), st, PS);
  }

  /**
   * Free (unlocked) hands and feet whose end or distal segment (forearm, shin) would go below the ground plane are lifted
   * clear by their IK (as the bake does on flat ground; here also for the slope, where the plane under an upright clip cuts
   * into the uphill side). Keeps the guard from lifting the whole body.
   */
  private liftFree(st: Float64Array): void {
    const rig = this.rig, pose = this.pose, n = this.placement.normal, pp = this.ikPt, ny = Math.max(0.2, n[1]!);
    for (let e = 0; e < 4; e++) {
      if (this.lockW[e]! > 0) continue;
      const isHand = e < 2, side = e & 1;
      const end = isHand ? this.handP[side]! : this.footP[side]!;
      const mid = isHand ? this.armParts[side]![1]! : this.shinP[side]!;
      this.clearance(st, end);
      const clEnd = this.cl[0]!;
      this.clearance(st, mid);
      const low = Math.min(clEnd, this.cl[0]!);
      if (low >= LIFT_MARGIN) continue;
      const up = (LIFT_MARGIN - low) / ny, o = PS * end;
      if (isHand) {
        if (this.placement.disabledArm === side) continue;
        const sv = this.arms[side]!;
        pp[0] = st[o]!; pp[1] = st[o + 1]! + up; pp[2] = st[o + 2]!;
        sv.readPose(pose, this.q);
        this.qPrev.set(this.q);
        sv.setTarget(st, pp, null, PS);
        sv.solve(this.q, this.qPrev, this.qW, 10);
        sv.writePose(this.q, pose);
      } else {
        const pel = PS * rig.pelvis, fq = this.ikQ;
        for (let k = 0; k < 4; k++) fq[k] = st[o + 3 + k]!;
        pp[0] = st[o]!; pp[1] = st[o + 1]! + up; pp[2] = st[o + 2]!;
        this.soleOf(side, pp, fq, this.tv);
        this.kneeOf(st, side);
        this.legs[side]!.solve(st, pel, st, pel + 3, this.tv, 0, fq, 0, this.kneeDir, 0, pose, true, 0.999);
      }
      forwardKinematics(rig, pose, this.rootPosOf(st), this.rootRotOf(st), st, PS);
    }
  }

  /**
   * Knee direction for the leg IK: where the knee of the current pose points, away from the hip–ankle line (keeps the bend
   * plane: a direction from the pelvis axes flips when the body lies); a straight leg uses the foot's forward axis.
   */
  private kneeOf(st: Float64Array, side: number): void {
    const rig = this.rig, k = this.kneeDir, h = this.jHip, n = this.jKnee, a = this.jAnkle;
    jointWorldPosition(rig, st, this.legJ[3 * side]!, h, PS);
    jointWorldPosition(rig, st, this.legJ[3 * side + 1]!, n, PS);
    jointWorldPosition(rig, st, this.legJ[3 * side + 2]!, a, PS);
    k[0] = n[0]! - 0.5 * (h[0]! + a[0]!); k[1] = n[1]! - 0.5 * (h[1]! + a[1]!); k[2] = n[2]! - 0.5 * (h[2]! + a[2]!);
    if (hypot3(k[0]!, k[1]!, k[2]!) < 0.02) rotateInto(k, 0, st, PS * this.footP[side]! + 3, FWD, 0);
  }

  /** Signed clearance of part i above the ground plane, along its normal, into this.cl[0] (a returned double is boxed). */
  private clearance(st: Float64Array, i: number): void {
    // geom.ts partClearance, inlined on Float64Array targets (the generic helper boxes its doubles: ~50 B per call)
    const o = PS * i, pl = this.placement, n = pl.normal, sh = this.shapes, d = 3 * i;
    const nx = n[0]!, ny = n[1]!, nz = n[2]!;
    const x = st[o]!, z = st[o + 2]!;
    const py = pl.groundY - (nx * (x - pl.ox) + nz * (z - pl.oz)) / (ny > 0.2 ? ny : 0.2);
    const c = ny * (st[o + 1]! - py);
    const k = sh.kind[i]!;
    if (k === 2) { this.cl[0] = c - sh.dims[d]!; return; }
    const qx = st[o + 3]!, qy = st[o + 4]!, qz = st[o + 5]!, qw = st[o + 6]!;
    // n · (R e_y)
    const dy = nx * (2 * (qx * qy - qw * qz)) + ny * (1 - 2 * (qx * qx + qz * qz)) + nz * (2 * (qy * qz + qw * qx));
    if (k === 1) { this.cl[0] = c - sh.dims[d]! * Math.abs(dy) - sh.dims[d + 1]!; return; }
    const dx = nx * (1 - 2 * (qy * qy + qz * qz)) + ny * (2 * (qx * qy + qw * qz)) + nz * (2 * (qx * qz - qw * qy));
    const dz = nx * (2 * (qx * qz + qw * qy)) + ny * (2 * (qy * qz - qw * qx)) + nz * (1 - 2 * (qx * qx + qy * qy));
    this.cl[0] = c - sh.dims[d]! * Math.abs(dx) - sh.dims[d + 1]! * Math.abs(dy) - sh.dims[d + 2]! * Math.abs(dz);
  }

  private shift(st: Float64Array, dy: number): void {
    for (let i = 0; i < this.rig.partCount; i++) st[PS * i + 1] = st[PS * i + 1]! + dy;
    this.rootPos[1] = this.rootPos[1]! + dy;
  }

  /** Ground height under (x, z): a ray, or the plane. */
  private groundAt(x: number, y: number, z: number): number {
    const o = this.rayO;
    o[0] = x; o[1] = y + 0.4; o[2] = z;
    if (this.world.raycast(o, this.rayD, 1.2, this.hit, this.filter)) return this.hit.point[1];
    return this.planeY(x, z);
  }

  /** Lock / release the hand and foot contacts and solve their IK on the pose; FK again into st. */
  private contacts(st: Float64Array, dt: number): void {
    const rig = this.rig, smp = this.smp, pl = this.placement, pose = this.pose, s = this.stats;
    let ik = false;
    for (let e = 0; e < 4; e++) {
      const isHand = e < 2, side = e & 1;
      const flag = smp.contact[isHand ? side : 4 + side]! > 0.5 && !(isHand && pl.disabledArm === side);
      const part = isHand ? this.handP[side]! : this.footP[side]!;
      const o = PS * part;
      if (flag && this.lockOn[e] === 0) {
        // touch-down: lock here, at the measured ground height (the clip's height above its plane kept)
        const x = st[o]!, y = st[o + 1]!, z = st[o + 2]!;
        const dyc = this.groundAt(x, y, z) - this.planeY(x, z);
        this.lockPos[3 * e] = x; this.lockPos[3 * e + 1] = y + dyc; this.lockPos[3 * e + 2] = z;
        for (let k = 0; k < 4; k++) this.lockRot[4 * e + k] = st[o + 3 + k]!;
        this.lockOn[e] = 1;
        this.lockLast[3 * e] = Number.NaN;
      } else if (!flag && this.lockOn[e] === 1) this.lockOn[e] = 0;
      // weight: 1 while locked, fading after the release
      const wt = this.lockOn[e] === 1 ? 1 : Math.max(0, this.lockW[e]! - dt / this.params.releaseTime);
      this.lockW[e] = wt;
      if (wt <= 0) continue;
      ik = true;
    }
    if (!ik) return;
    // IK from the current FK
    const pel = PS * rig.pelvis;
    const pp = this.ikPt, pq = this.ikQ;
    for (let e = 2; e < 4; e++) {
      const wt = this.lockW[e]!;
      if (wt <= 0) continue;
      const side = e - 2, o = PS * this.footP[side]!;
      // sole target: the foot's position blended toward the lock (sole centre = foot origin + R·(0, -hy, 0))
      pp[0] = st[o]! + (this.lockPos[3 * e]! - st[o]!) * wt;
      pp[1] = st[o + 1]! + (this.lockPos[3 * e + 1]! - st[o + 1]!) * wt;
      pp[2] = st[o + 2]! + (this.lockPos[3 * e + 2]! - st[o + 2]!) * wt;
      slerpInto(pq, 0, st, o + 3, this.lockRot, 4 * e, wt);
      // the leg IK places the sole centre (lowest face centre of the foot box: origin + R·(0, −hy, 0))
      const leg = this.legs[side]!;
      this.soleOf(side, pp, pq, this.tv);
      this.kneeOf(st, side);
      leg.solve(st, pel, st, pel + 3, this.tv, 0, pq, 0, this.kneeDir, 0, this.pose, true, 0.999);
    }
    // hands: after the legs (they do not move the trunk)
    let fk = false;
    for (let e = 0; e < 2; e++) {
      const wt = this.lockW[e]!;
      if (wt <= 0) continue;
      if (!fk) { forwardKinematics(rig, pose, this.rootPosOf(st), this.rootRotOf(st), st, PS); fk = true; }
      const o = PS * this.handP[e]!, sv = this.arms[e]!;
      pp[0] = st[o]! + (this.lockPos[3 * e]! - st[o]!) * wt;
      pp[1] = st[o + 1]! + (this.lockPos[3 * e + 1]! - st[o + 1]!) * wt;
      pp[2] = st[o + 2]! + (this.lockPos[3 * e + 2]! - st[o + 2]!) * wt;
      const n = pl.normal;
      this.palm[0] = -n[0]!; this.palm[1] = -n[1]!; this.palm[2] = -n[2]!;
      sv.readPose(pose, this.q);
      sv.setTarget(st, pp, this.palm, PS);
      this.qRef.set(this.q);
      sv.solve(this.q, this.qRef, this.qW, 12);
      sv.writePose(this.q, pose);
    }
    forwardKinematics(rig, pose, this.rootPosOf(st), this.rootRotOf(st), st, PS);
    // slip of fully locked effectors
    for (let e = 0; e < 4; e++) {
      if (this.lockOn[e] !== 1) continue;
      const o = PS * (e < 2 ? this.handP[e]! : this.footP[e - 2]!);
      if (this.lockLast[3 * e] === this.lockLast[3 * e]) {
        const d = hypot2(st[o]! - this.lockLast[3 * e]!, st[o + 2]! - this.lockLast[3 * e + 2]!);
        if (e < 2) { if (d > s.slipHand) s.slipHand = d; } else if (d > s.slipFoot) s.slipFoot = d;
      }
      this.lockLast[3 * e] = st[o]!; this.lockLast[3 * e + 1] = st[o + 1]!; this.lockLast[3 * e + 2] = st[o + 2]!;
    }
  }

  private readonly cl = new Float64Array(1);
  private readonly rp3 = new Float64Array(3);
  private readonly rq4 = new Float64Array(4);
  private rootPosOf(st: Float64Array): Float64Array { const o = PS * this.rig.pelvis; this.rp3[0] = st[o]!; this.rp3[1] = st[o + 1]!; this.rp3[2] = st[o + 2]!; return this.rp3; }
  private rootRotOf(st: Float64Array): Float64Array { const o = PS * this.rig.pelvis; for (let k = 0; k < 4; k++) this.rq4[k] = st[o + 3 + k]!; return this.rq4; }

  /** Sole-centre world point of foot `side` whose body origin is at p with rotation q, into out. */
  private soleOf(side: number, p: Float64Array, q: Float64Array, out: Float64Array): void {
    const sh = this.shapes, fp = this.footP[side]!;
    const hy = sh.dims[3 * fp + 1]!;
    out[3] = 0; out[4] = -hy; out[5] = 0;
    rotateInto(out, 0, q, 0, out, 3);
    out[0] = p[0]! + out[0]!; out[1] = p[1]! + out[1]!; out[2] = p[2]! + out[2]!;
  }

  /**
   * The arms during the blend: a joint-space blend swings a hand through the ground when the trunk lies (an arm overhead
   * going to the side), so each hand follows a path instead, solved with the arm solver (which keeps the arm out of the
   * body): from where it lay to the clip's hand, lifted over the ground on an arc (0.12 m when either end is near the
   * ground), never below hand height above the plane. A trapped arm (under the trunk) first slides out along the ground to
   * beside its shoulder, then goes to the clip's hand. Over the last 30 % of the blend the arm joints are blended back into
   * the clip pose, so the blend ends exactly on the clip.
   */
  private blendArms(st: Float64Array, ub: number, rootRot: Float64Array): void {
    const rig = this.rig, pp = this.ikPt, tv = this.tv, pose = this.pose;
    for (let a = 0; a < 2; a++) {
      if (this.lockW[a]! > 0) continue;
      const sv = this.arms[a]!;
      const sx = this.m0Hand[3 * a]!, sy = this.m0Hand[3 * a + 1]!, sz = this.m0Hand[3 * a + 2]!;
      const ex = tv[3 * a]!, ey = tv[3 * a + 1]!, ez = tv[3 * a + 2]!;
      if ((this.trapped & (1 << a)) !== 0) {
        const ch = PS * sv.chain.chest, sd = this.side3;
        sd[0] = a === 0 ? 1 : -1; sd[1] = 0; sd[2] = 0;
        rotateInto(sd, 3, st, ch + 3, sd, 0);
        const ox = st[ch]! + 0.35 * sd[3]!, oz = st[ch + 2]! + 0.35 * sd[5]!;
        const oy = this.planeY(ox, oz) + HAND_CLEAR;
        if (ub < 0.5) {
          const u = smoothstep01(ub / 0.5), y0 = Math.max(sy, oy);
          pp[0] = sx + (ox - sx) * u; pp[1] = y0 + (oy - y0) * u; pp[2] = sz + (oz - sz) * u;
        } else {
          const u = smoothstep01((ub - 0.5) / 0.5);
          pp[0] = ox + (ex - ox) * u; pp[1] = oy + (ey - oy) * u + 0.1 * Math.sin(Math.PI * u); pp[2] = oz + (ez - oz) * u;
        }
      } else {
        const u = smoothstep01(ub);
        const gs = sy - this.planeY(sx, sz), ge = ey - this.planeY(ex, ez);
        const lift = gs < 0.25 || ge < 0.25 ? 0.12 : 0;
        pp[0] = sx + (ex - sx) * u; pp[2] = sz + (ez - sz) * u;
        pp[1] = sy + (ey - sy) * u + lift * Math.sin(Math.PI * u);
      }
      const gy = this.planeY(pp[0]!, pp[2]!) + HAND_CLEAR;
      if (pp[1]! < gy) pp[1] = gy;
      // the blended arm pose (given back over the last 30 %); the solve stays near the last solution (no branch flips)
      sv.readPose(pose, this.qRef);
      const q = this.trapQ[a]!;
      this.qPrev.set(q);
      sv.setTarget(st, pp, null, PS);
      sv.solve(q, this.qPrev, this.qW, 8);
      // rate limit (rad per step): the solver now and then jumps to another branch for a frame (measured up to 9 m/s)
      // (the whole step scaled so its norm stays under MAX_DQ: the hand moves at most ~MAX_DQ x arm length per step)
      let n2 = 0;
      for (let k = 0; k < q.length; k++) { const d = q[k]! - this.qPrev[k]!; n2 += d * d; }
      if (n2 > MAX_DQ * MAX_DQ) {
        const f = MAX_DQ / Math.sqrt(n2);
        for (let k = 0; k < q.length; k++) q[k] = this.qPrev[k]! + (q[k]! - this.qPrev[k]!) * f;
      }
      // the path takes over from the pose blend over the first 20 % (no jump at the start) and gives back over the last 30 %;
      // earlier (up to the last 80 %) when the path arm is far from the clip arm in joint space (another elbow branch): the
      // whole gap crossed in 0.27 s threw the hand at 5.6 m/s
      if (this.backStart[a]! < 0) {
        let g2 = 0;
        for (let k = 0; k < q.length; k++) { const d = this.qRef[k]! - q[k]!; g2 += d * d; }
        const win = Math.min(BACK_MAX, Math.max(BACK_MIN, BACK_PER_RAD * Math.sqrt(g2)));
        if (ub >= 1 - win) this.backStart[a] = win === BACK_MIN ? 1 - BACK_MIN : ub;
      }
      const b0 = this.backStart[a]!;
      const back = b0 < 0 ? 0 : smoothstep01((ub - b0) / (1 - b0));
      const mix = 1 - smoothstep01(ub / 0.2) * (1 - back);
      if (mix > 0) {
        for (let k = 0; k < q.length; k++) this.qTmp[k] = q[k]! + (this.qRef[k]! - q[k]!) * mix;
        sv.writePose(this.qTmp, pose);
      } else sv.writePose(q, pose);
    }
    forwardKinematics(rig, pose, this.rootPosOf(st), rootRot, st, PS);
  }
}

