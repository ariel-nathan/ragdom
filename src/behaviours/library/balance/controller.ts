/**
 * The bodyBalance controller. See index.ts for the overview; this file holds the
 * per-step logic. Everything per character lives in the closure created by
 * `createBalanceController` (allocated once); `update` is allocation-free except
 * for the small data objects of the rare `step` / `footDown` / `balanceLost`
 * events.
 *
 * Coordinate conventions: world Y up; "horizontal" vectors are (x, z) pairs.
 * The heading frame is the desired facing `hf = (sin h, cos h)` and its left
 * `hl = (cos h, −sin h)` (= up × forward, the character's +X at heading 0).
 */
import type { QueryHit } from '../../../backend/types.js';
import { STATE_STRIDE } from '../../../core/types.js';
import type { RigInfo } from '../../../rig/types.js';
import { createLegIk, footRotation, type LegIk } from '../../ik/leg.js';
import { definePose } from '../../pose.js';
import { setJointDofs } from '../../anatomy.js';
import { SmoothNoise } from '../../signals.js';
import type { InferParams } from '../../params.js';
import type { Behaviour, BehaviourContext, BehaviourStatus } from '../../types.js';
import { TONE_MAX } from '../../types.js';
import {
  clamp, convexHull, makeRect, minJerk, polygonClampInside, rectClamp, rectCorners,
  smooth01, wrapPi, type FootRect, polygonSignedDistanceW, GEOM,
} from './geometry.js';
import type { BALANCE_PARAMS } from './params.js';

export type BalanceParams = Readonly<InferParams<typeof BALANCE_PARAMS>>;

const G = 9.81;
const S = STATE_STRIDE;

/** out[o..o+2] = q · (x, y, z) for a unit quaternion q. */
function rotateInto(qx: number, qy: number, qz: number, qw: number, x: number, y: number, z: number, out: Float64Array, o: number): void {
  const tx = 2 * (qy * z - qz * y), ty = 2 * (qz * x - qx * z), tz = 2 * (qx * y - qy * x);
  out[o] = x + qw * tx + (qy * tz - qz * ty);
  out[o + 1] = y + qw * ty + (qz * tx - qx * tz);
  out[o + 2] = z + qw * tz + (qx * ty - qy * tx);
}
export const MODE_STAND = 0;
export const MODE_STEP = 1;
export const MODE_FAIL = 2;

/** Lateral clearance kept between the sole centres (anti-crossing), m. */
const MIN_WIDTH = 0.13;
/** Lateral clearance of the swing path past the stance foot, m. */
const PATH_WIDTH = 0.125;
/** Widest side step relative to the stance foot, m. */
const MAX_WIDTH = 0.6;
/** Centre-of-pressure margin inside the soles assumed reachable by the ankles, m. */
const COP_MARGIN = 0.025;
/** Shortest double-support time between two recovery steps, s. */
const MIN_DOUBLE_SUPPORT = 0.06;
/** Swing-target trajectory lead (compensates the PD lag of the swing leg), s. */
const SWING_LEAD = 0.05;

/**
 * @internal Internal gains and debug hooks (not user params, not public API). Import them
 * through './internal.js' only (tests, scripts, experiments); shared by all instances.
 */
export const BALANCE_TUNING = {
  ki: 1, kiLimit: 0.04,
  loadCost: 3,
  hEnd: 0.85, descend: 0.4,
  landAt: 0.8, abortGrow: 0.18, swingLead: 0.05,
  vfOn: true, vfKp: 2000, vfKd: 120, vfMass: 3, vfMax: 220, vfGravity: 1, vfTorqueFrac: 0.6,
  closeSpeed: 0.15, closeLoad: 0.4, closeKp: 0.3, closeKv: 2.0, closeShiftMax: 0.08,
  riseLimit: 0.02,
  crossNeed: 0.08, crossMax: 0.2, crossLon: 0.3,
  pelvisKp: 0.3, pelvisKi: 0.5,
  kpDouble: 0.6, kvDouble: 2.0,
  kpSingle: 0.1, kvSingle: 0.15,
  dampAnkle: 2, dampKnee: 1, dampHip: 0.3,
  maxComOffset: 0.15,
  plantedFollow: 2,
  swingHip: 2.5, swingKnee: 0.5, swingZeta: 0.3,
  toePitch: 0.18,
  shiftMin: 0.07, shiftMax: 0.22, shiftDone: 0.05, shiftHopeless: 0.7, shiftKp: 1.2, shiftKv: 0.35, shiftPast: 0.03,
  swingReach: 0.975, maxDrop: 0.07,
  swingPeak: 0.35,
  /** Test hook: force one step at this time (s, <0 = off) with the given side and target offset from the stance foot. */
  noShift: false,
  /** Debug: no automatic re-centring step after a step (voluntary-step tests). */
  noRecentre: false,
  /** Debug (stage S2): a forced step holds the foot at full clearance for this long (s). */
  liftHold: 0,
  /** Voluntary step: lift once the swing foot carries less than this share of the weight. */
  voluntaryLoad: 0.4,
  predGain: 0.35,
  /** How far (m) re-planning may move an announced step target. */
  retargetMax: 0.1,
  /** Frames without real contact after which a stance foot knocked off the ground becomes a step. */
  adoptFrames: 1000,
  fastSpeed: 100,
  fastMargin: 0.08,
  /** At a touchdown, a trailing foot that is already moving becomes the next step at once. */
  adoptAtLanding: false,
  forceStepAt: -1, forceSide: 1, forceLat: 0.2, forceLon: 0.3, forceT: 0.38,
  gravityFF: 1.2,
  ankleToneFactor: 1.0,
};

/** Read-only diagnostics of the controller (for tests, reports and debugging tools). */
export interface BalanceDebug {
  mode: number;
  swingSide: number;
  swingPhase: number;
  stepCount: number;
  totalSteps: number;
  desperation: number;
  legDecay: number;
  disturbed: boolean;
  predictedMargin: number;
  failReason: string;
  readonly comCommand: Float64Array;
  readonly pelvisCommand: Float64Array;
  readonly swingTarget: Float64Array;
  readonly swingRef: Float64Array;
  readonly lean: Float64Array;
  assistForce: number;
  assistTorque: number;
  /** Swing-leg IK: shortfall (m), hip/knee/ankle clamp corrections (rad). */
  readonly swingIk: Float64Array;
}

export interface BalanceController extends Behaviour {
  readonly debug: BalanceDebug;
}

export function createBalanceController(params: BalanceParams, rig: RigInfo): BalanceController {
  const J = rig.jointCount;
  const pelvis = rig.pelvis;
  const footPart = Int32Array.of(rig.footL, rig.footR);
  const ikL: LegIk = createLegIk(rig, 'l'), ikR: LegIk = createLegIk(rig, 'r');
  const ikOf = (k: number): LegIk => (k === 0 ? ikL : ikR);
  const lumbar = rig.jointIndex('lumbar'), thoracic = rig.jointIndex('thoracic');
  const neck = rig.jointIndex('neck'), head = rig.jointIndex('head');
  const legJoints = Int32Array.of(ikL.hipJoint, ikL.kneeJoint, ikL.ankleJoint, ikR.hipJoint, ikR.kneeJoint, ikR.ankleJoint);
  const armJoints = rig.jointsIn(['arm_l', 'arm_r']);
  const relaxed = definePose(rig, {
    clavicle: { elevation: -2 },
    shoulder: { flexion: 4, abduction: 7, rotation: 0 },
    elbow: { flexion: 14 },
    wrist: { flexion: 4 },
  });
  // parts whose contact with the world means "not standing any more"
  const bodyParts: number[] = [];
  for (let p = 0; p < rig.partCount; p++) {
    const r = rig.partRegion[p];
    if (p === rig.footL || p === rig.footR) continue;
    if (r === 'pelvis' || r === 'spine' || r === 'head' || r === 'neck' || r === 'leg_l' || r === 'leg_r') bodyParts.push(p);
  }
  const bodyPartList = Int32Array.from(bodyParts);

  // ---- leg chains for Jacobian-transpose (virtual force) joint torques --------------
  // Per leg joint (hip, knee, ankle; left then right): its child part and the joint centre in
  // the child's body frame, so the world joint centre follows the simulated child pose.
  const chainPart = new Int32Array(6);
  const anchorLoc = new Float64Array(18);
  for (let i = 0; i < 6; i++) {
    const j = legJoints[i]!;
    const c = rig.jointChild[j]!;
    chainPart[i] = c;
    const jd = rig.def.parts[c]!.joint!;
    const dx = jd.anchor[0] - rig.partRestPosition[3 * c]!, dy = jd.anchor[1] - rig.partRestPosition[3 * c + 1]!, dz = jd.anchor[2] - rig.partRestPosition[3 * c + 2]!;
    const qx = -rig.partRestRotation[4 * c]!, qy = -rig.partRestRotation[4 * c + 1]!, qz = -rig.partRestRotation[4 * c + 2]!, qw = rig.partRestRotation[4 * c + 3]!;
    rotateInto(qx, qy, qz, qw, dx, dy, dz, anchorLoc, 3 * i);
  }
  const jc = new Float64Array(9); // world joint centres of the leg being driven
  const tauJ = new Float64Array(9); // accumulated joint torques (hip, knee, ankle)
  const tq: [number, number, number] = [0, 0, 0];
  const refP = new Float64Array(9); // reference at t-h, t, t+h
  const vfF = new Float64Array(3);

  // ---- geometry from the rig ------------------------------------------------------
  const L1 = ikL.thighLength, L2 = ikL.shinLength, LEG = L1 + L2;
  const ankleUp = -ikL.soleOffset[1]!; // ankle above the sole centre (m)
  const ankleBack = ikL.soleOffset[2]!; // ankle behind the sole centre along the foot (m)
  const pelvisAboveHip = -ikL.hipOffset[1]!;
  const restSoleY = rig.partRestPosition[3 * rig.footL + 1]! - (rig.def.parts[rig.footL]!.shape.kind === 'box'
    ? (rig.def.parts[rig.footL]!.shape as { halfExtents: readonly number[] }).halfExtents[1]! : 0);
  const standPelvisHeight = rig.partRestPosition[3 * pelvis + 1]! - restSoleY;
  const footShape = rig.def.parts[rig.footL]!.shape;
  const footHX = footShape.kind === 'box' ? footShape.halfExtents[0] : 0.045;
  const footHZ = footShape.kind === 'box' ? footShape.halfExtents[2] : 0.13;
  /** hip–ankle distance for a knee flexion (rad) */
  const legSpan = (knee: number): number => Math.sqrt(L1 * L1 + L2 * L2 + 2 * L1 * L2 * Math.cos(knee));

  // ---- state ----------------------------------------------------------------------
  /** Scalar state lives in one fixed-shape object: doubles in closure slots would be re-boxed on every write. */
  // Scalar state lives in one object whose fields all start as non-integer numbers (NaN), so
  // V8 gives them the double representation from the start: later writes of doubles update the
  // field in place instead of allocating (closure variables and integer-typed fields would box).
  const v = {
    swingT: NaN,
    swingDur: NaN,
    swingHeight: NaN,
    shiftT: NaN,
    shiftMax: NaN,
    swingStartYaw: NaN,
    swingTargetYaw: NaN,
    staggerTime: NaN,
    desperation: NaN,
    legDecay: NaN,
    lastTouchdown: NaN,
    calmTimer: NaN,
    adjustTimer: NaN,
    bothOff: NaN,
    bodyContactT: NaN,
    predictedMargin: NaN,
    marginNow: NaN,
    headingDes: NaN,
    failT: NaN,
    weakness: NaN,
    ankleK: NaN,
    omega: NaN,
    groundRef: NaN,
    planShort: NaN,
    shortAtLift: NaN,
    ctxTime: NaN,
    holdLeft: NaN,
  };
  v.swingT = 0;
  v.swingDur = 0.38;
  v.swingHeight = 0.08;
  v.shiftT = 0;
  v.shiftMax = 0.15;
  v.swingStartYaw = 0;
  v.swingTargetYaw = 0;
  v.staggerTime = 0;
  v.desperation = 0;
  v.legDecay = 1;
  v.lastTouchdown = -1;
  v.calmTimer = 0;
  v.adjustTimer = 0;
  v.bothOff = 0;
  v.bodyContactT = 0;
  v.predictedMargin = 0;
  v.marginNow = 0;
  v.headingDes = 0;
  v.failT = 0;
  v.weakness = 1;
  v.ankleK = 0;
  v.omega = Math.sqrt(G / 0.95);
  v.groundRef = 0;
  v.planShort = 0;
  v.shortAtLift = 0;
  v.ctxTime = 0;
  v.holdLeft = 0;
  let mode = MODE_STAND;
  const stance = new Uint8Array(2);
  const planted = new Float64Array(6);
  const plantedYaw = new Float64Array(2);
  const landTime = new Float64Array(2);
  const noContact = new Float64Array(2);
  /** Consecutive frames each foot has had no real (raw) ground contact. */
  const rawAir = new Int32Array(2);
  /** Landing point announced by the current step's 'step' event. */
  const reported = new Float64Array(2);
  const footPos = new Float64Array(6);
  const footVel = new Float64Array(6);
  const footFwd = new Float64Array(4);
  const footNrm = new Float64Array(6);
  const footContact = new Uint8Array(2);
  const footTouch = new Uint8Array(2);
  const footClear = new Float64Array(2);
  const footTilt = new Float64Array(2);
  const rectL = makeRect(), rectR = makeRect();
  const rectOf = (k: number): FootRect => (k === 0 ? rectL : rectR);
  const candRect = makeRect();
  for (const r of [rectL, rectR, candRect]) { r.hx = footHX; r.hz = footHZ; }

  let swingSide = -1;

  let swingAdjust = false;
  let swingLifted = false;
  /** Whether the current step's 'step' event was emitted (see reportStep). */
  let stepReported = false;
  /** The current step is a voluntary (debug-forced) step: full weight shift before the lift. */
  let forcedSwing = false;
  let shifting = false;
  const swingStart = new Float64Array(3);

  const swingTarget = new Float64Array(3);
  const swingNormal = Float64Array.of(0, 1, 0);
  const probed = new Float64Array(2);
  const swingRef = new Float64Array(3);
  let lastSwing = 1;

  let disturbed = false;
  let stepCount = 0, totalSteps = 0, adjustSteps = 0;



  let adjustShift = false, adjustSide = -1;




  let failReason = '';
  const failPose = new Float32Array(J * 4);
  const failTone0 = new Float32Array(J);

  let forced = false;
  /** Drive stiffness of one stance ankle (N·m/rad) as commanded last step. */

  let started = false;

  // control signals
  const integ = new Float64Array(2);
  const pInt = new Float64Array(2);
  const lean = new Float64Array(2); // smoothed total lean (x, z), rad toward the direction
  const comCmd = new Float64Array(2);
  const Pc = new Float64Array(3);
  const Qdes = Float64Array.of(0, 0, 0, 1);
  let noiseX: SmoothNoise | null = null, noiseZ: SmoothNoise | null = null, noiseL: SmoothNoise | null = null;

  // readings
  const P = new Float64Array(3), Q = new Float64Array(4);
  const com = new Float64Array(3), vel = new Float64Array(3);
  const xi = new Float64Array(2);



  // scratch
  const poly = new Float64Array(16), hull = new Float64Array(16), used = new Uint8Array(8);
  let polyN = 0;
  const pts = new Float64Array(16);
  const v2a = new Float64Array(2), v2b = new Float64Array(2), v2c = new Float64Array(2);
  const cand = new Float64Array(2);
  const solePt = new Float64Array(3), footQ = new Float64Array(4), mat = new Float64Array(9);
  const nrmTmp = new Float64Array(3), fwdTmp = new Float64Array(3), kneeDir = new Float64Array(3);
  const hipW = new Float64Array(3);
  const rayO: [number, number, number] = [0, 0, 0];
  const rayD: [number, number, number] = [0, -1, 0];
  const hit: QueryHit = { body: -1, userData: -1, distance: 0, point: [0, 0, 0], normal: [0, 1, 0] };
  /** Anatomical DOFs (flexion, lateral bend, rotation) for setJointDofs: arrays, so nothing is boxed. */
  const spineDofs = new Float64Array(3);
  const headDofs = new Float64Array(3);

  const debug: BalanceDebug = {
    mode: 0, swingSide: -1, swingPhase: 0, stepCount: 0, totalSteps: 0, desperation: 0, legDecay: 1, disturbed: false,
    predictedMargin: 0, failReason: '',
    comCommand: comCmd, pelvisCommand: Pc, swingTarget, swingRef, lean, assistForce: 0, assistTorque: 0,
    swingIk: new Float64Array(4),
  };

  // ---- helpers ----------------------------------------------------------------------
  /** Desired heading as a horizontal unit vector (x, z); refreshed whenever headingDes changes. */
  const HF = new Float64Array([0, 1]);
  function setHeading(h: number): void { v.headingDes = h; HF[0] = Math.sin(h); HF[1] = Math.cos(h); }

  function readState(ctx: BehaviourContext): void {
    const s = ctx.sensors;
    const st = s.states;
    const o = pelvis * S;
    P[0] = st[o]!; P[1] = st[o + 1]!; P[2] = st[o + 2]!;
    Q[0] = st[o + 3]!; Q[1] = st[o + 4]!; Q[2] = st[o + 5]!; Q[3] = st[o + 6]!;
    com[0] = s.com[0]!; com[1] = s.com[1]!; com[2] = s.com[2]!;
    vel[0] = s.comVel[0]!; vel[1] = s.comVel[1]!; vel[2] = s.comVel[2]!;
    for (let k = 0; k < 2; k++) {
      const f = k === 0 ? s.footL : s.footR;
      footPos[3 * k] = f.position[0]!; footPos[3 * k + 1] = f.position[1]!; footPos[3 * k + 2] = f.position[2]!;
      footVel[3 * k] = f.velocity[0]!; footVel[3 * k + 1] = f.velocity[1]!; footVel[3 * k + 2] = f.velocity[2]!;
      footNrm[3 * k] = f.groundNormal[0]!; footNrm[3 * k + 1] = f.groundNormal[1]!; footNrm[3 * k + 2] = f.groundNormal[2]!;
      footContact[k] = f.contact ? 1 : 0;
      footTouch[k] = f.touching ? 1 : 0;
      footClear[k] = f.clearance;
      footTilt[k] = f.tilt;
      const fo = footPart[k]! * S + 3;
      const x = st[fo]!, y = st[fo + 1]!, z = st[fo + 2]!, w = st[fo + 3]!;
      let fx = 2 * (x * z + w * y), fz = 1 - 2 * (x * x + y * y);
      const l = Math.sqrt(fx * fx + fz * fz);
      if (l > 1e-6) { fx /= l; fz /= l; } else { fx = HF[0]!; fz = HF[1]!; }
      footFwd[2 * k] = fx; footFwd[2 * k + 1] = fz;
      const r = rectOf(k);
      r.cx = footPos[3 * k]!; r.cz = footPos[3 * k + 2]!; r.fx = fx; r.fz = fz;
    }
    const gh = Math.min(footPos[1]!, footPos[4]!);
    v.groundRef = Number.isFinite(gh) ? gh : 0;
    const h = com[1]! - v.groundRef;
    v.omega = Math.sqrt(G / (h > 0.3 ? h : 0.3));
    xi[0] = com[0]! + vel[0]! / v.omega;
    xi[1] = com[2]! + vel[2]! / v.omega;
  }

  /** Strength left for planning: the strength param times the leg muscle scales from below. */
  function computeWeakness(ctx: BehaviourContext): void {
    const b = ctx.below;
    let acc = 0;
    for (let i = 0; i < 6; i++) {
      const j = legJoints[i]!;
      const ts = b.toneScale[j]!, qs = b.torqueScale[j]!;
      acc += Math.sqrt(Math.max(0, ts) * Math.max(0, qs));
    }
    v.weakness = Math.min(Math.max(params.strength * Math.min(1, acc / 6), 0), 1);
  }

  /** Support polygon from the feet in contact (stance or not), as a hull into `poly`. */
  function buildSupport(): void {
    let n = 0;
    for (let k = 0; k < 2; k++) {
      if (footContact[k] === 1 && footTilt[k]! < 0.5) { rectCorners(rectOf(k), pts, n); n += 4; }
    }
    polyN = n === 0 ? 0 : convexHull(pts, n, poly, used);
  }

  /** Signed distance of p to the hull of rects a and b. */
  function twoRectDistance(a: FootRect, b: FootRect, p: Float64Array, po: number): number {
    rectCorners(a, pts, 0);
    rectCorners(b, pts, 4);
    const n = convexHull(pts, 8, hull, used);
    return (polygonSignedDistanceW(hull, n, p, po), GEOM[0]!);
  }

  /** Swing time for the current urgency. */
  function stepTime(urg: number): number {
    const u = Math.min(Math.max(Math.max(urg, v.desperation), 0), 1);
    const base = params.stepDuration * (1 - 0.15 * (1 - v.weakness));
    return Math.max(params.minStepDuration, base + (params.minStepDuration - base) * u);
  }

  /**
   * Plan a landing point for swing foot `sw` with `T` seconds left, into cand (x, z).
   * Returns a cost (lower is better). cand is the constrained target; v2c holds the
   * unconstrained desired target; the shortfall (capture not achievable) is returned via v.planShort.
   */
  let planNominal = false, planCross = false;
  function planTarget(sw: number, T: number, outXZ: Float64Array): number {
    const st = 1 - sw;
    const sigma = sw === 0 ? 1 : -1;
    const fx = HF[0]!, fz = HF[1]!, lx = fz, lz = -fx;
    const sr = rectOf(st);
    // stance foot reference: planted when it is in stance, otherwise measured
    const sx = stance[st] === 1 ? planted[3 * st]! : footPos[3 * st]!;
    const sz = stance[st] === 1 ? planted[3 * st + 2]! : footPos[3 * st + 2]!;
    // centre of pressure on the stance foot during the swing (as far toward ξ as the foot allows)
    rectClamp(sr, xi, 0, COP_MARGIN, v2a, 0);
    // LIP divergence over the swing; predGain < 1 because the real body diverges more slowly
    // than the point-mass model (double support at the start, stance hip/ankle torques)
    const e = 1 + BALANCE_TUNING.predGain * (Math.exp(v.omega * T) - 1);
    const tdx = v2a[0]! + (xi[0]! - v2a[0]!) * e;
    const tdz = v2a[1]! + (xi[1]! - v2a[1]!) * e;
    // nominal side-by-side placement
    const W = params.stanceWidth;
    candRect.cx = sx + sigma * lx * W; candRect.cz = sz + sigma * lz * W; candRect.fx = fx; candRect.fz = fz;
    v2b[0] = tdx; v2b[1] = tdz;
    const mNom = twoRectDistance(sr, candRect, v2b, 0);
    let dx: number, dz: number;
    if (mNom > 0.03) {
      dx = candRect.cx; dz = candRect.cz;
      planNominal = true;
    } else {
      let ux = tdx - v2a[0]!, uz = tdz - v2a[1]!;
      const ul = Math.sqrt(ux * ux + uz * uz);
      if (ul > 1e-6) { ux /= ul; uz /= ul; } else { ux = fx; uz = fz; }
      const speed = Math.sqrt(vel[0]! * vel[0]! + vel[2]! * vel[2]!);
      const over = params.stepOvershoot + 0.05 * Math.min(2, speed);
      dx = tdx + ux * over; dz = tdz + uz * over;
      planNominal = false;
    }
    v2c[0] = dx; v2c[1] = dz;
    // constraints in the heading frame relative to the stance foot
    let lat = ((dx - sx) * lx + (dz - sz) * lz) * sigma;
    let lon = (dx - sx) * fx + (dz - sz) * fz;
    // Crossover: when the body falls sideways over the stance foot (the swing foot is free and
    // the capture point lies well past the stance foot), the free foot crosses in front.
    planCross = false;
    if (lat < MIN_WIDTH - BALANCE_TUNING.crossNeed && BALANCE_TUNING.crossLon > 0) {
      const ax0 = footPos[3 * sw]! - sx, az0 = footPos[3 * sw + 2]! - sz;
      const a20 = ax0 * ax0 + az0 * az0;
      const loadSw = a20 > 1e-6 ? ((xi[0]! - sx) * ax0 + (xi[1]! - sz) * az0) / a20 : 0.5;
      if (loadSw < 0.1) {
        planCross = true;
        if (lat < -BALANCE_TUNING.crossMax) lat = -BALANCE_TUNING.crossMax;
        if (lon < BALANCE_TUNING.crossLon) lon = BALANCE_TUNING.crossLon;
      }
    }
    if (!planCross && lat < MIN_WIDTH) lat = MIN_WIDTH;
    if (lat > MAX_WIDTH) lat = MAX_WIDTH;
    const maxL = params.maxStepLength * (0.6 + 0.4 * v.weakness);
    if (lon > maxL) lon = maxL;
    if (lon < -0.75 * maxL) lon = -0.75 * maxL;
    const len = Math.sqrt(lat * lat + lon * lon);
    if (len > maxL) { lat *= maxL / len; lon *= maxL / len; if (!planCross && lat < MIN_WIDTH) lat = MIN_WIDTH; }
    const cx = sx + sigma * lx * lat + fx * lon;
    const cz = sz + sigma * lz * lat + fz * lon;
    outXZ[0] = cx; outXZ[1] = cz;
    v.planShort = Math.sqrt((cx - dx) * (cx - dx) + (cz - dz) * (cz - dz));
    const travel = Math.sqrt((cx - footPos[3 * sw]!) * (cx - footPos[3 * sw]!) + (cz - footPos[3 * sw + 2]!) * (cz - footPos[3 * sw + 2]!));
    // load share of the swing foot: COM position along the stance→swing foot line
    const ax = footPos[3 * sw]! - footPos[3 * st]!, az = footPos[3 * sw + 2]! - footPos[3 * st + 2]!;
    const a2 = ax * ax + az * az;
    // load share of the swing foot from the capture point (where the body is going), not the COM:
    // a foot the body is falling onto cannot be lifted in time
    const load = a2 > 1e-6 ? Math.min(Math.max(((xi[0]! - footPos[3 * st]!) * ax + (xi[1]! - footPos[3 * st + 2]!) * az) / a2, 0), 1.5) : 0.5;
    let cost = 8 * v.planShort + travel + 0.6 * load + BALANCE_TUNING.loadCost * Math.max(0, load - 0.7);
    if (footContact[sw] === 0) cost -= 0.5;
    if (footContact[st] === 0) cost += 5;
    if (v.ctxTime - landTime[sw]! < 0.2) cost += 0.6;
    if (planCross) cost += 0.4;
    return cost;
  }


  /** Ground under (x, z) near height y0: writes swingTarget[1] and swingNormal; false if nothing sensible. */
  function probeGround(ctx: BehaviourContext, x: number, z: number, yTop: number, yStance: number): boolean {
    rayO[0] = x; rayO[1] = yTop; rayO[2] = z;
    if (!ctx.world.raycast(rayO, rayD, 3, hit)) return false;
    const gy = hit.point[1];
    if (gy > yStance + 0.32 || gy < yStance - 0.5) return false;
    if (hit.normal[1] < 0.75) return false; // steeper than ~41°: not a foothold
    swingTarget[1] = gy;
    swingNormal[0] = hit.normal[0]; swingNormal[1] = hit.normal[1]; swingNormal[2] = hit.normal[2];
    return true;
  }

  /** Probe the target; if there is no foothold try shorter / sideways alternatives (moves swingTarget xz). */
  function placeOnGround(ctx: BehaviourContext, sw: number): void {
    const st = 1 - sw;
    const yTop = Math.max(P[1]!, footPos[3 * st + 1]! + 0.6);
    const yS = footPos[3 * st + 1]!;
    const tx = swingTarget[0]!, tz = swingTarget[2]!;
    probed[0] = tx; probed[1] = tz;
    if (probeGround(ctx, tx, tz, yTop, yS)) return;
    const sx = footPos[3 * st]!, sz = footPos[3 * st + 2]!;
    const lx = HF[1]!, lz = -HF[0]!;
    for (let a = 0; a < 6; a++) {
      let x = tx, z = tz;
      if (a < 3) {
        const k = a === 0 ? 0.75 : a === 1 ? 0.5 : 0.3;
        x = sx + (tx - sx) * k; z = sz + (tz - sz) * k;
        // keep the lateral separation
        const sigma = sw === 0 ? 1 : -1;
        const lat = ((x - sx) * lx + (z - sz) * lz) * sigma;
        if (lat < MIN_WIDTH) { x += sigma * lx * (MIN_WIDTH - lat); z += sigma * lz * (MIN_WIDTH - lat); }
      } else {
        const off = a === 3 ? 0.15 : a === 4 ? -0.15 : 0.3;
        x = tx + lx * off * (sw === 0 ? 1 : -1); z = tz + lz * off * (sw === 0 ? 1 : -1);
      }
      if (probeGround(ctx, x, z, yTop, yS)) {
        swingTarget[0] = x; swingTarget[2] = z;
        probed[0] = x; probed[1] = z;
        return;
      }
    }
    // no foothold found: aim at the stance height (it will fall through if it is really a hole)
    swingTarget[1] = yS;
    swingNormal[0] = 0; swingNormal[1] = 1; swingNormal[2] = 0;
  }

  /**
   * Commit to a step with foot `sw`. If that foot still carries weight, a short weight shift
   * comes first (anticipatory postural adjustment): the centre of pressure moves under the
   * swing foot, which throws the body toward the stance foot, and the foot lifts once the
   * lateral capture point has moved over the stance foot (or the time is up).
   */
  function startSwing(ctx: BehaviourContext, sw: number, T: number, adjust: boolean): void {
    swingSide = sw;
    stepReported = false;
    v.swingDur = T;
    swingAdjust = adjust;
    swingTarget[0] = cand[0]!; swingTarget[2] = cand[1]!;
    v.swingTargetYaw = v.headingDes + (sw === 0 ? 0.08 : -0.08); // slight toe-out
    placeOnGround(ctx, sw);
    mode = MODE_STEP;
    lastSwing = sw;
    v.shiftT = 0;
    const urg = urgency();
    v.shiftMax = forcedSwing ? 1.0 : adjust ? 0.5 : BALANCE_TUNING.shiftMax + (BALANCE_TUNING.shiftMin - BALANCE_TUNING.shiftMax) * Math.max(urg, v.desperation);
    // no weight shift when the body is already falling onto the swing foot: the shift could
    // not reverse that in time, the foot is pulled up instead (knee first)
    const st = 1 - sw;
    const fdx = footPos[3 * sw]! - footPos[3 * st]!, fdz = footPos[3 * sw + 2]! - footPos[3 * st + 2]!;
    const feetDist = Math.sqrt(fdx * fdx + fdz * fdz);
    const lc = lateralCapture(sw);
    shifting = !BALANCE_TUNING.noShift && footContact[sw] === 1 && (adjust
      ? comLoad(sw) >= BALANCE_TUNING.closeLoad
      : lc > BALANCE_TUNING.shiftDone && lc < BALANCE_TUNING.shiftHopeless * feetDist);
    if (!shifting) liftOff(ctx);
  }

  /** 0 (calm) .. 1 (falling fast): from the COM speed and how far the capture point is outside the support. */
  function urgency(): number {
    const sp = Math.sqrt(vel[0]! * vel[0]! + vel[2]! * vel[2]!);
    return Math.min(Math.max(sp / 0.6 + -v.marginNow / 0.15, 0), 1);
  }

  /** Share of the body weight on foot `sw` estimated from the COM position along the feet line (0..1). */
  function comLoad(sw: number): number {
    const st = 1 - sw;
    const ax = footPos[3 * sw]! - footPos[3 * st]!, az = footPos[3 * sw + 2]! - footPos[3 * st + 2]!;
    const a2 = ax * ax + az * az;
    if (a2 < 1e-6) return 0.5;
    return Math.min(Math.max(((com[0]! - footPos[3 * st]!) * ax + (com[2]! - footPos[3 * st + 2]!) * az) / a2, 0), 1);
  }

  /** Capture point beyond the stance foot centre toward the swing side (m, heading frame). */
  function lateralCapture(sw: number): number {
    const st = 1 - sw;
    const sg = sw === 0 ? 1 : -1;
    const lx = HF[1]!, lz = -HF[0]!;
    return ((xi[0]! - footPos[3 * st]!) * lx + (xi[1]! - footPos[3 * st + 2]!) * lz) * sg;
  }

  function liftOff(ctx: BehaviourContext): void {
    const sw = swingSide;
    shifting = false;
    stance[sw] = 0;
    v.swingT = 0;
    v.shortAtLift = v.planShort;
    swingLifted = false;
    swingStart[0] = footPos[3 * sw]!; swingStart[1] = footPos[3 * sw + 1]!; swingStart[2] = footPos[3 * sw + 2]!;
    v.swingStartYaw = Math.atan2(footFwd[2 * sw]!, footFwd[2 * sw + 1]!);
    // every step clears the ground properly (a shuffle is not a step)
    v.swingHeight = params.stepHeight * (1 - 0.2 * v.desperation);
    if (!swingAdjust) stepCount++;
    totalSteps++;
    void ctx;
  }

  function touchdown(ctx: BehaviourContext): void {
    const sw = swingSide;
    stance[sw] = 1;
    planted[3 * sw] = footPos[3 * sw]!; planted[3 * sw + 1] = footPos[3 * sw + 1]!; planted[3 * sw + 2] = footPos[3 * sw + 2]!;
    plantedYaw[sw] = Math.atan2(footFwd[2 * sw]!, footFwd[2 * sw + 1]!);
    landTime[sw] = v.ctxTime;
    v.lastTouchdown = v.ctxTime;
    noContact[sw] = 0;
    mode = MODE_STAND;
    swingSide = -1;
    forcedSwing = false;
    // events tell the truth: footDown only closes a step that really left the ground
    if (stepReported) ctx.emit('footDown', { foot: sw === 0 ? 'l' : 'r', x: footPos[3 * sw]!, z: footPos[3 * sw + 2]! });
    stepReported = false;
    // the trailing foot is already coming off the ground (rolled off, or thrown up by the
    // landing): that is the next step; take it now rather than let it happen unannounced
    const o = 1 - sw;
    const ovx = footVel[3 * o]!, ovz = footVel[3 * o + 2]!;
    if (BALANCE_TUNING.adoptAtLanding && (footTouch[o] === 0 || ovx * ovx + ovz * ovz > 0.1 * 0.1)) {
      const T = Math.max(0.25, stepTime(urgency()) * 0.8);
      planTarget(o, T, cand);
      startSwing(ctx, o, T, false);
      shifting = false;
      liftOff(ctx);
      reportStep(ctx, o);
      return;
    }
    if (swingAdjust) return;
    // stagger bookkeeping: how far is the capture point still outside the new support?
    const m = twoRectDistance(rectL, rectR, xi, 0);
    if (m < 0) v.desperation = Math.min(Math.max(v.desperation + 0.2 + 2.5 * -m, 0), 1);
    else v.desperation *= 0.6;
    if (v.desperation > 0.25) v.legDecay = Math.max(0.35, v.legDecay * (1 - params.staggerDecay * v.desperation * (1.5 - 0.5 * v.weakness)));
  }

  function startFail(ctx: BehaviourContext, reason: string): void {
    mode = MODE_FAIL;
    v.failT = 0;
    failReason = reason;
    failPose.set(ctx.below.pose);
    // the last commanded pose is ours on the joints we drove; keep the previous output
    for (let j = 0; j < J; j++) {
      failPose[4 * j] = lastPose[4 * j]!; failPose[4 * j + 1] = lastPose[4 * j + 1]!;
      failPose[4 * j + 2] = lastPose[4 * j + 2]!; failPose[4 * j + 3] = lastPose[4 * j + 3]!;
      failTone0[j] = lastTone[j]!;
    }
    ctx.emit('balanceLost', { reason });
  }
  const lastPose = new Float32Array(J * 4);
  const lastTone = new Float32Array(J);

  function checkGiveUp(ctx: BehaviourContext): void {
    const s = ctx.sensors;
    if (!Number.isFinite(com[0]!) || !Number.isFinite(com[1]!) || !Number.isFinite(vel[0]!)) { startFail(ctx, 'invalidState'); return; }
    const w = v.weakness;
    const pelvisH = P[1]! - v.groundRef;
    if (pelvisH < standPelvisHeight * Math.min(0.95, params.giveUpHeight + 0.1 * (1 - w))) { startFail(ctx, 'pelvisLow'); return; }
    const tiltMax = (params.giveUpTilt * Math.PI / 180) * (0.7 + 0.3 * w);
    if (s.tilt > tiltMax) { startFail(ctx, 'tooMuchLean'); return; }
    if (disturbed && stepCount > Math.max(1, Math.round(params.maxSteps * (0.5 + 0.5 * w)))) { startFail(ctx, 'maxSteps'); return; }
    if (disturbed && v.staggerTime > params.maxStaggerTime) { startFail(ctx, 'staggerTimeout'); return; }
    if (footContact[0] === 0 && footContact[1] === 0) v.bothOff += ctx.dt; else v.bothOff = 0;
    if (v.bothOff > 0.3) { startFail(ctx, 'feetOffGround'); return; }
    let body = false;
    for (let i = 0; i < bodyPartList.length; i++) if (s.partContact[bodyPartList[i]!] === 1) { body = true; break; }
    if (body) v.bodyContactT += ctx.dt; else v.bodyContactT = 0;
    if (v.bodyContactT > 0.05) { startFail(ctx, 'bodyContact'); return; }
    // capture point hopelessly far from both feet
    let dMin = Infinity;
    for (let k = 0; k < 2; k++) {
      const dx = xi[0]! - footPos[3 * k]!, dz = xi[1]! - footPos[3 * k + 2]!;
      const d = Math.sqrt(dx * dx + dz * dz);
      if (d < dMin) dMin = d;
    }
    if (dMin > params.giveUpDistance * (0.7 + 0.3 * w)) startFail(ctx, 'captureUnreachable');
  }

  // ---- mode logic -------------------------------------------------------------------
  function updatePlanted(dt: number): void {
    for (let k = 0; k < 2; k++) {
      if (stance[k] !== 1) continue;
      if (footContact[k] === 1) {
        // The planted target stays where the foot landed. It only creeps toward the measured
        // sole while the foot is flat and still (real slip), never while it rolls or drags:
        // following a moving foot would be positive feedback.
        const fv = Math.abs(footVel[3 * k]!) + Math.abs(footVel[3 * k + 1]!) + Math.abs(footVel[3 * k + 2]!);
        if (footTilt[k]! < 0.06 && fv < 0.03) {
          const a = Math.min(1, dt * BALANCE_TUNING.plantedFollow);
          planted[3 * k] = planted[3 * k]! + (footPos[3 * k]! - planted[3 * k]!) * a;
          planted[3 * k + 1] = planted[3 * k + 1]! + (footPos[3 * k + 1]! - planted[3 * k + 1]!) * a;
          planted[3 * k + 2] = planted[3 * k + 2]! + (footPos[3 * k + 2]! - planted[3 * k + 2]!) * a;
        }
        noContact[k] = 0;
      } else {
        noContact[k] = noContact[k]! + dt;
      }
      rawAir[k] = footTouch[k] === 1 ? 0 : rawAir[k]! + 1;
    }
  }

  function standLogic(ctx: BehaviourContext): void {
    const dt = ctx.dt;
    updatePlanted(dt);
    buildSupport();
    const speed = Math.sqrt(vel[0]! * vel[0]! + vel[2]! * vel[2]!);
    if (polyN >= 3) {
      v.marginNow = (polygonSignedDistanceW(poly, polyN, xi, 0), GEOM[0]!);
      polygonClampInside(poly, polyN, xi, 0, COP_MARGIN, v2a, 0);
      // extrapolate the divergence only when the body actually moves: a slow lean with the
      // capture point near the edge is held by the ankles (prediction would cry wolf)
      const k = (Math.exp(v.omega * params.predictionTime) - 1) * Math.min(Math.max(speed / 0.15, 0), 1);
      v2b[0] = xi[0]! + (xi[0]! - v2a[0]!) * k;
      v2b[1] = xi[1]! + (xi[1]! - v2a[1]!) * k;
      v.predictedMargin = (polygonSignedDistanceW(poly, polyN, v2b, 0), GEOM[0]!);
    } else {
      v.marginNow = -1;
      v.predictedMargin = -1;
    }
    const thr = params.stepThreshold + 0.03 * (1 - v.weakness);
    let need = v.predictedMargin < thr;
    // a fast body with the capture point near the edge will not be held by the ankles: step now
    // (waiting only lets the unloaded foot slide and shortens the time for the step)
    if (speed > BALANCE_TUNING.fastSpeed && v.marginNow < BALANCE_TUNING.fastMargin) need = true;
    // a stance foot knocked off the ground: re-plant it
    let replant = -1;
    for (let k = 0; k < 2; k++) if (stance[k] === 1 && noContact[k]! > 0.1 && footClear[k]! > 0.03) replant = k;
    // a stance foot that left the ground by itself (thrown off by a hard landing or the push)
    // while the other one supports: turn it into a real, announced step right away
    let adopt = -1;
    for (let k = 0; k < 2; k++) {
      if (stance[k] === 1 && rawAir[k]! >= BALANCE_TUNING.adoptFrames && footTouch[1 - k] === 1 && footClear[k]! > 0.008) adopt = k;
    }
    if (adopt >= 0 && ctx.elapsed > 0.2) {
      const T = Math.max(0.25, stepTime(urgency()) * 0.8);
      planTarget(adopt, T, cand);
      startSwing(ctx, adopt, T, false);
      shifting = false;
      liftOff(ctx);
      reportStep(ctx, adopt);
      return;
    }
    if (ctx.elapsed < 0.2) { need = false; replant = -1; } // let the fade-in settle
    const sinceLand = v.ctxTime - v.lastTouchdown;

    // disturbance bookkeeping
    if (need || v.predictedMargin < 0.02 || speed > 0.2 || replant >= 0) {
      if (!disturbed) { disturbed = true; stepCount = 0; v.staggerTime = 0; adjustSteps = 0; }
    }
    if (disturbed) v.staggerTime += dt;

    if (BALANCE_TUNING.forceStepAt >= 0 && !forced && v.ctxTime >= BALANCE_TUNING.forceStepAt) {
      forced = true;
      const sw = BALANCE_TUNING.forceSide, st = 1 - sw, sg = sw === 0 ? 1 : -1;
      cand[0] = footPos[3 * st]! + sg * HF[1]! * BALANCE_TUNING.forceLat + HF[0]! * BALANCE_TUNING.forceLon;
      cand[1] = footPos[3 * st + 2]! - sg * HF[0]! * BALANCE_TUNING.forceLat + HF[1]! * BALANCE_TUNING.forceLon;
      v.holdLeft = BALANCE_TUNING.liftHold;
      forcedSwing = true;
      startSwing(ctx, sw, BALANCE_TUNING.forceT, true);
      return;
    }
    if ((need || replant >= 0) && sinceLand >= MIN_DOUBLE_SUPPORT) {
      adjustShift = false;
      // urgency from how far the capture point is outside the comfortable area
      const urg = urgency();
      let best = -1, bestCost = Infinity, bestT = 0;
      let bx = 0, bz = 0;
      for (let sw = 0; sw < 2; sw++) {
        if (replant >= 0 && sw !== replant) continue;
        const T = stepTime(urg);
        const c = planTarget(sw, T, cand);
        if (c < bestCost) { bestCost = c; best = sw; bestT = T; bx = cand[0]!; bz = cand[1]!; }
      }
      if (best >= 0) {
        cand[0] = bx; cand[1] = bz;
        startSwing(ctx, best, bestT, false);
        return;
      }
    }

    // closing / re-centring step: as soon as the body has settled enough after a recovery step,
    // the trailing (unloaded) foot comes back next to the other one (weight shift first if needed)
    const calm = speed < 0.12 && v.marginNow > 0.01 && sinceLand > 0.25;
    const settling = speed < BALANCE_TUNING.closeSpeed && v.marginNow > 0.015 && sinceLand > 0.2;
    let abnormal = -1;
    if (params.recentre && !BALANCE_TUNING.noRecentre && settling && adjustSteps < 3 && stance[0] === 1 && stance[1] === 1) abnormal = abnormalStance();
    if (abnormal >= 0) {
      const st = 1 - abnormal;
      const sigma = abnormal === 0 ? 1 : -1;
      const W = params.stanceWidth;
      // under the body, half a stance width to the side, at least the minimum width from the
      // other foot and not further than a normal stance from it
      const lx = HF[1]!, lz = -HF[0]!, fx = HF[0]!, fz = HF[1]!;
      const sx = planted[3 * st]!, sz = planted[3 * st + 2]!;
      const gx = xi[0]! + sigma * lx * W * 0.5, gz = xi[1]! + sigma * lz * W * 0.5;
      let lat = ((gx - sx) * lx + (gz - sz) * lz) * sigma;
      let lon = (gx - sx) * fx + (gz - sz) * fz;
      lat = Math.min(Math.max(lat, Math.max(MIN_WIDTH, W - 0.05)), W + 0.05);
      lon = Math.min(Math.max(lon, -0.12), 0.12);
      cand[0] = sx + sigma * lx * lat + fx * lon;
      cand[1] = sz + sigma * lz * lat + fz * lon;
      adjustSteps++;
      startSwing(ctx, abnormal, Math.max(params.stepDuration, 0.4), true);
      return;
    }

    // recovered?
    if (disturbed && calm && abnormal < 0 && speed < 0.06 && v.marginNow > 0.03) v.calmTimer += dt; else v.calmTimer = 0;
    if (disturbed && v.calmTimer > 0.3) {
      disturbed = false;
      stepCount = 0;
      v.staggerTime = 0;
      v.desperation = 0;
      v.calmTimer = 0;
      ctx.emit('balanceRecovered', RECOVERED);
    }
    if (!disturbed) {
      // stiffness recovers
      v.legDecay += (1 - v.legDecay) * Math.min(1, dt * 1.5);
      // heading follows the feet
      const fx = footFwd[0]! + footFwd[2]!, fz = footFwd[1]! + footFwd[3]!;
      if (fx * fx + fz * fz > 0.25) setHeading(v.headingDes + wrapPi(Math.atan2(fx, fz) - v.headingDes) * Math.min(1, dt * 0.8));
    }
  }

  /** Which foot to move to restore a normal stance, or -1 if the stance is fine. */
  function abnormalStance(): number {
    const fx = HF[0]!, fz = HF[1]!, lx = fz, lz = -fx;
    const dx = footPos[0]! - footPos[3]!, dz = footPos[2]! - footPos[5]!; // left − right
    const lat = dx * lx + dz * lz;
    const lon = dx * fx + dz * fz;
    const W = params.stanceWidth;
    const yawL = Math.abs(wrapPi(Math.atan2(footFwd[0]!, footFwd[1]!) - v.headingDes));
    const yawR = Math.abs(wrapPi(Math.atan2(footFwd[2]!, footFwd[3]!) - v.headingDes));
    const bad = Math.abs(lon) > 0.16 || lat < Math.max(0.1, W - 0.08) || lat > W + 0.14 || yawL > 0.5 || yawR > 0.5
      || Math.abs(footPos[1]! - footPos[4]!) > 0.3;
    if (!bad) return -1;
    if (Math.abs(footPos[1]! - footPos[4]!) > 0.3) return -1; // different levels (kerb, stairs): keep
    // move the foot farther from the COM (the less loaded, trailing one)
    const dl = (xi[0]! - footPos[0]!) ** 2 + (xi[1]! - footPos[2]!) ** 2;
    const dr = (xi[0]! - footPos[3]!) ** 2 + (xi[1]! - footPos[5]!) ** 2;
    return dl > dr ? 0 : 1;
  }

  function stepLogic(ctx: BehaviourContext): void {
    const dt = ctx.dt;
    updatePlanted(dt);
    buildSupport();
    const sw = swingSide;
    if (shifting) {
      if (disturbed) v.staggerTime += dt;
      v.shiftT += dt;
      if (!swingAdjust) {
        planTarget(sw, v.swingDur + Math.max(0, v.shiftMax - v.shiftT), cand);
        swingTarget[0] = cand[0]!; swingTarget[2] = cand[1]!;
        capToReported();
        const px = swingTarget[0]! - probed[0]!, pz = swingTarget[2]! - probed[1]!;
        if (px * px + pz * pz > 0.03 * 0.03) placeOnGround(ctx, sw);
      }
      reportStep(ctx, sw);
      let done = lateralCapture(sw) < BALANCE_TUNING.shiftDone;
      if (swingAdjust) done = comLoad(sw) < (forcedSwing ? BALANCE_TUNING.voluntaryLoad : BALANCE_TUNING.closeLoad);
      if (done || v.shiftT >= v.shiftMax || footContact[sw] === 0) liftOff(ctx);
      else return;
    }
    // single-leg stance hold (debug): freeze the swing at full clearance
    if (v.holdLeft > 0 && v.swingT >= 0.45 * v.swingDur) v.holdLeft -= dt;
    else v.swingT += dt;
    const s = v.swingT / v.swingDur;
    if (disturbed) v.staggerTime += dt;
    // continuous re-planning toward the capture point (not for re-centring steps)
    if (!swingAdjust && s < 0.72) {
      const Trem = Math.max(0.06, v.swingDur - v.swingT);
      planTarget(sw, Trem, cand);
      // abort: the capture point went to the other side (pushed again, opposite) early in the swing
      // (only a shortfall that GREW since lift-off: a reach-limited step keeps going)
      if (v.planShort > v.shortAtLift + BALANCE_TUNING.abortGrow && s < 0.35) {
        cand[0] = footPos[3 * sw]!; cand[1] = footPos[3 * sw + 2]!;
        swingStart[0] = footPos[3 * sw]!; swingStart[2] = footPos[3 * sw + 2]!;
        v.swingDur = v.swingT + 0.12;
      }
      // rate-limited target motion (no teleporting feet)
      const maxMove = 3.0 * dt;
      let dx = cand[0]! - swingTarget[0]!, dz = cand[1]! - swingTarget[2]!;
      const d = Math.sqrt(dx * dx + dz * dz);
      if (d > maxMove) { dx *= maxMove / d; dz *= maxMove / d; }
      swingTarget[0] = swingTarget[0]! + dx; swingTarget[2] = swingTarget[2]! + dz;
      capToReported();
      // the step has to get longer: give it a little more time (bounded)
      if (d > 0.05 && v.swingDur < params.stepDuration * 1.3) v.swingDur += dt * 0.5;
      const px = swingTarget[0]! - probed[0]!, pz = swingTarget[2]! - probed[1]!;
      if (px * px + pz * pz > 0.03 * 0.03) placeOnGround(ctx, sw);
    }
    // touchdown
    const c = footContact[sw] === 1;
    const touch = footTouch[sw] === 1;
    if (!touch || footClear[sw]! > 0.025) swingLifted = true;
    reportStep(ctx, sw);
    // land when the sole touches near the end of the swing (or near the target), never on a
    // scuff during the lift
    const ex = footPos[3 * sw]! - swingTarget[0]!, ez = footPos[3 * sw + 2]! - swingTarget[2]!;
    const nearTarget = ex * ex + ez * ez < 0.03 * 0.03;
    if ((touch || (c && s > 1)) && ((swingLifted && (s > BALANCE_TUNING.landAt || (s > 0.6 && nearTarget))) || s > 1)) { touchdown(ctx); return; }
    if (s > 1.8) touchdown(ctx);
  }

  // ---- posture ----------------------------------------------------------------------
  function computeLean(dt: number): void {
    let lxw = 0, lzw = 0;
    // hip strategy: capture point beyond the comfortable area of the support
    if (polyN >= 3) {
      polygonClampInside(poly, polyN, xi, 0, 0.035, v2a, 0);
      const ex = xi[0]! - v2a[0]!, ez = xi[1]! - v2a[1]!;
      // the hip strategy is a dynamic response (trunk pitched toward the fall while the hips
      // go back, a horizontal push on the ground); held statically it only moves the COM
      // toward the edge, so it fades with the speed of the body
      const sp0 = Math.sqrt(vel[0]! * vel[0]! + vel[2]! * vel[2]!);
      const k = params.hipStrategy * (mode === MODE_STEP ? 0.4 : 1) * Math.min(Math.max((sp0 - 0.05) / 0.3, 0), 1);
      lxw += k * ex; lzw += k * ez;
    }
    // stagger: lean into the direction of travel
    const sp = Math.sqrt(vel[0]! * vel[0]! + vel[2]! * vel[2]!);
    if (sp > 0.05 && v.desperation > 0) {
      const a = params.staggerLean * v.desperation * Math.min(1, sp / 0.8);
      lxw += (a * vel[0]!) / sp; lzw += (a * vel[2]!) / sp;
    }
    // sway
    if (noiseL) {
      const n = noiseL.update(dt);
      lxw += n * 0.006 * HF[1]!; lzw -= n * 0.006 * HF[0]!;
    }
    const m = Math.sqrt(lxw * lxw + lzw * lzw);
    if (m > 0.35) { lxw *= 0.35 / m; lzw *= 0.35 / m; }
    const a = Math.min(1, dt / 0.07);
    lean[0] = lean[0]! + (lxw - lean[0]!) * a;
    lean[1] = lean[1]! + (lzw - lean[1]!) * a;
  }

  /** Q = yaw(h) · tilt (pelvis share of the lean). */
  function computeQdes(dt: number): void {
    const sh = 0.5;
    let ax = lean[0]! * sh, az = lean[1]! * sh;
    // The stance legs hold the pelvis through PD springs, which sag under the trunk's weight.
    // Command past the target by a fraction of the measured tilt error, plus a slow bounded
    // integral, so the pelvis ends up where it is asked to be.
    {
      const x = Q[0]!, y = Q[1]!, z = Q[2]!, w = Q[3]!;
      const ux = 2 * (x * y - w * z), uz = 2 * (y * z + w * x);
      const ex = ux - ax, ez = uz - az;
      const ok = mode !== MODE_FAIL && (footContact[0] === 1 || footContact[1] === 1);
      if (ok) {
        pInt[0] = Math.min(Math.max(pInt[0]! + ex * dt * BALANCE_TUNING.pelvisKi, -0.15), 0.15);
        pInt[1] = Math.min(Math.max(pInt[1]! + ez * dt * BALANCE_TUNING.pelvisKi, -0.15), 0.15);
      }
      const kq = BALANCE_TUNING.pelvisKp;
      ax -= Math.min(Math.max(kq * ex, -0.15), 0.15) + pInt[0]!;
      az -= Math.min(Math.max(kq * ez, -0.15), 0.15) + pInt[1]!;
    }
    const ang = Math.sqrt(ax * ax + az * az);
    // tilt axis = up × lean direction = (lz, 0, −lx)/|l|
    let tx = 0, ty = 0, tz = 0, tw = 1;
    if (ang > 1e-9) {
      const s = Math.sin(ang / 2) / ang;
      tx = az * s; tz = -ax * s; tw = Math.cos(ang / 2);
    }
    const hy = Math.sin(v.headingDes / 2), hw = Math.cos(v.headingDes / 2);
    // tilt · yaw (tilt in world after yaw)
    Qdes[0] = tw * 0 + tx * hw + ty * 0 - tz * hy;
    Qdes[1] = tw * hy - tx * 0 + ty * hw + tz * 0;
    Qdes[2] = tw * 0 + tx * hy - ty * 0 + tz * hw;
    Qdes[3] = tw * hw - tx * 0 - ty * hy - tz * 0;
  }

  function computePelvisTarget(ctx: BehaviourContext): void {
    const dt = ctx.dt;
    // reference for the centre of mass
    let rx = 0, rz = 0, n = 0;
    for (let k = 0; k < 2; k++) {
      if (stance[k] !== 1 || noContact[k]! > 0.1) continue;
      rx += planted[3 * k]!; rz += planted[3 * k + 2]!; n++;
    }
    if (n === 0) { rx = com[0]!; rz = com[2]!; n = 1; }
    rx /= n; rz /= n;
    let shiftNow = false;
    if (mode === MODE_STEP && shifting) {
      const st = 1 - swingSide;
      const sg = swingSide === 0 ? 1 : -1;
      // aim a little past the stance foot centre (away from the swing foot)
      rx = planted[3 * st]! - sg * HF[1]! * BALANCE_TUNING.shiftPast;
      rz = planted[3 * st + 2]! + sg * HF[0]! * BALANCE_TUNING.shiftPast;
      if (swingAdjust) {
        // a calm closing step moves the weight only part of the way
        const dx = rx - com[0]!, dz = rz - com[2]!;
        const d = Math.sqrt(dx * dx + dz * dz);
        const m = BALANCE_TUNING.closeShiftMax;
        if (d > m) { rx = com[0]! + (dx * m) / d; rz = com[2]! + (dz * m) / d; }
      }
      shiftNow = true;
    } else if (adjustShift && adjustSide >= 0) {
      const st = 1 - adjustSide;
      const a = smooth01(v.adjustTimer / 0.3) * 0.85;
      rx += (planted[3 * st]! - rx) * a; rz += (planted[3 * st + 2]! - rz) * a;
    }
    const double = mode === MODE_STAND && n === 2;
    if (noiseX && noiseZ && double && !disturbed) {
      rx += noiseX.update(dt); rz += noiseZ.update(dt);
    }
    const g = params.ankleGain * (0.6 + 0.4 * v.weakness);
    const kp = shiftNow ? (swingAdjust ? BALANCE_TUNING.closeKp : BALANCE_TUNING.shiftKp) : (double ? BALANCE_TUNING.kpDouble : BALANCE_TUNING.kpSingle) * g;
    const kv = shiftNow ? (swingAdjust ? BALANCE_TUNING.closeKv : BALANCE_TUNING.shiftKv) : (double ? BALANCE_TUNING.kvDouble : BALANCE_TUNING.kvSingle) * g;
    const ex = rx - com[0]!, ez = rz - com[2]!;
    // integral only while quiet (it removes static sag; during recovery it would wind up)
    if (double && Math.abs(vel[0]!) + Math.abs(vel[2]!) < 0.1 && Math.abs(ex) + Math.abs(ez) < 0.05) {
      const lim = BALANCE_TUNING.kiLimit;
      integ[0] = Math.min(Math.max(integ[0]! + ex * dt * BALANCE_TUNING.ki, -lim), lim);
      integ[1] = Math.min(Math.max(integ[1]! + ez * dt * BALANCE_TUNING.ki, -lim), lim);
    } else {
      const d = Math.max(0, 1 - dt * 2);
      integ[0] = integ[0]! * d; integ[1] = integ[1]! * d;
    }
    let cx = rx + kp * ex - (kv * vel[0]!) / v.omega + integ[0]!;
    let cz = rz + kp * ez - (kv * vel[2]!) / v.omega + integ[1]!;
    let ox = cx - com[0]!, oz = cz - com[2]!;
    const ol = Math.sqrt(ox * ox + oz * oz);
    const maxOff = BALANCE_TUNING.maxComOffset;
    if (ol > maxOff) { ox *= maxOff / ol; oz *= maxOff / ol; cx = com[0]! + ox; cz = com[2]! + oz; }
    // Gravity feed-forward: a PD-driven ankle sags by mgh/K under the body's own weight; command
    // the pose that ends up where we want it (along the heading in double support, where the
    // wide stance makes the lateral direction much stiffer; both axes on one foot).
    {
      let ax = 0, az = 0, na = 0;
      for (let k = 0; k < 2; k++) {
        if (stance[k] !== 1 || noContact[k]! > 0.1) continue;
        ax += planted[3 * k]! - footFwd[2 * k]! * ankleBack; az += planted[3 * k + 2]! - footFwd[2 * k + 1]! * ankleBack; na++;
      }
      if (na > 0 && v.ankleK > 1) {
        ax /= na; az /= na;
        const h = com[1]! - v.groundRef;
        const r = Math.min(0.7, (BALANCE_TUNING.gravityFF * rig.totalMass * G * h) / (v.ankleK * na));
        let gx = -r * (cx - ax), gz = -r * (cz - az);
        if (na === 2) {
          const fx = HF[0]!, fz = HF[1]!;
          const along = gx * fx + gz * fz;
          gx = along * fx; gz = along * fz;
        }
        const gl = Math.sqrt(gx * gx + gz * gz);
        if (gl > 0.06) { gx *= 0.06 / gl; gz *= 0.06 / gl; }
        cx += gx; cz += gz;
      }
    }
    comCmd[0] = cx; comCmd[1] = cz;
    Pc[0] = cx + (P[0]! - com[0]!);
    Pc[2] = cz + (P[2]! - com[2]!);
    // height: the stance legs at the relaxed knee bend, lowered for reach and v.desperation
    computeQdes(dt);
    const knee = (params.kneeBend * Math.PI) / 180 + 0.12 * v.desperation + 0.08 * (1 - v.weakness);
    const span = legSpan(knee);
    let hipY = Infinity;
    for (let k = 0; k < 2; k++) {
      if (stance[k] !== 1) continue;
      ikOf(k).hipWorld(Pc, 0, Qdes, 0, hipW, 0);
      const fx = footFwd[2 * k]!, fz = footFwd[2 * k + 1]!;
      const axp = planted[3 * k]! - fx * ankleBack, azp = planted[3 * k + 2]! - fz * ankleBack;
      const dh2 = (hipW[0]! - axp) ** 2 + (hipW[2]! - azp) ** 2;
      const y = planted[3 * k + 1]! + ankleUp + Math.sqrt(Math.max(0.04, span * span - dh2));
      // hipW is relative to Pc with the pelvis offset; convert to a pelvis-centre height
      const py = y + (Pc[1]! - hipW[1]!);
      if (py < hipY) hipY = py;
    }
    if (mode === MODE_STEP && swingSide >= 0 && !shifting && swingLifted) {
      const sw = swingSide;
      ikOf(sw).hipWorld(Pc, 0, Qdes, 0, hipW, 0);
      const dh2 = (hipW[0]! - swingTarget[0]!) ** 2 + (hipW[2]! - swingTarget[2]!) ** 2;
      const reach = BALANCE_TUNING.swingReach * LEG;
      const y = swingTarget[1]! + ankleUp + Math.sqrt(Math.max(0.04, reach * reach - dh2)) + (Pc[1]! - hipW[1]!);
      const s = Math.min(Math.max(v.swingT / v.swingDur, 0), 1);
      const blend = smooth01((s - 0.25) / 0.45);
      const cur = hipY === Infinity ? y : hipY;
      if (y < cur) hipY = cur + (y - cur) * blend;
    }
    if (hipY === Infinity) hipY = P[1]!;
    hipY -= 0.04 * v.desperation;
    // never crouch deeper than a bounded amount below the normal stance height
    let gy = Infinity;
    for (let k = 0; k < 2; k++) if (stance[k] === 1 && planted[3 * k + 1]! < gy) gy = planted[3 * k + 1]!;
    if (gy === Infinity) gy = v.groundRef;
    const floor = gy + standPelvisHeight - BALANCE_TUNING.maxDrop - 0.05 * v.desperation;
    if (hipY < floor) hipY = floor;
    // rate limits relative to the actual pelvis
    // (on one leg the stance knee must not fold faster than the swing leg can get out of the way)
    Pc[1] = Math.min(Math.max(hipY, P[1]! - (mode === MODE_STEP ? 0.025 : 0.04)), P[1]! + BALANCE_TUNING.riseLimit);
    void pelvisAboveHip;
  }

  // ---- outputs ------------------------------------------------------------------------
  function writeLegs(ctx: BehaviourContext): void {
    const out = ctx.out;
    for (let k = 0; k < 2; k++) {
      const swing = mode === MODE_STEP && swingSide === k && !shifting;
      if (!swing) {
        // stance: flat on the ground normal, planted yaw; pelvis at the commanded pose
        solePt[0] = planted[3 * k]!; solePt[1] = planted[3 * k + 1]!; solePt[2] = planted[3 * k + 2]!;
        if (footContact[k] === 1) { nrmTmp[0] = footNrm[3 * k]!; nrmTmp[1] = footNrm[3 * k + 1]!; nrmTmp[2] = footNrm[3 * k + 2]!; }
        else { nrmTmp[0] = 0; nrmTmp[1] = 1; nrmTmp[2] = 0; }
        fwdTmp[0] = footFwd[2 * k]!; fwdTmp[1] = 0; fwdTmp[2] = footFwd[2 * k + 1]!;
        footRotation(nrmTmp, 0, fwdTmp, 0, mat, footQ, 0);
        kneeDir[0] = fwdTmp[0]!; kneeDir[1] = 0; kneeDir[2] = fwdTmp[2]!;
        if (stance[k] === 1 && noContact[k]! > 0.1) {
          // knocked foot waiting to be re-planted: keep it under the hip
          ikOf(k).solve(P, 0, Q, 0, solePt, 0, footQ, 0, kneeDir, 0, out.pose);
        } else {
          ikOf(k).solve(Pc, 0, Qdes, 0, solePt, 0, footQ, 0, kneeDir, 0, out.pose);
        }
      } else {
        swingReference(k);
        const r = ikOf(k).solve(P, 0, Q, 0, swingRef, 0, footQ, 0, kneeDir, 0, out.pose);
        debug.swingIk[0] = r.shortfall; debug.swingIk[1] = r.hipCorrection; debug.swingIk[2] = r.kneeCorrection; debug.swingIk[3] = r.ankleCorrection;
        if (BALANCE_TUNING.vfOn) swingForce(ctx, k);
      }
    }
    for (let i = 0; i < 6; i++) out.poseWeight[legJoints[i]!] = 1;
  }

  /** Swing foot reference (sole centre into swingRef, orientation into footQ, knee direction). */
  /**
   * Feed-forward for the swing leg as INTERNAL joint torques (equal and opposite on child and
   * parent part, so no net external wrench): a Cartesian virtual force on the sole that tracks
   * the reference path (PD on the error + reference acceleration) mapped through the leg's
   * Jacobian transpose, plus gravity compensation of the leg's own parts. Each joint torque is
   * clamped to a fraction of the joint's peak muscle torque (the drive keeps the rest).
   */
  function swingForce(ctx: BehaviourContext, k: number): void {
    const st = ctx.sensors.states;
    const h = 0.012;
    refAt(k, v.swingT - h, refP, 0);
    refAt(k, v.swingT, refP, 3);
    refAt(k, v.swingT + h, refP, 6);
    const T = BALANCE_TUNING;
    for (let a = 0; a < 3; a++) {
      const vr = (refP[6 + a]! - refP[a]!) / (2 * h);
      const ar = (refP[6 + a]! - 2 * refP[3 + a]! + refP[a]!) / (h * h);
      vfF[a] = T.vfKp * (refP[3 + a]! - footPos[3 * k + a]!) + T.vfKd * (vr - footVel[3 * k + a]!) + T.vfMass * ar;
    }
    const fm = Math.sqrt(vfF[0]! * vfF[0]! + vfF[1]! * vfF[1]! + vfF[2]! * vfF[2]!);
    if (fm > T.vfMax) { const sc = T.vfMax / fm; vfF[0] = vfF[0]! * sc; vfF[1] = vfF[1]! * sc; vfF[2] = vfF[2]! * sc; }
    // joint centres
    for (let i = 0; i < 3; i++) {
      const c = chainPart[3 * k + i]!, o = c * S;
      rotateInto(st[o + 3]!, st[o + 4]!, st[o + 5]!, st[o + 6]!, anchorLoc[3 * (3 * k + i)]!, anchorLoc[3 * (3 * k + i) + 1]!, anchorLoc[3 * (3 * k + i) + 2]!, jc, 3 * i);
      jc[3 * i] = jc[3 * i]! + st[o]!; jc[3 * i + 1] = jc[3 * i + 1]! + st[o + 1]!; jc[3 * i + 2] = jc[3 * i + 2]! + st[o + 2]!;
    }
    tauJ.fill(0);
    // virtual force at the sole: tau_j = (p - c_j) x F for every joint above the foot
    for (let i = 0; i < 3; i++) {
      const rx = footPos[3 * k]! - jc[3 * i]!, ry = footPos[3 * k + 1]! - jc[3 * i + 1]!, rz = footPos[3 * k + 2]! - jc[3 * i + 2]!;
      tauJ[3 * i] = ry * vfF[2]! - rz * vfF[1]!;
      tauJ[3 * i + 1] = rz * vfF[0]! - rx * vfF[2]!;
      tauJ[3 * i + 2] = rx * vfF[1]! - ry * vfF[0]!;
    }
    // gravity compensation: lift each leg part's weight through the joints proximal to it
    const gc = T.vfGravity;
    for (let pI = 0; pI < 3; pI++) {
      const part = chainPart[3 * k + pI]!, o = part * S;
      const fy = gc * rig.partMass[part]! * G;
      for (let i = 0; i <= pI; i++) {
        const rx = st[o]! - jc[3 * i]!, rz = st[o + 2]! - jc[3 * i + 2]!;
        // r x (0, fy, 0) = (-rz*fy, 0, rx*fy)
        tauJ[3 * i] = tauJ[3 * i]! - rz * fy;
        tauJ[3 * i + 2] = tauJ[3 * i + 2]! + rx * fy;
      }
    }
    // clamp per joint
    const strength = params.legStrength * (0.45 + 0.55 * params.strength);
    for (let i = 0; i < 3; i++) {
      const j = legJoints[3 * k + i]!;
      const lim = T.vfTorqueFrac * rig.jointMaxTorque[j]! * strength * ctx.below.torqueScale[j]!;
      const m = Math.sqrt(tauJ[3 * i]! * tauJ[3 * i]! + tauJ[3 * i + 1]! * tauJ[3 * i + 1]! + tauJ[3 * i + 2]! * tauJ[3 * i + 2]!);
      if (m > lim) { const sc = lim / m; tauJ[3 * i] = tauJ[3 * i]! * sc; tauJ[3 * i + 1] = tauJ[3 * i + 1]! * sc; tauJ[3 * i + 2] = tauJ[3 * i + 2]! * sc; }
    }
    // apply as torque pairs: pelvis -tau_hip, thigh tau_hip - tau_knee, shin tau_knee - tau_ankle, foot tau_ankle
    const as = ctx.out.assists;
    tq[0] = -tauJ[0]!; tq[1] = -tauJ[1]!; tq[2] = -tauJ[2]!; as.addTorque(pelvis, tq);
    for (let i = 0; i < 3; i++) {
      const nx = i < 2 ? tauJ[3 * i + 3]! : 0, ny = i < 2 ? tauJ[3 * i + 4]! : 0, nz = i < 2 ? tauJ[3 * i + 5]! : 0;
      tq[0] = tauJ[3 * i]! - nx; tq[1] = tauJ[3 * i + 1]! - ny; tq[2] = tauJ[3 * i + 2]! - nz;
      as.addTorque(chainPart[3 * k + i]!, tq);
    }
  }

  /**
   * Once a step has been announced, re-planning may only move its target a little: the
   * announced landing point is a promise.
   */
  function capToReported(): void {
    if (!stepReported) return;
    const r = BALANCE_TUNING.retargetMax;
    const dx = swingTarget[0]! - reported[0]!, dz = swingTarget[2]! - reported[1]!;
    const d2 = dx * dx + dz * dz;
    if (d2 <= r * r) return;
    const k = r / Math.sqrt(d2);
    swingTarget[0] = reported[0]! + dx * k; swingTarget[2] = reported[1]! + dz * k;
  }

  /**
   * 'step' is reported when the swing foot really starts to move: off the ground (raw contact)
   * or sliding faster than 0.1 m/s, which is where an independent observer sees the step begin.
   */
  function reportStep(ctx: BehaviourContext, sw: number): void {
    if (stepReported) return;
    const vx = footVel[3 * sw]!, vz = footVel[3 * sw + 2]!;
    if (footTouch[sw] === 1 && vx * vx + vz * vz < 0.1 * 0.1) return;
    stepReported = true;
    reported[0] = swingTarget[0]!; reported[1] = swingTarget[2]!;
    const dx = swingTarget[0]! - footPos[3 * sw]!, dz = swingTarget[2]! - footPos[3 * sw + 2]!;
    ctx.emit('step', { foot: sw === 0 ? 'l' : 'r', x: swingTarget[0]!, z: swingTarget[2]!, length: Math.sqrt(dx * dx + dz * dz) });
  }

  /** Swing foot reference position at swing time tw (s) into out[o..o+2]; the same path the IK follows. */
  function refAt(k: number, tw: number, out: Float64Array, o: number): void {
    const s = tw / v.swingDur;
    // horizontal travel completes before the end of the swing; the last part is the descent
    const sl = Math.min(Math.max(s / BALANCE_TUNING.hEnd, 0), 1);
    const h = minJerk(sl);
    let x = swingStart[0]! + (swingTarget[0]! - swingStart[0]!) * h;
    let z = swingStart[2]! + (swingTarget[2]! - swingStart[2]!) * h;
    // keep the swing path clear of the stance foot (no foot through the other leg)
    const st = 1 - k;
    const sigma = k === 0 ? 1 : -1;
    const lx = HF[1]!, lz = -HF[0]!;
    const fx0 = HF[0]!, fz0 = HF[1]!;
    const sx0 = footPos[3 * st]!, sz0 = footPos[3 * st + 2]!;
    const tLat = ((swingTarget[0]! - sx0) * lx + (swingTarget[2]! - sz0) * lz) * sigma;
    const crossing = tLat < MIN_WIDTH - 0.02;
    if (crossing) {
      // crossover in front: forward first, then across
      const lat0 = ((swingStart[0]! - sx0) * lx + (swingStart[2]! - sz0) * lz) * sigma;
      const lon0 = (swingStart[0]! - sx0) * fx0 + (swingStart[2]! - sz0) * fz0;
      const lon1 = (swingTarget[0]! - sx0) * fx0 + (swingTarget[2]! - sz0) * fz0;
      const lonP = lon0 + (lon1 - lon0) * smooth01(sl / 0.55);
      const latP = lat0 + (tLat - lat0) * smooth01((sl - 0.3) / 0.7);
      x = sx0 + sigma * lx * latP + fx0 * lonP;
      z = sz0 + sigma * lz * latP + fz0 * lonP;
    }
    const lat = ((x - sx0) * lx + (z - sz0) * lz) * sigma;
    if (!crossing && lat < PATH_WIDTH && s < 0.95) {
      const lonD = (x - footPos[3 * st]!) * HF[0]! + (z - footPos[3 * st + 2]!) * HF[1]!;
      if (Math.abs(lonD) < 0.3) {
        const push = (PATH_WIDTH - lat) * Math.sin(Math.PI * Math.min(Math.max(s, 0), 1));
        x += sigma * lx * push; z += sigma * lz * push;
      }
    }
    const up = swingTarget[1]! - swingStart[1]!;
    const sb = Math.min(Math.max(s, 0), 1);
    const sv = up > 0 ? minJerk(Math.min(1, sb * 2)) : minJerk(Math.min(Math.max((sb - 0.5) / 0.5, 0), 1));
    // clearance: quick lift (the knee pulls the foot up first), hold, lower in the last part
    const peak = BALANCE_TUNING.swingPeak, down = BALANCE_TUNING.descend;
    const bump = Math.min(smooth01(sb / peak), 1 - smooth01((sb - (1 - down)) / down));
    let y = swingStart[1]! + up * sv + v.swingHeight * bump;
    if (s > 1) y = swingTarget[1]! - Math.min(0.08, (s - 1) * v.swingDur * 0.5); // reach down for late ground
    else if (s > 0.92) y -= (s - 0.92) * 0.1; // aim a little into the ground to land
    out[o] = x; out[o + 1] = y; out[o + 2] = z;
  }

  /** Swing foot reference (sole centre into swingRef, orientation into footQ, knee direction). */
  function swingReference(k: number): void {
    const s = v.swingT / v.swingDur;
    const h = minJerk(Math.min(1, s + BALANCE_TUNING.swingLead / v.swingDur));
    refAt(k, v.swingT + BALANCE_TUNING.swingLead, swingRef, 0);
    const sb = Math.min(Math.max(s, 0), 1);
    // orientation: yaw interpolated; toes up mid-swing; flat on the target normal at landing
    const yaw = v.swingStartYaw + wrapPi(v.swingTargetYaw - v.swingStartYaw) * h;
    const fx = Math.sin(yaw), fz = Math.cos(yaw);
    const pitch = BALANCE_TUNING.toePitch * Math.sin(Math.PI * sb) * (1 - sb);
    const nb = smooth01((s - 0.5) / 0.4);
    let nx = swingNormal[0]! * nb, ny = 1 - nb + swingNormal[1]! * nb, nz = swingNormal[2]! * nb;
    // tilt the normal backward by the pitch (toes up)
    nx -= fx * pitch; nz -= fz * pitch;
    nrmTmp[0] = nx; nrmTmp[1] = ny; nrmTmp[2] = nz;
    fwdTmp[0] = fx; fwdTmp[1] = pitch; fwdTmp[2] = fz;
    footRotation(nrmTmp, 0, fwdTmp, 0, mat, footQ, 0);
    kneeDir[0] = fx; kneeDir[1] = 0; kneeDir[2] = fz;
  }

  function writeTrunk(ctx: BehaviourContext): void {
    const out = ctx.out;
    // spine takes the other half of the lean, in the pelvis heading frame
    const fx = HF[0]!, fz = HF[1]!;
    const fl = (lean[0]! * fx + lean[1]! * fz) * 0.5; // forward component (flexion)
    const ll = (lean[0]! * fz - lean[1]! * fx) * 0.5; // toward the left
    spineDofs[0] = fl * 0.5; spineDofs[1] = ll * 0.5; spineDofs[2] = 0;
    setJointDofs(rig, out.pose, lumbar, spineDofs);
    setJointDofs(rig, out.pose, thoracic, spineDofs);
    out.poseWeight[lumbar] = 1; out.poseWeight[thoracic] = 1;
    // head stays roughly level: neck/head take back part of the trunk lean
    headDofs[0] = -fl * 0.6; headDofs[1] = -ll * 0.6; headDofs[2] = 0;
    setJointDofs(rig, out.pose, neck, headDofs);
    headDofs[0] = -fl * 0.4; headDofs[1] = -ll * 0.4;
    setJointDofs(rig, out.pose, head, headDofs);
    out.poseWeight[neck] = 1; out.poseWeight[head] = 1;
  }

  function writeArms(ctx: BehaviourContext): void {
    const out = ctx.out;
    const t = params.armTone;
    for (let i = 0; i < armJoints.length; i++) {
      const j = armJoints[i]!;
      const o = 4 * j;
      out.pose[o] = relaxed[o]!; out.pose[o + 1] = relaxed[o + 1]!; out.pose[o + 2] = relaxed[o + 2]!; out.pose[o + 3] = relaxed[o + 3]!;
      out.poseWeight[j] = 1;
      out.tone[j] = t;
      out.toneWeight[j] = 1;
      out.dampingRatio[j] = 1.1;
    }
    out.tone[neck] = Math.max(t, 0.8); out.toneWeight[neck] = 1; out.dampingRatio[neck] = 1.2;
    out.tone[head] = Math.max(t, 0.8); out.toneWeight[head] = 1; out.dampingRatio[head] = 1.2;
  }

  function writeTones(ctx: BehaviourContext): void {
    const out = ctx.out;
    const w = v.weakness;
    const sc = 0.3 + 0.7 * w;
    const torque = params.legStrength * (0.45 + 0.55 * params.strength);
    for (let k = 0; k < 2; k++) {
      const swing = mode === MODE_STEP && swingSide === k && !shifting;
      const hip = ikOf(k).hipJoint, knee = ikOf(k).kneeJoint, ankle = ikOf(k).ankleJoint;
      if (swing) {
        const tone = Math.min(Math.max(params.swingStiffness * sc * (0.6 + 0.4 * v.legDecay), 0), TONE_MAX);
        // the hip moves the whole leg (large inertia), the knee only the shank: balance their
        // bandwidths so the foot follows its path instead of the knee folding first
        out.tone[hip] = Math.min(Math.max(tone * BALANCE_TUNING.swingHip, 0), TONE_MAX);
        out.tone[knee] = tone * BALANCE_TUNING.swingKnee; out.tone[ankle] = tone * 0.6;
        out.dampingRatio[hip] = BALANCE_TUNING.swingZeta; out.dampingRatio[knee] = BALANCE_TUNING.swingZeta; out.dampingRatio[ankle] = 1;
      } else {
        const tone = Math.min(Math.max(params.legStiffness * sc * v.legDecay, 0), TONE_MAX);
        out.tone[hip] = tone; out.tone[knee] = tone; out.tone[ankle] = tone * BALANCE_TUNING.ankleToneFactor;
        v.ankleK = rig.jointStiffness[ankle]! * tone * BALANCE_TUNING.ankleToneFactor * ctx.below.toneScale[ankle]!;
        // a planted leg carries the body: damp with the inertia above, not the (tiny) distal chain
        const planted01 = footContact[k] === 1 ? 1 : 0;
        out.dampingRatio[hip] = 1 + BALANCE_TUNING.dampHip * planted01;
        out.dampingRatio[knee] = 1 + BALANCE_TUNING.dampKnee * planted01;
        out.dampingRatio[ankle] = 1 + BALANCE_TUNING.dampAnkle * planted01;
      }
      out.toneWeight[hip] = 1; out.toneWeight[knee] = 1; out.toneWeight[ankle] = 1;
      out.torqueScale[hip] = torque; out.torqueScale[knee] = torque; out.torqueScale[ankle] = torque;
    }
    const tt = Math.min(Math.max(params.trunkStiffness * (0.4 + 0.6 * w) * (0.7 + 0.3 * v.legDecay), 0), TONE_MAX);
    out.tone[lumbar] = tt; out.tone[thoracic] = tt;
    out.toneWeight[lumbar] = 1; out.toneWeight[thoracic] = 1;
    out.dampingRatio[lumbar] = 1.4; out.dampingRatio[thoracic] = 1.4;
  }

  function writeFail(ctx: BehaviourContext): void {
    const out = ctx.out;
    v.failT += ctx.dt;
    const a = smooth01(v.failT / params.failRampTime);
    for (let j = 0; j < J; j++) {
      const r = rig.jointRegion[j];
      if (r !== 'leg_l' && r !== 'leg_r' && r !== 'spine') continue;
      const o = 4 * j;
      out.pose[o] = failPose[o]!; out.pose[o + 1] = failPose[o + 1]!; out.pose[o + 2] = failPose[o + 2]!; out.pose[o + 3] = failPose[o + 3]!;
      out.poseWeight[j] = 1;
      out.tone[j] = failTone0[j]! + (params.failTone - failTone0[j]!) * a;
      out.toneWeight[j] = 1;
      out.dampingRatio[j] = 1.2;
    }
    // neck/head keep a little tone
    for (let i = 0; i < 2; i++) {
      const o = 4 * (i === 0 ? neck : head);
      out.pose[o] = 0; out.pose[o + 1] = 0; out.pose[o + 2] = 0; out.pose[o + 3] = 1;
    }
    out.poseWeight[neck] = 1; out.poseWeight[head] = 1;
  }

  function remember(ctx: BehaviourContext): void {
    lastPose.set(ctx.out.pose);
    lastTone.set(ctx.out.tone);
  }

  function updateDebug(): void {
    debug.mode = mode;
    debug.swingSide = swingSide;
    debug.swingPhase = mode === MODE_STEP ? (shifting ? -v.shiftT : v.swingT / v.swingDur) : 0;
    debug.stepCount = stepCount;
    debug.totalSteps = totalSteps;
    debug.desperation = v.desperation;
    debug.legDecay = v.legDecay;
    debug.disturbed = disturbed;
    debug.predictedMargin = v.predictedMargin;
    debug.failReason = failReason;
  }

  // ---- behaviour ----------------------------------------------------------------------
  const ctrl: BalanceController = {
    debug,
    onStart(ctx) {
      readState(ctx);
      for (let k = 0; k < 2; k++) {
        stance[k] = 1;
        planted[3 * k] = footPos[3 * k]!; planted[3 * k + 1] = footPos[3 * k + 1]!; planted[3 * k + 2] = footPos[3 * k + 2]!;
        plantedYaw[k] = Math.atan2(footFwd[2 * k]!, footFwd[2 * k + 1]!);
        landTime[k] = -10;
      }
      setHeading(ctx.sensors.heading);
      lean[0] = 0; lean[1] = 0;
      integ[0] = 0; integ[1] = 0;
      mode = MODE_STAND;
      noiseX = new SmoothNoise(ctx.rng.fork(1), 0.25, params.swayAmplitude);
      noiseZ = new SmoothNoise(ctx.rng.fork(2), 0.2, params.swayAmplitude * 1.3);
      noiseL = new SmoothNoise(ctx.rng.fork(3), 0.3, 1);
      lastPose.set(ctx.below.pose);
      lastTone.set(ctx.below.tone);
      started = true;
    },
    update(ctx): BehaviourStatus {
      if (!started) ctrl.onStart!(ctx);
      v.ctxTime = ctx.time;
      readState(ctx);
      computeWeakness(ctx);
      if (mode !== MODE_FAIL) checkGiveUp(ctx);
      if (mode === MODE_STAND) standLogic(ctx);
      else if (mode === MODE_STEP) stepLogic(ctx);
      if (mode !== MODE_FAIL) {
        computeLean(ctx.dt);
        computePelvisTarget(ctx);
        writeLegs(ctx);
        writeTrunk(ctx);
        writeTones(ctx);
      } else {
        writeFail(ctx);
      }
      writeArms(ctx);
      if (mode !== MODE_FAIL) remember(ctx);
      updateDebug();
      if (mode === MODE_FAIL && v.failT >= params.failRampTime - 1e-9) return 'failed';
      return 'running';
    },
  };
  return ctrl;
}

const RECOVERED = Object.freeze({});
