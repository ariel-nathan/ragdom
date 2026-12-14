/**
 * Sensor system: body states + contacts + ground probes -> SensorFrame.
 * Pure maths, no physics engine. See ./types.ts for the field contract and
 * ./config.ts for every threshold.
 *
 * ALLOCATION POLICY. Everything is allocated in createSensorSystem. update()
 * runs a fixed sequence of stage functions that only read/write preallocated
 * typed arrays and fields of preallocated objects. To stay allocation-free under
 * V8 even where the optimizer declines to inline a call, internal calls pass
 * only arrays, objects, integers and booleans (never computed doubles), return
 * nothing / booleans, and scalars shared between stages live in a Float64Array
 * (`sc`) rather than in closure variables (a double written to a closure slot is
 * boxed). The one unavoidable exception is the user's GroundProbe, whose
 * contract signature takes three numbers: unless V8 inlines the probe, each
 * probe call boxes its three arguments (6 probes per update, see the report;
 * +4 corner probes per foot that is supported without contact points).
 *
 * ---------------------------------------------------------------------------
 * TERRAIN / MOVING GROUND (phase 2).
 *  - Support polygon: hull of each supporting foot's supportPoints = hull of its
 *    supporting contact points (so a sole half over a ledge contributes only the
 *    part that rests on something); supported without contact points (proximity /
 *    release hold): the sole corners with ground within FOOT_PROXIMITY_CLEARANCE
 *    below them (own probes), else all four corners. Everything is projected along
 *    gravity; margins are horizontal distances.
 *  - supportCenter.y: mean supporting-contact height per foot (probe / sole as
 *    fallbacks). pendulumHeight = com.y − supportCenter.y while supported, else
 *    comHeight; omega0 = sqrt(g / pendulumHeight).
 *  - Ground body / velocity: optional world inputs PartContacts.other /
 *    otherVelocity (per contact) and GroundProbe out.body / out.velocity. Missing
 *    inputs read as "static, unknown body" (velocity 0, body −1). The capture point
 *    uses comVel − frame.groundVelocity; slipSpeed is relative to the foot's ground.
 *  - Optional rig fields `stature` and `partInertiaDiag` (length 3·partCount) are
 *    used when present, else def.stature and the shape inertia.
 *
 * ---------------------------------------------------------------------------
 * POSTURE CLASSES (candidate rules, evaluated in this order; first match wins).
 * Notation: u = chestUp·worldUp, cf = chestForward·worldUp, cl = chestLeft·worldUp,
 * S = rig.def.stature, hP = pelvis centre height above the ground under the
 * pelvis, hC = comHeight. "touching" = not airborne (some world contact or a
 * supporting foot). Down-flags (contacts OR geometry, see config.ts):
 *   feetDown   = footL.contact || footR.contact (support rule incl. hysteresis)
 *   kneesDown  = some knee joint centre < KNEE_DOWN_MAX_HEIGHT above the ground
 *   handsDown  = some hand in world contact or its lowest point < PART_NEAR_GROUND
 *   pelvisDown = pelvis in world contact or its lowest point < PART_NEAR_GROUND
 *
 *  1. lying (prone / supine / side_l / side_r):
 *       touching && |u| < 0.5 && hP < 0.2·S && hC < 0.25·S. While the head and a foot both touch the
 *       world, u is taken relative to the incline from the feet to the head (if within
 *       LYING_MAX_INCLINE of horizontal): a body lying along stairs or a slope.
 *       The chest axis pointing most toward the ground picks the class:
 *       forward -> prone, backward -> supine, left -> side_l, right -> side_r
 *       (scores −cf, +cf, −cl, +cl; the current lying class gets a +0.15 bonus).
 *  2. allFours: touching && cf < −0.5 (chest faces the ground) && handsDown &&
 *       (kneesDown || feetDown) — and not lying, so the hips are raised.
 *  3. torso upright-ish (u > 0.5) and touching:
 *       seated   : pelvisDown && hP < 0.2·S
 *       kneeling : kneesDown
 *       upright  : feetDown && hP >= 0.42·S && min knee flexion < 25°
 *       crouched : feetDown && (hP < 0.42·S || both knees flexed >= 25°)
 *  4. other: anything else (inverted, airborne, lying on a high surface,
 *       standing bent over more than 60°, ...).
 * The reported posture switches to a new candidate only after that candidate
 * has been seen continuously for POSTURE_DWELL_TIME; postureTime is then the
 * time the candidate has been seen. The first update after reset adopts the
 * candidate immediately with postureTime 0.
 * ---------------------------------------------------------------------------
 */
import { GRAVITY, STATE_STRIDE } from '../core/types.js';
import { CONTACT_STRIDE } from '../backend/types.js';
import type { RigInfo } from '../rig/types.js';
import type { CompleteFootSensor, CompleteSensorFrame, CreateSensorSystem, PartContacts, Posture, SensorInput, SensorSystem } from './types.js';
import * as C from './config.js';
import {
  convexHull2D,
  polygonCentroid2D,
  qInvRotateXYZ,
  qMulConjArr,
  qRotateArr,
  signedDistanceToConvexPolygonArr,
  closestPointOnPolygonBoundaryArr,
  hypot2,
} from '../core/math.js';
import { SHAPE_BOX, SHAPE_CAPSULE, SHAPE_SPHERE, inertiaDiag, shapeParams, soleParams } from './shapes.js';
import { chestBodiesOf, chestPointInto } from '../rig/variants.js';

/** Hoisted config constant (a namespace access in the step path can allocate under some transforms). */
const LYING_MAX_INCLINE = C.LYING_MAX_INCLINE;

/** Maximum support polygon vertices (hull of both feet's support points). */
export const MAX_SUPPORT_VERTICES = 32;
/** Maximum vertices of one foot's supportPoints (hull of its contact points). */
export const MAX_FOOT_SUPPORT_POINTS = 16;
/** Raw supporting contact points kept per foot per step (extra points are ignored). */
const MAX_FOOT_RAW_POINTS = 32;

function makeFoot(): CompleteFootSensor {
  return {
    position: new Float64Array(3),
    velocity: new Float64Array(3),
    contact: false,
    contactCount: 0,
    groundNormal: new Float64Array([0, 1, 0]),
    groundHeight: Number.NaN,
    clearance: Infinity,
    slipSpeed: 0.5, // non-integer initial values give the fields a double representation from the start
    tilt: 0.5,
    load: 0.5,
    touching: false,
    corners: new Float64Array(12),
    cornerClearance: new Float64Array(4).fill(Number.NaN),
    supportPoints: new Float64Array(2 * MAX_FOOT_SUPPORT_POINTS),
    supportPointCount: 0,
    yaw: 0.5,
    phaseTime: 0.5,
    groundBody: -1,
    groundVelocity: new Float64Array(3),
    force: 0.5,
    cop: new Float64Array(3),
    copMargin: 0.5,
    copRaw: new Float64Array(3),
    copRawMargin: 0.5,
  };
}

function makeFrame(P: number): CompleteSensorFrame {
  return {
    time: 0.5,
    dt: 0.5,
    com: new Float64Array(3),
    comVel: new Float64Array(3),
    comAcc: new Float64Array(3),
    angularMomentum: new Float64Array(3),
    kineticEnergy: 0.5,
    maxPartSpeed: 0.5,
    pelvisForward: new Float64Array([0, 0, 1]),
    pelvisUp: new Float64Array([0, 1, 0]),
    pelvisLeft: new Float64Array([1, 0, 0]),
    chestForward: new Float64Array([0, 0, 1]),
    chestUp: new Float64Array([0, 1, 0]),
    chestLeft: new Float64Array([1, 0, 0]),
    facing: new Float64Array([0, 0, 1]),
    heading: 0.5,
    uprightness: 0.5,
    tilt: 0.5,
    tiltDirection: new Float64Array([0, 0, 1]),
    trunkAngVel: new Float64Array(3),
    groundHeight: Number.NaN,
    comHeight: 0.5,
    groundNormal: new Float64Array([0, 1, 0]),
    footL: makeFoot(),
    footR: makeFoot(),
    supportPolygon: new Float64Array(2 * MAX_SUPPORT_VERTICES),
    supportCount: 0,
    supportCenter: new Float64Array(3),
    groundVelocity: new Float64Array(3),
    pendulumHeight: 0.5,
    groundForce: 0.5,
    weightFraction: 0.5,
    cop: new Float64Array(3),
    copMargin: 0.5,
    partForce: new Float32Array(P),
    omega0: 0.5,
    capturePoint: new Float64Array(3),
    stabilityMargin: -Infinity,
    comMargin: -Infinity,
    fallDirection: new Float64Array([0, 0, 1]),
    partContact: new Uint8Array(P),
    partImpactSpeed: new Float32Array(P),
    partContactNormal: new Float32Array(3 * P),
    nonFootContact: false,
    airborne: true,
    airTime: 0.5,
    impactSpeed: 0.5,
    timeToImpact: new Float64Array([Infinity, Infinity, Infinity]),
    impactPoint: new Float64Array(3),
    posture: 'other',
    postureTime: 0.5,
    restTime: 0.5,
    states: new Float32Array(P * STATE_STRIDE),
  };
}

const LYING_CLASSES: readonly Posture[] = ['prone', 'supine', 'side_l', 'side_r'];

// Slots of the shared scalar array `sc`.
const S_DT = 0; // clamped step (s)
const S_GROUND_REF = 1; // ground height used for comHeight etc. (probe or fallback)
const S_LAST_GROUND = 2; // last valid ground height under the COM
const S_PENDING_TIME = 3; // how long the pending posture candidate has been seen
const S_FOOT_GROUND_SUM = 4; // sum of valid foot ground heights this step
const S_MARGIN = 5; // scratch result of the polygon distance
const SC_SIZE = 6;

const AXES = new Float64Array([1, 0, 0, 0, 1, 0, 0, 0, 1]); // X, Y, Z at offsets 0, 3, 6

/** Typed so callers that use createSensorSystem directly see the complete frame. */
export type CompleteSensorSystem = SensorSystem & { readonly frame: CompleteSensorFrame };

type ProbeOut = { height: number; normal: [number, number, number]; body?: number; velocity?: [number, number, number] };

/**
 * Probe at q = (x, z, fromY). True with out holding a finite height and a unit normal. Module level
 * (one function for every sensor system), not a closure of the factory: with a closure per sensor
 * system, a second system (a second world or character) left the groundProbe call in it not
 * inlined, and its three double arguments were boxed (about 50 B per probe, 6 probes per update).
 */
function probeGround(input: SensorInput, q: Float64Array, out: ProbeOut, vel: [number, number, number]): boolean {
  out.height = Number.NaN;
  const n = out.normal;
  n[0] = 0;
  n[1] = 1;
  n[2] = 0;
  // Optional outputs: sentinels mean "not reported by the world".
  out.body = -1;
  vel[0] = Number.NaN;
  vel[1] = Number.NaN;
  vel[2] = Number.NaN;
  if (!input.groundProbe(q[0]!, q[1]!, q[2]!, out)) return false;
  if (!Number.isFinite(out.height)) return false;
  if (typeof out.body !== 'number' || !(out.body >= 0)) out.body = -1;
  const l = Math.sqrt(n[0] * n[0] + n[1] * n[1] + n[2] * n[2]);
  if (l > 1e-9 && l < Infinity) {
    n[0] /= l;
    n[1] /= l;
    n[2] /= l;
  } else {
    n[0] = 0;
    n[1] = 1;
    n[2] = 0;
  }
  return true;
}

export const createSensorSystem: (rig: RigInfo) => CompleteSensorSystem = (rig: RigInfo): CompleteSensorSystem => {
  const P = rig.partCount;
  const def = rig.def;
  // Optional rig fields (being added to RigInfo): used when present, else derived here.
  const rigExtra = rig as RigInfo & { readonly stature?: number; readonly partInertiaDiag?: ArrayLike<number> };
  const stature = rigExtra.stature !== undefined && rigExtra.stature > 0 ? rigExtra.stature : def.stature > 0 ? def.stature : 1.75;
  const frame = makeFrame(P);
  const st = frame.states;
  const g = GRAVITY;

  // ---- per-part constants ---------------------------------------------------
  const mass = new Float64Array(P);
  let massSum = 0;
  for (let p = 0; p < P; p++) massSum += Math.max(0, rig.partMass[p] ?? 0);
  for (let p = 0; p < P; p++) mass[p] = massSum > 0 ? Math.max(0, rig.partMass[p] ?? 0) : 1;
  const invTotalMass = 1 / (massSum > 0 ? massSum : P);

  const inertia = new Float64Array(3 * P);
  const shapeKind = new Int8Array(P);
  const shapeA = new Float64Array(P);
  const shapeB = new Float64Array(P);
  const shapeC = new Float64Array(P);
  const restQ = new Float64Array(4 * P);
  const isTrunk = new Uint8Array(P);
  const footSide = new Int8Array(P).fill(-1);
  const partDefs = rig.partNames.map((name, i) => def.parts.find((d) => d.name === name) ?? def.parts[i]);
  for (let p = 0; p < P; p++) {
    const pd = partDefs[p];
    const sp = pd ? shapeParams(pd.shape) : shapeParams({ kind: 'sphere', radius: 0.05 });
    shapeKind[p] = sp.kind;
    shapeA[p] = sp.a;
    shapeB[p] = sp.b;
    shapeC[p] = sp.c;
    inertiaDiag(sp, mass[p]!, inertia, 3 * p);
    const rid = rigExtra.partInertiaDiag;
    if (rid && rid.length >= 3 * P) {
      // Principal moments from the rig (body frame), when it provides them.
      for (let k = 0; k < 3; k++) {
        const v = rid[3 * p + k]!;
        if (v >= 0 && v < Infinity) inertia[3 * p + k] = v;
      }
    }
    for (let k = 0; k < 4; k++) restQ[4 * p + k] = rig.partRestRotation[4 * p + k] ?? (k === 3 ? 1 : 0);
    if (p === rig.pelvis || p === rig.chest || rig.partRegion[p] === 'spine') isTrunk[p] = 1;
  }
  footSide[rig.footL] = 0;
  footSide[rig.footR] = 1;

  // Feet: index, sole geometry (body frame), knee joint centre (body frame of the shin).
  const footIdx = new Int32Array([rig.footL, rig.footR]);
  const soleLocal = new Float64Array(6); // (0, -depth, 0) per foot
  const soleHalf = new Float64Array(4); // halfX, halfZ per foot
  const cornerLocal = new Float64Array(24); // 4 corners × xyz per foot, body frame
  const kneeIdx = new Int32Array(2);
  const kneeLocal = new Float64Array(6);
  for (let s = 0; s < 2; s++) {
    const f = footIdx[s]!;
    const sp = soleParams({ kind: shapeKind[f]!, a: shapeA[f]!, b: shapeB[f]!, c: shapeC[f]! });
    soleLocal[3 * s + 1] = -sp.depth;
    soleHalf[2 * s] = sp.halfX;
    soleHalf[2 * s + 1] = sp.halfZ;
    // Corners: toe-left, toe-right, heel-right, heel-left (left = +X, toe = +Z of the foot body).
    for (let k = 0; k < 4; k++) {
      cornerLocal[12 * s + 3 * k] = k === 0 || k === 3 ? sp.halfX : -sp.halfX;
      cornerLocal[12 * s + 3 * k + 1] = -sp.depth;
      cornerLocal[12 * s + 3 * k + 2] = k < 2 ? sp.halfZ : -sp.halfZ;
    }
    const shin = rig.partParent[f] ?? -1;
    const k = shin >= 0 ? shin : f;
    kneeIdx[s] = k;
    const anchor = partDefs[k]?.joint?.anchor;
    if (anchor) {
      // Rest offset (world, character at heading 0) -> body frame of the shin.
      const ox = anchor[0] - (rig.partRestPosition[3 * k] ?? 0);
      const oy = anchor[1] - (rig.partRestPosition[3 * k + 1] ?? 0);
      const oz = anchor[2] - (rig.partRestPosition[3 * k + 2] ?? 0);
      qInvRotateXYZ(restQ[4 * k]!, restQ[4 * k + 1]!, restQ[4 * k + 2]!, restQ[4 * k + 3]!, ox, oy, oz, kneeLocal, 3 * s);
    }
  }
  /** Thigh (parent of the shin) per side, for knee flexion; -1 when the rig has none. */
  const thighIdx = new Int32Array(2);
  for (let s = 0; s < 2; s++) thighIdx[s] = kneeIdx[s] !== footIdx[s] ? (rig.partParent[kneeIdx[s]!] ?? -1) : -1;
  const kq = new Float64Array(12);
  const handIdx = new Int32Array([rig.handL, rig.handR]);
  /** Prediction parts: 0 head, 1 chest, 2 pelvis; on the spine4 variant 3 = the bottom half of today's chest body (the
   * chest's time to impact is the earlier of its two halves, as for today's single body). */
  const chestB = chestBodiesOf(rig);
  const predIdx = new Int32Array(chestB.length === 2 ? [rig.head, rig.chest, rig.pelvis, chestB[0]!] : [rig.head, rig.chest, rig.pelvis]);
  const NPRED = predIdx.length;
  /** Today's chest point (position, velocity): the chest body's own on today's rig, the halves' centre on the spine4 variant. */
  const chestPt = new Float64Array(6);
  /** Per prediction part: last vertical velocity and smoothed downward acceleration (m/s², g until measured). */
  const predPrevVy = new Float64Array(NPRED);
  const predAccDown = new Float64Array(NPRED);
  /** Per prediction part: the downward acceleration the last prediction used (m/s²). */
  const predAcc = new Float64Array(NPRED);
  const ttiAccAlpha = C.TTI_ACC_SMOOTHING;
  const ttiAccFloor = C.TTI_SUPPORTED_ACC_MIN * GRAVITY;
  const cosFootContactTilt = Math.cos(C.FOOT_CONTACT_MAX_TILT);
  const cosProxTilt = Math.cos(C.FOOT_PROXIMITY_MAX_TILT);

  // ---- scratch ----------------------------------------------------------------
  const sc = new Float64Array(SC_SIZE);
  const probeOut: ProbeOut = {
    height: 0.5,
    normal: [0.5, 1, 0.5],
    body: -1,
    velocity: [0.5, 0.5, 0.5],
  };
  const probeVel = probeOut.velocity!;
  const probeQuery = new Float64Array(3); // x, z, fromY
  const tmp = new Float64Array(12);
  const qRel = new Float64Array(4);
  const low = new Float64Array(P); // lowest-point depth below the centre, per part (computed on demand)
  const footUp = new Float64Array(6);
  const footCount = new Int32Array(2);
  const footNormalSum = new Float64Array(6);
  const footEvidence = new Uint8Array(2);
  const footImpulse = new Float64Array(2);
  const footProbeOk = new Uint8Array(2);
  const footProbeNormal = new Float64Array(6);
  const partContactCount = new Int32Array(P);
  const corners = new Float64Array(2 * MAX_SUPPORT_VERTICES);
  const hullWork = new Float64Array(6 * Math.max(MAX_SUPPORT_VERTICES, MAX_FOOT_RAW_POINTS));
  const hullOut = new Float64Array(2 * MAX_FOOT_RAW_POINTS);
  /** Supporting contact points (x, z) per foot this step. */
  const footPts = new Float64Array(2 * 2 * MAX_FOOT_RAW_POINTS);
  const footPtsN = new Int32Array(2);
  /** Ground reaction sums: [impL, impR, impTotal] and impulse-weighted point sums [L xyz, R xyz, total xyz]. */
  const grfImp = new Float64Array(3);
  const grfCop = new Float64Array(9);
  /** Normal impulse per part (sum of its non-self slots). */
  const partImp = new Float64Array(P);
  /** Sum of the supporting contact points' heights per foot (all of them, not only the kept ones). */
  const footPtsY = new Float64Array(2);
  const footPtsYN = new Int32Array(2);
  /** Supporting-contact ground body (first seen) and summed other-body point velocity per foot. */
  const footCtBody = new Int32Array(2);
  const footCtVel = new Float64Array(6);
  const footCtVelN = new Int32Array(2);
  /** Probe results per foot: hit body (-1 unknown) and point velocity (validity flag). */
  const footProbeBody = new Int32Array(2);
  const footProbeVel = new Float64Array(6);
  const footProbeVelOk = new Uint8Array(2);
  const footProbePoint = new Float64Array(6);
  const comProbeVel = new Float64Array(3);
  const predGround = new Float64Array(NPRED);
  const pt2 = new Float64Array(2);

  // ---- per-step flags (integers / booleans only) ------------------------------
  let atRest = false;
  let anyContact = false;
  let footGroundN = 0;

  // ---- history (cleared by reset) ---------------------------------------------
  let hasHistory = false;
  let accInit = false;
  let lastGroundValid = false;
  const prevComVel = new Float64Array(3);
  const footHold = new Float64Array(2);
  const footSupportPrev = new Uint8Array(2);
  let pendingPosture: Posture = 'other';
  let comProbeVelOk = false;

  function reset(): void {
    hasHistory = false;
    accInit = false;
    lastGroundValid = false;
    sc.fill(0);
    prevComVel.fill(0);
    footHold.fill(0);
    footSupportPrev.fill(0);
    frame.footL.phaseTime = 0;
    frame.footR.phaseTime = 0;
    pendingPosture = 'other';
    frame.comAcc.fill(0);
    frame.airTime = 0;
    frame.restTime = 0;
    frame.postureTime = 0;
    frame.posture = 'other';
    frame.heading = 0;
    frame.facing[0] = 0;
    frame.facing[1] = 0;
    frame.facing[2] = 1;
    frame.footL.contact = false;
    frame.footR.contact = false;
  }

  /** low[p] = depth of part p's lowest point below its centre at its current orientation. */
  function computeLowest(p: number): void {
    const o = p * STATE_STRIDE;
    const qx = st[o + 3]!, qy = st[o + 4]!, qz = st[o + 5]!, qw = st[o + 6]!;
    const kind = shapeKind[p]!;
    const yy = 1 - 2 * (qx * qx + qz * qz); // y component of the rotated local Y axis
    if (kind === SHAPE_SPHERE) low[p] = shapeA[p]!;
    else if (kind === SHAPE_CAPSULE) low[p] = Math.abs(yy) * shapeA[p]! + shapeB[p]!;
    else if (kind === SHAPE_BOX) {
      const xy = 2 * (qx * qy + qw * qz);
      const zy = 2 * (qy * qz - qw * qx);
      low[p] = Math.abs(xy) * shapeA[p]! + Math.abs(yy) * shapeB[p]! + Math.abs(zy) * shapeC[p]!;
    } else low[p] = 0;
  }

  /** Probe at probeQuery (x, z, fromY). True with probeOut holding a finite height and a unit normal. */
  function probe(input: SensorInput): boolean {
    return probeGround(input, probeQuery, probeOut, probeVel);
  }

  /** Copy the probe's reported hit velocity into arr[o..o+2]; false (arr untouched) when not reported. */
  function probeVelocityInto(arr: Float64Array, o: number): boolean {
    const pv = probeOut.velocity;
    if (pv !== probeVel) probeOut.velocity = probeVel; // a probe that replaced the array: keep ours next time
    if (!pv) return false;
    const x = pv[0], y = pv[1], z = pv[2];
    if (!(x * 0 === 0 && y * 0 === 0 && z * 0 === 0)) return false; // NaN / Infinity / not written
    arr[o] = x;
    arr[o + 1] = y;
    arr[o + 2] = z;
    return true;
  }

  /** Rest-relative axes of part p into fwd / up / left. */
  function partAxes(p: number, fwd: Float64Array, up: Float64Array, left: Float64Array): void {
    qMulConjArr(st, p * STATE_STRIDE + 3, restQ, 4 * p, qRel, 0);
    qRotateArr(qRel, 0, AXES, 6, fwd, 0, false);
    qRotateArr(qRel, 0, AXES, 3, up, 0, false);
    qRotateArr(qRel, 0, AXES, 0, left, 0, false);
  }

  // =========================== stages ===========================================

  function stageBody(): void {
    let cx = 0, cy = 0, cz = 0, cvx = 0, cvy = 0, cvz = 0;
    let maxSp2 = 0;
    let rest = true;
    let twx = 0, twy = 0, twz = 0, tm = 0;
    const restLin2 = C.REST_MAX_LINEAR_SPEED * C.REST_MAX_LINEAR_SPEED;
    const restAng2 = C.REST_MAX_ANGULAR_SPEED * C.REST_MAX_ANGULAR_SPEED;
    for (let p = 0; p < P; p++) {
      const o = p * STATE_STRIDE;
      const m = mass[p]!;
      const vx = st[o + 7]!, vy = st[o + 8]!, vz = st[o + 9]!;
      const wx = st[o + 10]!, wy = st[o + 11]!, wz = st[o + 12]!;
      cx += m * st[o]!;
      cy += m * st[o + 1]!;
      cz += m * st[o + 2]!;
      cvx += m * vx;
      cvy += m * vy;
      cvz += m * vz;
      const sp2 = vx * vx + vy * vy + vz * vz;
      const w2 = wx * wx + wy * wy + wz * wz;
      if (sp2 > maxSp2) maxSp2 = sp2;
      if (sp2 > restLin2 || w2 > restAng2) rest = false;
      if (isTrunk[p] === 1) {
        twx += m * wx;
        twy += m * wy;
        twz += m * wz;
        tm += m;
      }
    }
    atRest = rest;
    const com = frame.com, comVel = frame.comVel;
    com[0] = cx * invTotalMass;
    com[1] = cy * invTotalMass;
    com[2] = cz * invTotalMass;
    comVel[0] = cvx * invTotalMass;
    comVel[1] = cvy * invTotalMass;
    comVel[2] = cvz * invTotalMass;
    frame.maxPartSpeed = Math.sqrt(maxSp2);
    const tw = frame.trunkAngVel;
    if (tm > 0) {
      tw[0] = twx / tm;
      tw[1] = twy / tm;
      tw[2] = twz / tm;
    } else {
      tw[0] = 0;
      tw[1] = 0;
      tw[2] = 0;
    }
  }

  /** Angular momentum about the COM (orbital + spin with world-rotated principal inertia) and kinetic energy. */
  function stageMomentum(): void {
    const cx = frame.com[0]!, cy = frame.com[1]!, cz = frame.com[2]!;
    const cvx = frame.comVel[0]!, cvy = frame.comVel[1]!, cvz = frame.comVel[2]!;
    let lx = 0, ly = 0, lz = 0, ke = 0;
    for (let p = 0; p < P; p++) {
      const o = p * STATE_STRIDE;
      const m = mass[p]!;
      const rx = st[o]! - cx, ry = st[o + 1]! - cy, rz = st[o + 2]! - cz;
      const vx = st[o + 7]!, vy = st[o + 8]!, vz = st[o + 9]!;
      const ux = vx - cvx, uy = vy - cvy, uz = vz - cvz;
      lx += m * (ry * uz - rz * uy);
      ly += m * (rz * ux - rx * uz);
      lz += m * (rx * uy - ry * ux);
      ke += 0.5 * m * (vx * vx + vy * vy + vz * vz);
      // Body-frame angular velocity, times the principal moments, back to world.
      qRotateArr(st, o + 3, st, o + 10, tmp, 0, true);
      const ix = inertia[3 * p]!, iy = inertia[3 * p + 1]!, iz = inertia[3 * p + 2]!;
      const bx = tmp[0]!, by = tmp[1]!, bz = tmp[2]!;
      ke += 0.5 * (ix * bx * bx + iy * by * by + iz * bz * bz);
      tmp[3] = ix * bx;
      tmp[4] = iy * by;
      tmp[5] = iz * bz;
      qRotateArr(st, o + 3, tmp, 3, tmp, 6, false);
      lx += tmp[6]!;
      ly += tmp[7]!;
      lz += tmp[8]!;
    }
    const L = frame.angularMomentum;
    L[0] = lx;
    L[1] = ly;
    L[2] = lz;
    frame.kineticEnergy = ke;
  }

  /** Finite difference of comVel, first-order low-pass (exact exponential factor). 0 on the first frame. */
  function stageAcceleration(): void {
    const acc = frame.comAcc, v = frame.comVel;
    const dt = sc[S_DT]!;
    if (!hasHistory) {
      acc[0] = 0;
      acc[1] = 0;
      acc[2] = 0;
    } else if (dt > 0) {
      const ax = (v[0]! - prevComVel[0]!) / dt, ay = (v[1]! - prevComVel[1]!) / dt, az = (v[2]! - prevComVel[2]!) / dt;
      if (!accInit) {
        acc[0] = ax;
        acc[1] = ay;
        acc[2] = az;
        accInit = true;
      } else {
        const a = 1 - Math.exp(-dt / C.COM_ACC_SMOOTHING_TAU);
        acc[0] = acc[0]! + a * (ax - acc[0]!);
        acc[1] = acc[1]! + a * (ay - acc[1]!);
        acc[2] = acc[2]! + a * (az - acc[2]!);
      }
    }
    prevComVel[0] = v[0]!;
    prevComVel[1] = v[1]!;
    prevComVel[2] = v[2]!;
  }

  function stageOrientation(): void {
    partAxes(rig.pelvis, frame.pelvisForward, frame.pelvisUp, frame.pelvisLeft);
    partAxes(rig.chest, frame.chestForward, frame.chestUp, frame.chestLeft);
    // Heading = twist of the rest-relative orientation about world Y,
    // atan2(f.x − l.z, l.x + f.z); continuous except fully upside down (config.ts).
    const pf = frame.pelvisForward, pl = frame.pelvisLeft;
    let hx = pf[0]! - pl[2]!, hz = pl[0]! + pf[2]!;
    const min2 = C.HEADING_MIN_SIGNAL * C.HEADING_MIN_SIGNAL;
    if (hx * hx + hz * hz < min2) {
      const cf = frame.chestForward, cl = frame.chestLeft;
      hx = cf[0]! - cl[2]!;
      hz = cl[0]! + cf[2]!;
    }
    if (hx * hx + hz * hz >= min2) frame.heading = Math.atan2(hx, hz); // else keep the previous heading
    const h = frame.heading;
    frame.facing[0] = Math.sin(h);
    frame.facing[1] = 0;
    frame.facing[2] = Math.cos(h);
    frame.uprightness = frame.chestUp[1]!;

    const po = rig.pelvis * STATE_STRIDE;
    // pelvis -> today's chest point (on the spine4 variant the centre of the two halves of today's chest body, not the top
    // half's own centre half a body higher, so the same lean reads as the same tilt on both rigs)
    chestPointInto(rig, st, chestPt, 0);
    const dx = chestPt[0]! - st[po]!, dy = chestPt[1]! - st[po + 1]!, dz = chestPt[2]! - st[po + 2]!;
    const dh = Math.sqrt(dx * dx + dz * dz);
    const dl = Math.sqrt(dh * dh + dy * dy);
    frame.tilt = dl > 0 ? Math.atan2(dh, dy) : 0;
    const td = frame.tiltDirection;
    if (dl > 0 && dh > C.TILT_DIR_MIN_HORIZONTAL * dl) {
      td[0] = dx / dh;
      td[1] = 0;
      td[2] = dz / dh;
    } else if (!hasHistory) {
      td[0] = frame.facing[0]!;
      td[1] = 0;
      td[2] = frame.facing[2]!;
    }
  }

  /** Sole centre position / velocity and the foot's up axis (needed by the contact pass). */
  function stageFootGeometry(): void {
    for (let s = 0; s < 2; s++) {
      const o = footIdx[s]! * STATE_STRIDE;
      qRotateArr(st, o + 3, AXES, 3, footUp, 3 * s, false);
      const foot = s === 0 ? frame.footL : frame.footR;
      qRotateArr(st, o + 3, soleLocal, 3 * s, tmp, 0, false);
      const rx = tmp[0]!, ry = tmp[1]!, rz = tmp[2]!;
      const pos = foot.position, vel = foot.velocity;
      pos[0] = st[o]! + rx;
      pos[1] = st[o + 1]! + ry;
      pos[2] = st[o + 2]! + rz;
      const wx = st[o + 10]!, wy = st[o + 11]!, wz = st[o + 12]!;
      vel[0] = st[o + 7]! + (wy * rz - wz * ry);
      vel[1] = st[o + 8]! + (wz * rx - wx * rz);
      vel[2] = st[o + 9]! + (wx * ry - wy * rx);
      // Sole corners (world).
      const cw = foot.corners;
      for (let k = 0; k < 4; k++) {
        qRotateArr(st, o + 3, cornerLocal, 12 * s + 3 * k, tmp, 0, false);
        cw[3 * k] = st[o]! + tmp[0]!;
        cw[3 * k + 1] = st[o + 1]! + tmp[1]!;
        cw[3 * k + 2] = st[o + 2]! + tmp[2]!;
      }
      // Foot yaw: twist of the rest-relative orientation about +Y (as the body heading).
      const fp = footIdx[s]!;
      qMulConjArr(st, o + 3, restQ, 4 * fp, qRel, 0);
      qRotateArr(qRel, 0, AXES, 6, tmp, 0, false); // forward
      qRotateArr(qRel, 0, AXES, 0, tmp, 3, false); // left
      const hx = tmp[0]! - tmp[5]!, hz = tmp[3]! + tmp[2]!;
      if (hx * hx + hz * hz >= C.HEADING_MIN_SIGNAL * C.HEADING_MIN_SIGNAL) foot.yaw = Math.atan2(hx, hz);
      else if (!hasHistory) foot.yaw = frame.heading;
    }
  }

  function stageContacts(cts: PartContacts): void {
    const pc = frame.partContact, pis = frame.partImpactSpeed, pcn = frame.partContactNormal;
    pc.fill(0);
    pis.fill(0);
    pcn.fill(0);
    partContactCount.fill(0);
    footCount.fill(0);
    footNormalSum.fill(0);
    footEvidence.fill(0);
    footImpulse.fill(0);
    footPtsN.fill(0);
    grfImp.fill(0);
    grfCop.fill(0);
    partImp.fill(0);
    footPtsY.fill(0);
    footPtsYN.fill(0);
    footCtBody.fill(-1);
    footCtVel.fill(0);
    footCtVelN.fill(0);
    let n = cts.count;
    // Optional world data (other body, its point velocity): used only when long enough.
    const other = cts.other;
    const otherVel = cts.otherVelocity;
    const nOther = other ? other.length : 0;
    const nOtherVel = otherVel ? (otherVel.length / 3) | 0 : 0;
    // Approach speed: start-of-step closing speed when the world provides it (slot 7 reads a drive
    // pressing a resting foot into the ground as an approach of 2+ m/s).
    const closing = cts.closingSpeed;
    const nClosing = closing ? closing.length : 0;
    if (n > cts.part.length) n = cts.part.length;
    if (n > cts.self.length) n = cts.self.length;
    const maxByData = (cts.data.length / CONTACT_STRIDE) | 0;
    if (n > maxByData) n = maxByData;
    const data = cts.data;
    for (let i = 0; i < n; i++) {
      const p = cts.part[i]!;
      if (p < 0 || p >= P) continue;
      if (cts.self[i] === 1) continue; // self-contacts never count as touching the world
      const d = i * CONTACT_STRIDE;
      const nx = data[d + 3]!, ny = data[d + 4]!, nz = data[d + 5]!;
      const approach = i < nClosing ? closing![i]! : data[d + 7]!;
      pc[p] = 1;
      partContactCount[p] = partContactCount[p]! + 1;
      pcn[3 * p] = pcn[3 * p]! + nx;
      pcn[3 * p + 1] = pcn[3 * p + 1]! + ny;
      pcn[3 * p + 2] = pcn[3 * p + 2]! + nz;
      if (approach > pis[p]!) pis[p] = approach;
      const s = footSide[p]!;
      const impN = data[d + 8]!;
      if (impN > 0 && impN < Infinity) {
        partImp[p] = partImp[p]! + impN;
        grfImp[2] = grfImp[2]! + impN;
        grfCop[6] = grfCop[6]! + impN * data[d]!;
        grfCop[7] = grfCop[7]! + impN * data[d + 1]!;
        grfCop[8] = grfCop[8]! + impN * data[d + 2]!;
        if (s >= 0) {
          grfImp[s] = grfImp[s]! + impN;
          grfCop[3 * s] = grfCop[3 * s]! + impN * data[d]!;
          grfCop[3 * s + 1] = grfCop[3 * s + 1]! + impN * data[d + 1]!;
          grfCop[3 * s + 2] = grfCop[3 * s + 2]! + impN * data[d + 2]!;
        }
      }
      if (s >= 0) {
        footCount[s] = footCount[s]! + 1;
        footNormalSum[3 * s] = footNormalSum[3 * s]! + nx;
        footNormalSum[3 * s + 1] = footNormalSum[3 * s + 1]! + ny;
        footNormalSum[3 * s + 2] = footNormalSum[3 * s + 2]! + nz;
        const facing = footUp[3 * s]! * nx + footUp[3 * s + 1]! * ny + footUp[3 * s + 2]! * nz;
        if (ny >= C.SUPPORT_MIN_NORMAL_Y && facing >= cosFootContactTilt) {
          footEvidence[s] = 1;
          const imp = data[d + 8]!;
          if (imp > 0) footImpulse[s] = footImpulse[s]! + imp;
          footPtsY[s] = footPtsY[s]! + data[d + 1]!;
          footPtsYN[s] = footPtsYN[s]! + 1;
          const k = footPtsN[s]!;
          if (k < MAX_FOOT_RAW_POINTS) {
            const q = 2 * (s * MAX_FOOT_RAW_POINTS + k);
            footPts[q] = data[d]!;
            footPts[q + 1] = data[d + 2]!;
            footPtsN[s] = k + 1;
          }
          if (i < nOther && footCtBody[s]! < 0) {
            const ob = other![i]!;
            if (ob >= 0) footCtBody[s] = ob;
          }
          if (i < nOtherVel) {
            const vx = otherVel![3 * i]!, vy = otherVel![3 * i + 1]!, vz = otherVel![3 * i + 2]!;
            if (vx * 0 === 0 && vy * 0 === 0 && vz * 0 === 0) {
              footCtVel[3 * s] = footCtVel[3 * s]! + vx;
              footCtVel[3 * s + 1] = footCtVel[3 * s + 1]! + vy;
              footCtVel[3 * s + 2] = footCtVel[3 * s + 2]! + vz;
              footCtVelN[s] = footCtVelN[s]! + 1;
            }
          }
        }
      }
    }
    let any = false, nonFoot = false, impact = 0;
    for (let p = 0; p < P; p++) {
      const c = partContactCount[p]!;
      if (c === 0) continue;
      any = true;
      if (footSide[p]! < 0) nonFoot = true;
      if (pis[p]! > impact) impact = pis[p]!;
      const x = pcn[3 * p]!, y = pcn[3 * p + 1]!, z = pcn[3 * p + 2]!;
      const l = Math.sqrt(x * x + y * y + z * z);
      const inv = l > 1e-6 ? 1 / l : 1 / c;
      pcn[3 * p] = x * inv;
      pcn[3 * p + 1] = y * inv;
      pcn[3 * p + 2] = z * inv;
    }
    anyContact = any;
    frame.nonFootContact = nonFoot;
    frame.impactSpeed = impact;
  }

  function stageFeet(input: SensorInput): void {
    const dt = sc[S_DT]!;
    sc[S_FOOT_GROUND_SUM] = 0;
    footGroundN = 0;
    for (let s = 0; s < 2; s++) {
      const foot = s === 0 ? frame.footL : frame.footR;
      const pos = foot.position;
      const ux = footUp[3 * s]!, uy = footUp[3 * s + 1]!, uz = footUp[3 * s + 2]!;
      probeQuery[0] = pos[0]!;
      probeQuery[1] = pos[2]!;
      probeQuery[2] = pos[1]! + C.PROBE_START_ABOVE;
      const ok = probe(input);
      footProbeOk[s] = ok ? 1 : 0;
      footProbeBody[s] = -1;
      footProbeVelOk[s] = 0;
      let pnx = 0, pny = 1, pnz = 0;
      if (ok) {
        foot.groundHeight = probeOut.height;
        foot.clearance = pos[1]! - probeOut.height;
        pnx = probeOut.normal[0];
        pny = probeOut.normal[1];
        pnz = probeOut.normal[2];
        footProbeBody[s] = probeOut.body!;
        footProbeVelOk[s] = probeVelocityInto(footProbeVel, 3 * s) ? 1 : 0;
        footProbePoint[3 * s] = pos[0]!;
        footProbePoint[3 * s + 1] = probeOut.height;
        footProbePoint[3 * s + 2] = pos[2]!;
        sc[S_FOOT_GROUND_SUM] = sc[S_FOOT_GROUND_SUM]! + probeOut.height;
        footGroundN++;
      } else {
        foot.groundHeight = Number.NaN;
        foot.clearance = Infinity; // nothing below within range
      }
      footProbeNormal[3 * s] = pnx;
      footProbeNormal[3 * s + 1] = pny;
      footProbeNormal[3 * s + 2] = pnz;
      foot.contactCount = footCount[s]!;
      foot.touching = footCount[s]! > 0;

      // Corner heights above the ground plane under the sole centre (along its normal).
      const cw = foot.corners, cc = foot.cornerClearance;
      for (let k = 0; k < 4; k++) {
        cc[k] = ok
          ? (cw[3 * k]! - pos[0]!) * pnx + (cw[3 * k + 1]! - probeOut.height) * pny + (cw[3 * k + 2]! - pos[2]!) * pnz
          : Number.NaN;
      }

      // Support evidence: a supporting contact, or a flat sole resting just above the probed ground.
      let evidence = footEvidence[s] === 1;
      if (!evidence && ok && foot.clearance <= C.FOOT_PROXIMITY_CLEARANCE && pny >= C.SUPPORT_MIN_NORMAL_Y) {
        if (ux * pnx + uy * pny + uz * pnz >= cosProxTilt) evidence = true;
      }
      let support: boolean;
      if (evidence) {
        support = true;
        footHold[s] = 0;
      } else if (footSupportPrev[s] === 1 && foot.clearance <= C.FOOT_RELEASE_CLEARANCE) {
        footHold[s] = footHold[s]! + dt;
        support = footHold[s]! <= C.FOOT_SUPPORT_HOLD_TIME;
      } else {
        support = false;
      }
      // Stance / swing duration.
      if (!hasHistory || support !== foot.contact) foot.phaseTime = 0;
      else foot.phaseTime = foot.phaseTime + dt;
      footSupportPrev[s] = support ? 1 : 0;
      foot.contact = support;

      // Ground normal: mean contact normal; probe normal while supported without contact points; else up.
      const gn = foot.groundNormal;
      const c = footCount[s]!;
      const sx = footNormalSum[3 * s]!, sy = footNormalSum[3 * s + 1]!, sz = footNormalSum[3 * s + 2]!;
      const sl = Math.sqrt(sx * sx + sy * sy + sz * sz);
      const hasNormal = c > 0 && sl > 1e-6;
      if (hasNormal) {
        gn[0] = sx / sl;
        gn[1] = sy / sl;
        gn[2] = sz / sl;
      } else if (support && ok) {
        gn[0] = pnx;
        gn[1] = pny;
        gn[2] = pnz;
      } else {
        gn[0] = 0;
        gn[1] = 1;
        gn[2] = 0;
      }
      // Tilt of the sole against the contact normal, else the probed ground, else world up.
      let cosT = ux * gn[0]! + uy * gn[1]! + uz * gn[2]!;
      if (!hasNormal && ok) cosT = ux * pnx + uy * pny + uz * pnz;
      foot.tilt = Math.acos(cosT < -1 ? -1 : cosT > 1 ? 1 : cosT);

      // Supporting surface: body and velocity (contacts first, then the probe hit).
      const gv = foot.groundVelocity;
      if (support && footCtBody[s]! >= 0) foot.groundBody = footCtBody[s]!;
      else if (support) foot.groundBody = footProbeBody[s]!;
      else foot.groundBody = -1;
      const nv = footCtVelN[s]!;
      if (support && nv > 0) {
        gv[0] = footCtVel[3 * s]! / nv;
        gv[1] = footCtVel[3 * s + 1]! / nv;
        gv[2] = footCtVel[3 * s + 2]! / nv;
      } else if (support && footProbeVelOk[s] === 1) {
        gv[0] = footProbeVel[3 * s]!;
        gv[1] = footProbeVel[3 * s + 1]!;
        gv[2] = footProbeVel[3 * s + 2]!;
      } else {
        gv[0] = 0;
        gv[1] = 0;
        gv[2] = 0;
      }
      const v = foot.velocity;
      const rvx = v[0]! - gv[0]!, rvz = v[2]! - gv[2]!;
      foot.slipSpeed = support ? Math.sqrt(rvx * rvx + rvz * rvz) : 0;

      // This foot's support points.
      const sp = foot.supportPoints;
      let m = 0;
      if (support) {
        const np = footPtsN[s]!;
        if (np > 0) {
          m = hullOfFootPoints(s, np);
        } else {
          m = proximityCorners(input, s, foot);
        }
      }
      if (m > MAX_FOOT_SUPPORT_POINTS) m = MAX_FOOT_SUPPORT_POINTS;
      for (let i = 0; i < 2 * m; i++) sp[i] = hullOut[i]!;
      for (let i = 2 * m; i < sp.length; i++) sp[i] = 0;
      foot.supportPointCount = m;
    }
    // Load split from the normal impulses of supporting contacts. (A load estimate from the world,
    // e.g. ankle joint reactions, would replace footImpulse here.)
    const fl = frame.footL, fr = frame.footR;
    const il = fl.contact ? footImpulse[0]! : 0, ir = fr.contact ? footImpulse[1]! : 0;
    if (il + ir > C.LOAD_MIN_TOTAL_IMPULSE) {
      fl.load = il / (il + ir);
      fr.load = ir / (il + ir);
    } else if (fl.contact !== fr.contact) {
      fl.load = fl.contact ? 1 : 0;
      fr.load = fr.contact ? 1 : 0;
    } else {
      fl.load = 0.5;
      fr.load = 0.5;
    }
  }

  /** Hull of foot s's supporting contact points into hullOut; returns the vertex count. */
  function hullOfFootPoints(s: number, np: number): number {
    // Copy into corners (scratch) so convexHull2D reads a zero-offset buffer.
    const base = 2 * s * MAX_FOOT_RAW_POINTS;
    for (let i = 0; i < 2 * np; i++) corners[i] = footPts[base + i]!;
    return convexHull2D(corners, np, hullOut, hullWork, C.HULL_COLLINEAR_TOLERANCE);
  }

  /**
   * Supported without contact points (proximity or release hold): the sole corners that have
   * ground within FOOT_PROXIMITY_CLEARANCE below them (own probes, so a corner over a ledge is
   * excluded); all four corners when none qualifies (foot just lifting off). Into hullOut.
   */
  function proximityCorners(input: SensorInput, s: number, foot: CompleteFootSensor): number {
    const cw = foot.corners;
    let n = 0;
    for (let k = 0; k < 4; k++) {
      probeQuery[0] = cw[3 * k]!;
      probeQuery[1] = cw[3 * k + 2]!;
      probeQuery[2] = cw[3 * k + 1]! + C.PROBE_START_ABOVE;
      if (probe(input) && cw[3 * k + 1]! - probeOut.height <= C.FOOT_PROXIMITY_CLEARANCE) {
        corners[2 * n] = cw[3 * k]!;
        corners[2 * n + 1] = cw[3 * k + 2]!;
        n++;
      }
    }
    if (n === 0) {
      for (let k = 0; k < 4; k++) {
        corners[2 * k] = cw[3 * k]!;
        corners[2 * k + 1] = cw[3 * k + 2]!;
      }
      n = 4;
    }
    return convexHull2D(corners, n, hullOut, hullWork, C.HULL_COLLINEAR_TOLERANCE);
  }

  function stageGround(input: SensorInput): void {
    const com = frame.com;
    probeQuery[0] = com[0]!;
    probeQuery[1] = com[2]!;
    probeQuery[2] = com[1]! + C.PROBE_START_ABOVE;
    comProbeVelOk = false;
    if (probe(input)) {
      comProbeVelOk = probeVelocityInto(comProbeVel, 0);
      frame.groundHeight = probeOut.height;
      frame.groundNormal[0] = probeOut.normal[0];
      frame.groundNormal[1] = probeOut.normal[1];
      frame.groundNormal[2] = probeOut.normal[2];
      sc[S_GROUND_REF] = probeOut.height;
      sc[S_LAST_GROUND] = probeOut.height;
      lastGroundValid = true;
    } else {
      // Probe failure: groundHeight is NaN (contract). comHeight etc. use, in order:
      // the mean probed ground under the feet this step, the last valid ground below
      // the COM, or the world plane y = 0.
      frame.groundHeight = Number.NaN;
      frame.groundNormal[0] = 0;
      frame.groundNormal[1] = 1;
      frame.groundNormal[2] = 0;
      sc[S_GROUND_REF] = footGroundN > 0 ? sc[S_FOOT_GROUND_SUM]! / footGroundN : lastGroundValid ? sc[S_LAST_GROUND]! : 0;
    }
    frame.comHeight = com[1]! - sc[S_GROUND_REF]!;
  }

  function stageSupport(): void {
    let nc = 0;
    let supGroundSum = 0, supGroundN = 0, supSoleY = 0, supFeet = 0;
    let gvx = 0, gvy = 0, gvz = 0;
    for (let s = 0; s < 2; s++) {
      const foot = s === 0 ? frame.footL : frame.footR;
      if (!foot.contact) continue;
      supFeet++;
      supSoleY += foot.position[1]!;
      if (footPtsYN[s]! > 0) {
        // Contact points are where the sole actually rests (the probe under the sole centre can
        // miss the support, e.g. a foot half over a ledge).
        supGroundSum += footPtsY[s]! / footPtsYN[s]!;
        supGroundN++;
      } else if (footProbeOk[s] === 1) {
        supGroundSum += foot.groundHeight;
        supGroundN++;
      }
      const gv = foot.groundVelocity;
      gvx += gv[0]!;
      gvy += gv[1]!;
      gvz += gv[2]!;
      const sp = foot.supportPoints;
      const m = foot.supportPointCount;
      for (let i = 0; i < m && nc < MAX_SUPPORT_VERTICES; i++) {
        corners[2 * nc] = sp[2 * i]!;
        corners[2 * nc + 1] = sp[2 * i + 1]!;
        nc++;
      }
    }
    const fgv = frame.groundVelocity;
    if (supFeet > 0) {
      fgv[0] = gvx / supFeet;
      fgv[1] = gvy / supFeet;
      fgv[2] = gvz / supFeet;
    } else if (comProbeVelOk) {
      fgv[0] = comProbeVel[0]!;
      fgv[1] = comProbeVel[1]!;
      fgv[2] = comProbeVel[2]!;
    } else {
      fgv[0] = 0;
      fgv[1] = 0;
      fgv[2] = 0;
    }
    const poly = frame.supportPolygon;
    const ns = nc > 0 ? convexHull2D(corners, nc, poly, hullWork, C.HULL_COLLINEAR_TOLERANCE) : 0;
    for (let i = 2 * ns; i < poly.length; i++) poly[i] = 0;
    frame.supportCount = ns;
    const sc3 = frame.supportCenter;
    if (ns > 0) {
      polygonCentroid2D(poly, ns, tmp, 0);
      sc3[0] = tmp[0]!;
      sc3[2] = tmp[1]!;
      sc3[1] = supGroundN > 0 ? supGroundSum / supGroundN : supSoleY / supFeet;
    } else {
      // No support: report the COM ground projection (the polygon is empty).
      sc3[0] = frame.com[0]!;
      sc3[1] = sc[S_GROUND_REF]!;
      sc3[2] = frame.com[2]!;
    }
  }

  /** Ground reaction force and centres of pressure from the contact impulse slots (see types.ts). */
  function stageGroundReaction(input: SensorInput): void {
    const dt = sc[S_DT]!;
    const inv = dt > 0 ? 1 / dt : 0;
    const pf = frame.partForce;
    for (let p = 0; p < P; p++) pf[p] = partImp[p]! * inv;
    const raw = input.partCopRaw;
    const rawOk = raw !== undefined && raw.length >= 3 * P;
    for (let s = 0; s < 3; s++) {
      const imp = grfImp[s]!;
      const force = imp * inv;
      const cop = s === 0 ? frame.footL.cop : s === 1 ? frame.footR.cop : frame.cop;
      let margin = Number.NaN;
      if (force >= C.GRF_MIN_FORCE) {
        cop[0] = grfCop[3 * s]! / imp;
        cop[1] = grfCop[3 * s + 1]! / imp;
        cop[2] = grfCop[3 * s + 2]! / imp;
        pt2[0] = cop[0]!;
        pt2[1] = cop[2]!;
        if (s < 2) {
          const foot = s === 0 ? frame.footL : frame.footR;
          signedDistanceToConvexPolygonArr(pt2, 0, foot.supportPoints, foot.supportPointCount, sc, S_MARGIN);
        } else {
          signedDistanceToConvexPolygonArr(pt2, 0, frame.supportPolygon, frame.supportCount, sc, S_MARGIN);
        }
        margin = sc[S_MARGIN]!;
      } else {
        cop[0] = Number.NaN;
        cop[1] = Number.NaN;
        cop[2] = Number.NaN;
      }
      if (s < 2) {
        const foot = s === 0 ? frame.footL : frame.footR;
        foot.force = force;
        foot.copMargin = margin;
        // unclamped CoP: the world's raw value when given, else the slot CoP
        const cr = foot.copRaw;
        let rm = Number.NaN;
        if (force >= C.GRF_MIN_FORCE) {
          const f3 = 3 * footIdx[s]!;
          if (rawOk && raw![f3]! * 0 === 0 && raw![f3 + 1]! * 0 === 0 && raw![f3 + 2]! * 0 === 0) {
            cr[0] = raw![f3]!;
            cr[1] = raw![f3 + 1]!;
            cr[2] = raw![f3 + 2]!;
            pt2[0] = cr[0]!;
            pt2[1] = cr[2]!;
            signedDistanceToConvexPolygonArr(pt2, 0, foot.supportPoints, foot.supportPointCount, sc, S_MARGIN);
            rm = sc[S_MARGIN]!;
          } else {
            cr[0] = cop[0]!;
            cr[1] = cop[1]!;
            cr[2] = cop[2]!;
            rm = margin;
          }
        } else {
          cr[0] = Number.NaN;
          cr[1] = Number.NaN;
          cr[2] = Number.NaN;
        }
        foot.copRawMargin = rm;
      } else {
        frame.groundForce = force;
        frame.copMargin = margin;
        frame.weightFraction = (force * invTotalMass) / g;
      }
    }
  }

  function stageBalance(): void {
    const com = frame.com, v = frame.comVel, gv = frame.groundVelocity;
    const poly = frame.supportPolygon, ns = frame.supportCount;
    // Pendulum height: above the support's ground level while supported (does not jump with the
    // step under the COM on stairs), else above the ground below the COM.
    const ph = ns > 0 ? com[1]! - frame.supportCenter[1]! : frame.comHeight;
    frame.pendulumHeight = ph;
    const omega0 = Math.sqrt(g / Math.max(ph, C.MIN_COM_HEIGHT));
    frame.omega0 = omega0;
    // Capture point projected along gravity, from the COM velocity relative to the support surface.
    const cp = frame.capturePoint;
    cp[0] = com[0]! + (v[0]! - gv[0]!) / omega0;
    cp[1] = ns > 0 ? frame.supportCenter[1]! : sc[S_GROUND_REF]!;
    cp[2] = com[2]! + (v[2]! - gv[2]!) / omega0;
    pt2[0] = cp[0]!;
    pt2[1] = cp[2]!;
    signedDistanceToConvexPolygonArr(pt2, 0, poly, ns, sc, S_MARGIN);
    frame.stabilityMargin = sc[S_MARGIN]!;
    pt2[0] = com[0]!;
    pt2[1] = com[2]!;
    signedDistanceToConvexPolygonArr(pt2, 0, poly, ns, sc, S_MARGIN);
    frame.comMargin = sc[S_MARGIN]!;

    const fd = frame.fallDirection, c = frame.supportCenter;
    let ox: number, oz: number, minLen: number;
    if (ns > 0 && frame.stabilityMargin < -C.FALL_DIR_MIN_OFFSET) {
      // Capture point outside the polygon: the body diverges away from the polygon point
      // nearest to it (where the centre of pressure ends up), not from the centroid.
      pt2[0] = cp[0]!;
      pt2[1] = cp[2]!;
      closestPointOnPolygonBoundaryArr(pt2, 0, poly, ns, tmp, 0);
      ox = cp[0]! - tmp[0]!;
      oz = cp[2]! - tmp[1]!;
      minLen = C.FALL_DIR_MIN_OFFSET;
    } else if (ns > 0) {
      ox = cp[0]! - c[0]!;
      oz = cp[2]! - c[2]!;
      minLen = C.FALL_DIR_MIN_OFFSET;
    } else {
      ox = v[0]!;
      oz = v[2]!;
      minLen = C.FALL_DIR_MIN_SPEED;
    }
    const ol = Math.sqrt(ox * ox + oz * oz);
    if (ol > minLen) {
      fd[0] = ox / ol;
      fd[1] = 0;
      fd[2] = oz / ol;
    } else if (!hasHistory) {
      fd[0] = frame.facing[0]!;
      fd[1] = 0;
      fd[2] = frame.facing[2]!;
    } // else keep the last direction
  }

  function stageAirborne(): void {
    const airborne = !anyContact && !frame.footL.contact && !frame.footR.contact;
    frame.airborne = airborne;
    frame.airTime = airborne && hasHistory ? frame.airTime + sc[S_DT]! : 0;
  }

  /**
   * Clearance d of each part's lowest point above the ground probed under it; the
   * time solves d + vy·t − a·t²/2 = 0. Airborne: a = g (ballistic). Touching
   * something (a toppling or folding body): a = the part's measured downward
   * acceleration, smoothed and clamped to [TTI_SUPPORTED_ACC_MIN·g, g], since a
   * supported part does not fall freely. "Approaching": airborne (gravity
   * always brings it down), or touching something and moving down faster than
   * TTI_MIN_APPROACH_SPEED. Not approaching, or beyond TTI_HORIZON -> Infinity.
   */
  function stagePrediction(input: SensorInput): void {
    const tti = frame.timeToImpact;
    // Airborne counts as falling only in (measured) free fall, or before any acceleration is known.
    const falling = frame.airborne && (!accInit || frame.comAcc[1]! < -C.TTI_FREEFALL_MIN_DOWN_ACC * g);
    for (let k = 0; k < NPRED; k++) {
      const p = predIdx[k]!;
      const o = p * STATE_STRIDE;
      const vy = st[o + 8]!;
      if (!hasHistory || !(sc[S_DT]! > 0)) predAccDown[k] = g;
      else predAccDown[k] = predAccDown[k]! + ttiAccAlpha * ((predPrevVy[k]! - vy) / sc[S_DT]! - predAccDown[k]!);
      predPrevVy[k] = vy;
      const m = predAccDown[k]!;
      // NaN-safe: falls back to the floor
      predAcc[k] = frame.airborne ? g : m > g ? g : m > ttiAccFloor ? m : ttiAccFloor;
      const a = predAcc[k]!;
      probeQuery[0] = st[o]!;
      probeQuery[1] = st[o + 2]!;
      probeQuery[2] = st[o + 1]! + C.PROBE_START_ABOVE;
      predGround[k] = probe(input) ? probeOut.height : sc[S_GROUND_REF]!;
      computeLowest(p);
      const d = st[o + 1]! - low[p]! - predGround[k]!;
      let t = Infinity;
      if (falling || vy < -C.TTI_MIN_APPROACH_SPEED) {
        t = d <= 0 ? 0 : (vy + Math.sqrt(vy * vy + 2 * a * d)) / a;
        if (!(t <= C.TTI_HORIZON)) t = Infinity;
      }
      // spine4 variant: k = 3 is the bottom half of today's chest body, whose time to impact counts for the chest too
      if (k < 3) tti[k] = t;
      else if (t < tti[1]!) tti[1] = t;
    }
    // today's chest point (the chest body's own centre on today's rig; the centre of its two halves on the spine4 variant)
    chestPointInto(rig, st, chestPt, 0);
    const ip = frame.impactPoint;
    const t = tti[1]!;
    if (t < Infinity) {
      ip[0] = chestPt[0]! + chestPt[3]! * t;
      ip[1] = chestPt[1]! + chestPt[4]! * t - 0.5 * predAcc[1]! * t * t;
      ip[2] = chestPt[2]! + chestPt[5]! * t;
    } else {
      // No impact predicted: the chest's projection on the ground below it.
      ip[0] = chestPt[0]!;
      ip[1] = predGround[1]!;
      ip[2] = chestPt[2]!;
    }
  }

  function stagePosture(): void {
    const dt = sc[S_DT]!;
    const groundRef = sc[S_GROUND_REF]!;
    const pc = frame.partContact;
    const u = frame.chestUp[1]!;
    const cf = frame.chestForward[1]!;
    const cl = frame.chestLeft[1]!;
    const pl = rig.pelvis;
    const po = pl * STATE_STRIDE;
    const hP = st[po + 1]! - predGround[2]!;
    const hC = frame.comHeight;
    const airborne = frame.airborne;
    const feetDown = frame.footL.contact || frame.footR.contact;
    // Knees: knee joint centre height above the ground probed under that leg's foot.
    let kneesDown = false;
    for (let s = 0; s < 2; s++) {
      const o = kneeIdx[s]! * STATE_STRIDE;
      qRotateArr(st, o + 3, kneeLocal, 3 * s, tmp, 0, false);
      const gy = footProbeOk[s] === 1 ? (s === 0 ? frame.footL.groundHeight : frame.footR.groundHeight) : groundRef;
      if (st[o + 1]! + tmp[1]! - gy < C.KNEE_DOWN_MAX_HEIGHT) kneesDown = true;
    }
    // Knee flexion: rotation angle of the shin relative to the thigh, both rest-relative.
    let minKnee = Infinity;
    for (let s = 0; s < 2; s++) {
      const th = thighIdx[s]!, sh = kneeIdx[s]!;
      if (th < 0) {
        minKnee = 0;
        continue;
      }
      qMulConjArr(st, sh * STATE_STRIDE + 3, restQ, 4 * sh, kq, 0);
      qMulConjArr(st, th * STATE_STRIDE + 3, restQ, 4 * th, kq, 4);
      qMulConjArr(kq, 0, kq, 4, kq, 8);
      const cw = Math.abs(kq[11]!);
      const ang = 2 * Math.acos(cw > 1 ? 1 : cw);
      if (ang < minKnee) minKnee = ang;
    }
    let handsDown = false;
    for (let s = 0; s < 2; s++) {
      const h = handIdx[s]!;
      if (pc[h] === 1) {
        handsDown = true;
        break;
      }
      computeLowest(h);
      if (st[h * STATE_STRIDE + 1]! - low[h]! - groundRef < C.PART_NEAR_GROUND) {
        handsDown = true;
        break;
      }
    }
    computeLowest(pl);
    const pelvisDown = pc[pl] === 1 || st[po + 1]! - low[pl]! - predGround[2]! < C.PART_NEAR_GROUND;

    // Uprightness against the incline the body spans, while the head and a foot touch the world.
    let uL = u;
    const hd = rig.head, fl = rig.footL, fr = rig.footR;
    if (hd >= 0 && pc[hd] === 1 && (pc[fl] === 1 || pc[fr] === 1)) {
      const nF = (pc[fl] === 1 ? 1 : 0) + (pc[fr] === 1 ? 1 : 0);
      const ho = hd * STATE_STRIDE;
      let fx = 0, fy = 0, fz = 0;
      for (let s = 0; s < 2; s++) {
        const p = s === 0 ? fl : fr;
        if (pc[p] !== 1) continue;
        const o = p * STATE_STRIDE;
        fx += st[o]! / nF;
        fy += st[o + 1]! / nF;
        fz += st[o + 2]! / nF;
      }
      const incline = Math.atan2(st[ho + 1]! - fy, hypot2(st[ho]! - fx, st[ho + 2]! - fz)); // feet -> head elevation
      if (Math.abs(incline) <= LYING_MAX_INCLINE) uL = Math.sin(Math.asin(u > 1 ? 1 : u < -1 ? -1 : u) - incline);
    }
    let cand: Posture = 'other';
    if (!airborne && Math.abs(uL) < C.LYING_MAX_UPRIGHTNESS && hP < C.LYING_MAX_PELVIS_HEIGHT * stature && hC < C.LYING_MAX_COM_HEIGHT * stature) {
      const cur = frame.posture;
      let best = -Infinity;
      for (let i = 0; i < 4; i++) {
        const cls = LYING_CLASSES[i]!;
        let score = i === 0 ? -cf : i === 1 ? cf : i === 2 ? -cl : cl;
        if (hasHistory && cls === cur) score += C.LYING_SWITCH_MARGIN;
        if (score > best) {
          best = score;
          cand = cls;
        }
      }
    } else if (!airborne && cf < C.ALLFOURS_MAX_CHEST_FORWARD_Y && handsDown && (kneesDown || feetDown)) {
      cand = 'allFours';
    } else if (!airborne && u > C.TORSO_UPRIGHTISH_MIN) {
      if (pelvisDown && hP < C.SEATED_MAX_PELVIS_HEIGHT * stature) cand = 'seated';
      else if (kneesDown) cand = 'kneeling';
      else if (feetDown) cand = hP >= C.CROUCH_MAX_PELVIS_HEIGHT * stature && minKnee < C.CROUCH_MIN_KNEE_FLEXION ? 'upright' : 'crouched';
    }

    if (!hasHistory) {
      frame.posture = cand;
      frame.postureTime = 0;
      pendingPosture = cand;
      sc[S_PENDING_TIME] = 0;
    } else if (cand === frame.posture) {
      frame.postureTime = frame.postureTime + dt;
      pendingPosture = cand;
      sc[S_PENDING_TIME] = 0;
    } else {
      if (cand === pendingPosture) sc[S_PENDING_TIME] = sc[S_PENDING_TIME]! + dt;
      else {
        pendingPosture = cand;
        sc[S_PENDING_TIME] = dt;
      }
      if (sc[S_PENDING_TIME]! >= C.POSTURE_DWELL_TIME - 1e-9) {
        frame.posture = cand;
        frame.postureTime = sc[S_PENDING_TIME]!;
        sc[S_PENDING_TIME] = 0;
      } else {
        frame.postureTime = frame.postureTime + dt;
      }
    }
  }

  function update(input: SensorInput): void {
    const S = input.states;
    if (S.length < st.length) throw new Error(`sensors: states has ${S.length} floats, expected ${st.length}`);
    if (S.length === st.length) st.set(S);
    else for (let i = 0; i < st.length; i++) st[i] = S[i]!; // longer buffer: copy our parts only, no subarray view
    const dt = input.dt;
    sc[S_DT] = dt > 0 && dt < Infinity ? dt : 0;
    frame.time = input.time;
    frame.dt = dt;

    stageBody();
    stageMomentum();
    stageAcceleration();
    stageOrientation();
    stageFootGeometry();
    stageContacts(input.contacts);
    stageFeet(input);
    stageGround(input);
    stageSupport();
    stageBalance();
    stageGroundReaction(input);
    stageAirborne();
    stagePrediction(input);
    stagePosture();
    frame.restTime = atRest && hasHistory ? frame.restTime + sc[S_DT]! : 0;
    hasHistory = true;
  }

  reset();
  return { frame, update, reset };
};

// Compile-time check: the factory satisfies the contract type.
const _contractCheck: CreateSensorSystem = createSensorSystem;
void _contractCheck;
