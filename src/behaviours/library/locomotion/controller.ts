/**
 * The `locomotion` layer: walking (and later running) for the physically simulated humanoid.
 *
 * MODEL
 *  - Linear inverted pendulum with a divergent component of motion (capture point) ξ = c + ċ/ω, ω = √(g/h).
 *    During a step of remaining time τ with the centre of pressure p on the stance sole, ξ(τ) = p + (ξ − p)·e^{ωτ}.
 *  - Foot placement (Englsberger et al. 2015, DCM walking; the periodic-orbit offsets as in Khadiv et al. 2016): the
 *    swing foot lands at ξ_td − b·d̂ + s·b_y·l̂ with b = L / (e^{ωT} − 1) (fore-aft offset that carries the body over
 *    the new foot at the commanded speed, L = v·T) and b_y = W / (1 + e^{ωT}) (the lateral offset of a periodic gait of
 *    step width W); d̂ the commanded travel direction, l̂ the heading's left, s = +1 for the left foot. Replanned every
 *    frame during the first 80 % of the swing, so a push or a speed change flows into the next foothold.
 *  - Timing from the gait model (gait.ts): swing time, double support, step width, swing height, pelvis height, lean
 *    as continuous functions of the (acceleration-limited) commanded speed.
 *  - Stance: the stance leg's pose targets come from leg IK with the pelvis at the measured horizontal position, the
 *    gait's pelvis height and the commanded orientation (heading yaw, forward lean): the PD drives hold height and
 *    trunk attitude without resisting the forward vault over the foot. Feed-forward internal torques (the same
 *    momentum-conserving pairs and Jacobian transpose as bodyBalanceB, from balance2/dynamics.ts): the stance foot
 *    pushes with the support force F = (m g + height servo)·(1, (c − p)/h) at its sole centre (an inverted-pendulum
 *    force whose line passes through the COM), split between both feet in double support by a ramp from trailing to
 *    leading foot; gravity compensation of the swing leg, trunk, neck and head; inertial feed-forward of the swing foot.
 *  - Swing: lift, minimum-jerk travel to the (moving) foothold, sine clearance arc, flat landing at the heading's yaw;
 *    touchdown on contact after 60 % of the swing (or extended up to 125 % reaching down).
 *  - Upper body: from a LocomotionReference (reference.ts; the built-in procedural one by default).
 *
 * EVENTS: 'footstep' {foot 'l'|'r', x, y, z, strength 0..1} at each touchdown; 'liftoff' {foot};
 * 'gaitChanged' {gait 'walk'|'run'}; 'standing' {} once the body has come to rest in double support with no
 * command (the director then hands over to bodyBalanceB); 'recover' {distance} when the capture point runs beyond
 * what the gait can catch (hand-over to balance); 'balanceLost' {reason} on give-up.
 */
import { GRAVITY, STATE_STRIDE } from '../../../core/types.js';
import type { RigInfo } from '../../../rig/types.js';
import type { Behaviour, BehaviourContext, BehaviourStatus } from '../../types.js';
import { TONE_MAX } from '../../types.js';
import type { InferParams } from '../../params.js';
import { createLegIk, footRotation, type LegIk } from '../../ik/leg.js';
import { createBodyKinematics, createJointTorques } from '../balance2/dynamics.js';
import { createGaitParams, gaitAt, GAIT_RUN, GAIT_WALK, selectGait } from './gait.js';
import type { LOCOMOTION_PARAMS } from './params.js';
import { createProceduralReference, createReferenceOutput, type LocomotionReference, type ReferenceInput } from './reference.js';

export type LocomotionParams = Readonly<InferParams<typeof LOCOMOTION_PARAMS>>;

const S = STATE_STRIDE;
const G = GRAVITY;

export const PHASE_DOUBLE = 0;
export const PHASE_SWING = 1;
export const PHASE_FLIGHT = 2;
export const PHASE_LOST = 3;

/** Command slots (Float64Array): desired world velocity x, z (m/s), facing (rad; NaN = face the travel direction), gait override (-1 auto, 0 walk, 1 run). */
export const CMD_VX = 0, CMD_VZ = 1, CMD_FACING = 2, CMD_GAIT = 3;

export interface LocomotionDebug {
  phase: number;
  /** Swing foot (0 left, 1 right), -1 in double support at rest. */
  swingSide: number;
  /** Swing progress 0..1 (> 1 while reaching down late). */
  swingS: number;
  gait: number;
  /** Stride phase 0..1 (0 = left touchdown). */
  stridePhase: number;
  /** Acceleration-limited commanded velocity (x, z) and heading (rad). */
  readonly vCmd: Float64Array;
  heading: number;
  turnRate: number;
  readonly xi: Float64Array;
  readonly target: Float64Array;
  /** Distance the capture point runs past the reachable foothold (m; 0 when catchable). */
  shortfall: number;
  standing: boolean;
  steps: number;
  /** Planned swing / double-support time of the current step (s). */
  swingTime: number;
  dsTime: number;
  ffClamp: number;
  /** Capture point predicted at touchdown when the step was first planned (x, z), and the ω / pendulum height used. */
  readonly predXi: Float64Array;
  /** Stance capture-point reference (x, z; single support) and the commanded centre of pressure. */
  readonly xiRef: Float64Array;
  readonly copCmd: Float64Array;
  /** Swing sole reference position and velocity (world; swing only). */
  readonly swingRef: Float64Array;
  readonly swingRefVel: Float64Array;
  omega: number;
  h: number;
  /** Assist applied this step: force on the pelvis (world N), torque (world N·m), |force| / m·g, and the fade gate 0..1. */
  readonly assistF: Float64Array;
  readonly assistT: Float64Array;
  assistFrac: number;
  /** Pelvis-height correction removed by ffPendulumCap this step (N, signed). */
  ffResidual: number;
  /** Hip pose targets written this step (D_j quaternion xyzw, left then right). */
  hipPose: Float64Array;
  /** Hip feed-forward by source (world N·m, per leg 3 terms × xyz: stance support force, trunk attitude, gravity / swing). */
  hipFF: Float64Array;
  assistGate: number;
  /** Feed-forward request / limit per joint before the clamp (1 = at the limit; the emit clamps above 1). */
  readonly ffRatio: Float64Array;
}

export interface LocomotionController extends Behaviour {
  readonly debug: LocomotionDebug;
  /** Written by the host / director every frame: see CMD_*. */
  readonly command: Float64Array;
  /** Replace the reference-pose source (default: procedural). */
  setReference(ref: LocomotionReference | null): void;
}

const FOOT_NAMES = ['l', 'r'] as const;
/** Centre-of-pressure shift per m/s of speed error (m·s/m). */
const COP_KV = 0.15;
/** Capture-point feedback gain of the lateral centre of pressure in double support (p = ξ + k·(ξ − ξ_d)). */
const DS_KXI = 2;
/** Damping ratio of the loaded stance hip. */
const STANCE_ZETA_HIP = 1.1;
/** Trunk attitude gains on the stance hip (N·m/rad, N·m·s/rad). */
const TORSO_KP = 900, TORSO_KD = 90;
/** Leg shortening per unit of load share below one half in double support (m). */
const SPLIT_LEN = 0.08;
/** Extra lateral offset of the foothold beyond the periodic-gait one (m). */
const LAT_MARGIN = 0;
/** Extra distance the capture point is kept inside the foot that stays, at lift-off (m): the load reaches a new
 *  foot late and the ankle cannot move the centre of pressure to the sole's outer edge, so a capture point that
 *  overshoots the periodic offset cannot be brought back. */
const DS_LAT_MARGIN = 0.02;
/** Stance capture-point tracking: CoP gain k (1/s) in p = p0 + (1 + k/ω)(ξ − ξ_ref), and the fraction of the
 *  sole half-extents the commanded CoP may use. */
const COP_K = 3;
const SOLE_USE = 0.8;
/** Step timing: a predicted miss beyond TIME_MISS0 (m) shortens the remaining swing by up to TIME_RATE s per s. */
const TIME_MISS0 = 0.04;
const TIME_RATE = 0.6;
/** Fraction of the swing time cut while the stance leg is fully favoured (favourLeft / favourRight 1). */
const FAVOUR_SWING = 0.3;
/** Fraction of the stance leg tone dropped while it is fully favoured. */
const FAVOUR_TONE = 0;
const MIN_SWING = 0.28;
/** Foothold replanning ends at this swing progress; the foothold moves at most RETARGET_RATE (m/s). */
const REPLAN_END = 0.85;
const RETARGET_RATE = 4;
/** Swing foot horizontal velocity feedback (s): command offset = SWING_KD · (v_ref − v_foot). */
const SWING_KD = 0.06;
/** Landing yield: duration (s) and initial knee tone fraction of the landing leg. */
const LAND_T = 0.07;
const LAND_KNEE = 0.6;
/** A swing foot touching the ground within this distance of its foothold (m) has landed. */
const TD_NEAR = 0.12;

export function createLocomotionController(params: LocomotionParams, rig: RigInfo): LocomotionController {
  const J = rig.jointCount;
  const M = rig.totalMass;
  const pelvis = rig.pelvis;
  const ik: readonly LegIk[] = [createLegIk(rig, 'l'), createLegIk(rig, 'r')];
  const lumbar = rig.jointIndex('lumbar'), thoracic = rig.jointIndex('thoracic');
  const neck = rig.jointIndex('neck'), head = rig.jointIndex('head');
  const legJ = Int32Array.of(ik[0]!.hipJoint, ik[0]!.kneeJoint, ik[0]!.ankleJoint, ik[1]!.hipJoint, ik[1]!.kneeJoint, ik[1]!.ankleJoint);
  const stanceChain = [Int32Array.of(ik[0]!.ankleJoint, ik[0]!.kneeJoint, ik[0]!.hipJoint), Int32Array.of(ik[1]!.ankleJoint, ik[1]!.kneeJoint, ik[1]!.hipJoint)];
  const swingChain = [Int32Array.of(ik[0]!.hipJoint, ik[0]!.kneeJoint), Int32Array.of(ik[1]!.hipJoint, ik[1]!.kneeJoint)];
  const upper = rig.jointsIn(['spine', 'neck', 'head', 'arm_l', 'arm_r']);
  const armJ = rig.jointsIn(['arm_l', 'arm_r']);
  const kin = createBodyKinematics(rig);
  const tq = createJointTorques(rig);
  const tqLimit = new Float64Array(J);
  const gp = createGaitParams();
  const refOut = createReferenceOutput(rig);
  const proc = createProceduralReference(rig, { armSwing: () => params.armSwing });
  let reference: LocomotionReference = proc;
  const refIn: ReferenceInput = { phase: 0, speed: 0, commandSpeed: 0, gait: 0, heading: 0, turnRate: 0, lean: 0, bank: 0, stance: -1, footSplit: 0, time: 0, dt: 1 / 60 };

  // ---- geometry ------------------------------------------------------------------------------------------
  const fshape = rig.def.parts[rig.footL]!.shape;
  const footHZ = fshape.kind === 'box' ? fshape.halfExtents[2] : 0.13;
  const footHX = fshape.kind === 'box' ? fshape.halfExtents[0] : 0.045;
  const restSoleY = rig.partRestPosition[3 * rig.footL + 1]! - (fshape.kind === 'box' ? fshape.halfExtents[1] : 0);
  const standPelvisH = rig.partRestPosition[3 * pelvis + 1]! - restSoleY;
  const legLen = ik[0]!.thighLength + ik[0]!.shinLength;
  const hipI = rig.jointChainInertia[ik[0]!.hipJoint]!, hipK = rig.jointStiffness[ik[0]!.hipJoint]!;

  // ---- state ---------------------------------------------------------------------------------------------
  const v = {
    started: false, phase: PHASE_DOUBLE, sw: 0, t: 0.5, swingDur: 0.4, dsDur: 0.15, swingH: 0.08, gait: GAIT_WALK,
    heading: 0.5, headingRate: 0.5, omega: 3.2, h: 0.9, groundY: 0.5, standT: 0.5, steps: 0, lostSent: false, recoverSent: false,
    stridePhase: 0.5, startYaw: 0.5, targetYaw: 0.5, firstStep: true, standingSent: false, pelvisVy: 0.5, speed: 0.5,
    lean: 0.05, shortfall: 0.5, gaitSent: -1, lastTd: 0.5, liftLoadT: 0.5,
  };
  v.t = 0; v.heading = 0; v.headingRate = 0; v.standT = 0; v.stridePhase = 0; v.startYaw = 0; v.targetYaw = 0; v.shortfall = 0; v.lastTd = 0; v.liftLoadT = 0;
  const command = Float64Array.of(0, 0, Number.NaN, -1);
  const vCmd = new Float64Array(2);
  const P = new Float64Array(3), Q = new Float64Array(4), Qdes = Float64Array.of(0, 0, 0, 1);
  const pelVel = new Float64Array(3);
  const com = new Float64Array(3), vel = new Float64Array(3);
  const xi = new Float64Array(2);
  const footPos = new Float64Array(6), footNrm = new Float64Array(6), footYaw = new Float64Array(2), groundH = new Float64Array(2);
  const contact = new Uint8Array(2), load = new Float64Array(2);
  const planted = new Float64Array(6), plantedYaw = new Float64Array(2), plantedN = Float64Array.of(0, 1, 0, 0, 1, 0);
  const swingStart = new Float64Array(3), target = new Float64Array(3), targetN = Float64Array.of(0, 1, 0);
  const swingRef = new Float64Array(3), swingCmd = new Float64Array(3), swingAcc = new Float64Array(3), sA = new Float64Array(3), sB = new Float64Array(3);
  const pelvisCmd = new Float64Array(3), pSw = new Float64Array(3);
  const wsplit = new Float64Array(2);
  /** The split before the contact gate (the trunk torque may keep it while a stance foot rolls off its contact). */
  const wsplitPhase = new Float64Array(2);
  /** Hip pose targets written last step (xyzw per leg), for swingHipRate. */
  const hipPrev = new Float64Array(8); let hipPrevOk = false;
  const nrm = new Float64Array(3), fwd = new Float64Array(3), mat = new Float64Array(9), footQ = new Float64Array(4), kneeDir = new Float64Array(3);
  const rayO: [number, number, number] = [0, 0, 0];
  const rayD: [number, number, number] = [0, -1, 0];
  const hit = { body: -1, userData: -1, distance: 0, point: [0, 0, 0] as [number, number, number], normal: [0, 1, 0] as [number, number, number] };
  const stepEv = { foot: 'l' as string, x: 0, y: 0, z: 0, strength: 0 };
  const liftEv = { foot: 'l' as string };
  const gaitEv = { gait: 'walk' as string };
  const lostEv = { reason: '' as string };
  const recEv = { distance: 0 };
  const STANDING = Object.freeze({});

  const dsOff = new Float64Array(2);
  const nom = new Float64Array(2), xiRef = new Float64Array(2), copCmd = new Float64Array(2), tmp2 = new Float64Array(2);
  const debug: LocomotionDebug = {
    phase: 0, swingSide: -1, swingS: 0, gait: 0, stridePhase: 0, vCmd, heading: 0, turnRate: 0, xi, target, shortfall: 0, standing: false,
    steps: 0, swingTime: 0, dsTime: 0, ffClamp: 1, predXi: new Float64Array(2), omega: 0, h: 0, xiRef, copCmd, swingRef: new Float64Array(3), swingRefVel: new Float64Array(3), assistF: new Float64Array(3), assistT: new Float64Array(3), assistFrac: 0, assistGate: 0, ffResidual: 0, hipPose: new Float64Array(8), hipFF: new Float64Array(18), ffRatio: new Float64Array(rig.jointCount),
  };

  // ---- helpers -------------------------------------------------------------------------------------------
  function smooth01(x: number): number { const t = x < 0 ? 0 : x > 1 ? 1 : x; return t * t * (3 - 2 * t); }
  function minJerk(x: number): number { const t = x < 0 ? 0 : x > 1 ? 1 : x; return t * t * t * (10 + t * (-15 + 6 * t)); }
  function wrapPi(a: number): number { return a - 2 * Math.PI * Math.floor((a + Math.PI) / (2 * Math.PI)); }

  /** Commanded stance centre of pressure p = p0 + g·(ξ − ξ_ref), clamped to the sole (heading frame), into out. */
  function copCmdFor(xx: number, xz: number, rx: number, rz: number, p0x: number, p0z: number, out: Float64Array): void {
    const g = 1 + COP_K / v.omega;
    let ox = g * (xx - rx), oz = g * (xz - rz);
    const fx = Math.sin(v.heading), fz = Math.cos(v.heading);
    let a = ox * fx + oz * fz, l = ox * fz - oz * fx;
    const am = footHZ * SOLE_USE, lm = footHX * SOLE_USE;
    a = a > am ? am : a < -am ? -am : a; l = l > lm ? lm : l < -lm ? -lm : l;
    ox = a * fx + l * fz; oz = a * fz - l * fx;
    out[0] = p0x + ox; out[1] = p0z + oz;
  }

  function readState(ctx: BehaviourContext): void {
    const s = ctx.sensors, st = s.states, po = pelvis * S;
    P[0] = st[po]!; P[1] = st[po + 1]!; P[2] = st[po + 2]!;
    Q[0] = st[po + 3]!; Q[1] = st[po + 4]!; Q[2] = st[po + 5]!; Q[3] = st[po + 6]!;
    pelVel[0] = st[po + 7]!; pelVel[1] = st[po + 8]!; pelVel[2] = st[po + 9]!;
    com[0] = s.com[0]!; com[1] = s.com[1]!; com[2] = s.com[2]!;
    vel[0] = s.comVel[0]!; vel[1] = s.comVel[1]!; vel[2] = s.comVel[2]!;
    v.speed = Math.sqrt(vel[0]! * vel[0]! + vel[2]! * vel[2]!);
    for (let k = 0; k < 2; k++) {
      const f = k === 0 ? s.footL : s.footR;
      footPos[3 * k] = f.position[0]!; footPos[3 * k + 1] = f.position[1]!; footPos[3 * k + 2] = f.position[2]!;
      contact[k] = f.contact ? 1 : 0;
      load[k] = f.load;
      footYaw[k] = f.yaw ?? s.heading;
      const gh = f.groundHeight;
      groundH[k] = gh === gh ? gh : footPos[3 * k + 1]! - f.clearance;
      if (f.contact) { footNrm[3 * k] = f.groundNormal[0]!; footNrm[3 * k + 1] = f.groundNormal[1]!; footNrm[3 * k + 2] = f.groundNormal[2]!; }
      else { footNrm[3 * k] = 0; footNrm[3 * k + 1] = 1; footNrm[3 * k + 2] = 0; }
    }
    kin.update(st);
  }

  /** Ground height and normal below (x, z) into hit; returns the height (NaN if none). */
  function probe(ctx: BehaviourContext, x: number, z: number, fromY: number): number {
    rayO[0] = x; rayO[1] = fromY; rayO[2] = z;
    if (!ctx.world.raycast(rayO, rayD, 2.5, hit)) return Number.NaN;
    return hit.point[1];
  }

  function updateCommand(ctx: BehaviourContext): void {
    const dt = ctx.dt;
    let cx = command[CMD_VX]!, cz = command[CMD_VZ]!;
    if (!(cx === cx)) cx = 0;
    if (!(cz === cz)) cz = 0;
    const dx = cx - vCmd[0]!, dz = cz - vCmd[1]!;
    const dl = Math.sqrt(dx * dx + dz * dz);
    // speeding up vs slowing down: compare the command's magnitude with the current one
    const cur = Math.sqrt(vCmd[0]! * vCmd[0]! + vCmd[1]! * vCmd[1]!), want = Math.sqrt(cx * cx + cz * cz);
    const lim = (want >= cur ? params.maxAccel : params.maxDecel) * dt;
    if (dl > lim) { vCmd[0] = vCmd[0]! + dx * lim / dl; vCmd[1] = vCmd[1]! + dz * lim / dl; }
    else { vCmd[0] = cx; vCmd[1] = cz; }
    // heading: explicit facing, else the travel direction while moving
    const sp = Math.sqrt(vCmd[0]! * vCmd[0]! + vCmd[1]! * vCmd[1]!);
    const f = command[CMD_FACING]!;
    let want2 = v.heading;
    if (f === f) want2 = f;
    else if (want > 0.15) want2 = Math.atan2(cx, cz);
    const e = wrapPi(want2 - v.heading);
    const rl = params.turnRate * dt;
    const d = e > rl ? rl : e < -rl ? -rl : e;
    v.heading = wrapPi(v.heading + d);
    v.headingRate = d / dt;
    // gait
    const ov = command[CMD_GAIT]!;
    const ng = ov === 0 ? GAIT_WALK : ov >= 1 ? GAIT_RUN : selectGait(v.gait, sp);
    v.gait = ng === GAIT_RUN ? GAIT_WALK : ng; // stage 1: running mechanics not built yet; walk at any speed
    gaitAt(v.gait, sp, gp);
    v.lean = gp.lean;
  }

  function beginSwing(ctx: BehaviourContext): void {
    const k = v.sw;
    v.phase = PHASE_SWING;
    v.t = 0;
    // favouring the stance leg (the other one swings): a quicker swing, so less time on it and a shorter step: a limp
    const favSt = k === 0 ? params.favourRight : params.favourLeft;
    v.swingDur = Math.max(MIN_SWING, gp.swingTime * (1 - FAVOUR_SWING * favSt));
    v.swingH = gp.swingHeight;
    swingStart[0] = footPos[3 * k]!; swingStart[1] = footPos[3 * k + 1]!; swingStart[2] = footPos[3 * k + 2]!;
    target[0] = swingStart[0]!; target[1] = swingStart[1]!; target[2] = swingStart[2]!;
    v.startYaw = footYaw[k]!;
    v.targetYaw = v.heading;
    planTarget(ctx, true);
    liftEv.foot = FOOT_NAMES[k]!;
    ctx.emit('liftoff', liftEv);
  }

  /** Foothold for the swing foot from the capture point (see the header). */
  /**
   * Stance capture-point reference and foothold (every swing frame).
   * Nominal foothold p1 = p0 + L·d + side·W·l. Steady DCM offset at touchdown δ = b·d − side·b_y·l
   * (b = L/(e^{ωT}−1), b_y = W/(1+e^{ωT})), so ξ_end = p1 + δ, and between footholds the reference is the
   * exponential ξ_ref(τ) = p0 + (ξ_end − p0)·e^{−ωτ} (τ = time to touchdown). The stance centre of pressure tracks
   * it: p = p0 + g·(ξ − ξ_ref) (g = 1 + k/ω), clamped to the sole (feedForward realises it). What the clamp cuts
   * off is predicted by integrating the closed loop to touchdown, and the foothold moves by the predicted miss
   * (continuous replanning with the measured ξ); a large miss also brings the touchdown forward (step timing).
   */
  function planTarget(ctx: BehaviourContext, first: boolean): void {
    const k = v.sw, st = 1 - k;
    const s = v.t / v.swingDur;
    const tau = Math.max(0, v.swingDur - v.t);
    const px = planted[3 * st]!, pz = planted[3 * st + 2]!;
    const T = v.swingDur + Math.max(0.05, gp.doubleSupport);
    const sp = Math.sqrt(vCmd[0]! * vCmd[0]! + vCmd[1]! * vCmd[1]!);
    const fx = Math.sin(v.heading), fz = Math.cos(v.heading), lx = fz, lz = -fx;
    const dx = sp > 1e-3 ? vCmd[0]! / sp : fx, dz = sp > 1e-3 ? vCmd[1]! / sp : fz;
    const W = Math.max(params.minWidth, gp.stepWidth * params.stepWidthScale) + 2 * LAT_MARGIN;
    const side = k === 0 ? 1 : -1;
    const L = sp * T;
    const eT = Math.exp(v.omega * T);
    const b = L / (eT - 1), by = W / (1 + eT);
    if (first) {
      nom[0] = px + L * dx + side * W * lx; nom[1] = pz + L * dz + side * W * lz;
    } else {
      // the nominal foothold follows the commanded velocity (it may change during the swing)
      const ax = px + L * dx + side * W * lx, az = pz + L * dz + side * W * lz;
      nom[0] = nom[0]! + (ax - nom[0]!) * 0.2; nom[1] = nom[1]! + (az - nom[1]!) * 0.2;
    }
    const endX = nom[0]! + b * dx - side * by * lx, endZ = nom[1]! + b * dz - side * by * lz;
    const ex = Math.exp(-v.omega * tau);
    xiRef[0] = px + (endX - px) * ex; xiRef[1] = pz + (endZ - pz) * ex;
    // commanded centre of pressure and its sole clamp
    copCmdFor(xi[0]!, xi[1]!, xiRef[0]!, xiRef[1]!, px, pz, copCmd);
    // closed-loop prediction to touchdown (12 sub-steps, the reference advancing with it)
    let sx = xi[0]!, sz = xi[1]!;
    const n = 12, h = tau / n;
    for (let i = 0; i < n; i++) {
      const tr = tau - i * h, er = Math.exp(-v.omega * tr);
      copCmdFor(sx, sz, px + (endX - px) * er, pz + (endZ - pz) * er, px, pz, tmp2);
      const g = Math.exp(v.omega * h);
      sx = tmp2[0]! + (sx - tmp2[0]!) * g; sz = tmp2[1]! + (sz - tmp2[1]!) * g;
    }
    if (first) { debug.predXi[0] = sx; debug.predXi[1] = sz; }
    const missX = sx - endX, missZ = sz - endZ;
    let x = nom[0]! + missX, z = nom[1]! + missZ;
    // step timing: a capture point running ahead of plan (forward, or outward past the stance foot) lands sooner
    const missF = missX * fx + missZ * fz, missL = (missX * lx + missZ * lz) * side;
    const urge = Math.max(missF, missL, 0);
    if (!first && s < 0.85 && urge > TIME_MISS0) {
      const cut = ctx.dt * Math.min(1, (urge - TIME_MISS0) / 0.1) * TIME_RATE;
      v.swingDur = Math.max(v.t + 0.1, MIN_SWING, v.swingDur - cut);
    }
    // reach and no-crossing limits relative to the stance foot (heading frame)
    let rf = (x - px) * fx + (z - pz) * fz, rl = ((x - px) * lx + (z - pz) * lz) * side;
    const wantF = rf, wantL = rl;
    if (rl < params.minWidth) rl = params.minWidth;
    if (rl > 0.45) rl = 0.45;
    const maxF = params.maxStepLength, minF = -0.45;
    if (rf > maxF) rf = maxF;
    if (rf < minF) rf = minF;
    const df = wantF - rf, dlat = wantL - rl;
    v.shortfall = Math.sqrt(df * df + (dlat > 0 ? dlat * dlat : 0));
    x = px + rf * fx + side * rl * lx; z = pz + rf * fz + side * rl * lz;
    if (first || s <= REPLAN_END) {
      if (first) { target[0] = x; target[2] = z; }
      else {
        const mx = x - target[0]!, mz = z - target[2]!, ml = Math.sqrt(mx * mx + mz * mz), lim = RETARGET_RATE * ctx.dt;
        if (ml > lim) { target[0] = target[0]! + mx * lim / ml; target[2] = target[2]! + mz * lim / ml; }
        else { target[0] = x; target[2] = z; }
      }
    }
    const gy = probe(ctx, target[0]!, target[2]!, Math.max(P[1]!, footPos[3 * k + 1]! + 0.5));
    if (gy === gy) {
      target[1] = gy;
      targetN[0] = hit.normal[0]; targetN[1] = hit.normal[1]; targetN[2] = hit.normal[2];
      if (targetN[1]! < 0.7) { targetN[0] = 0; targetN[1] = 1; targetN[2] = 0; }
    } else { target[1] = planted[3 * st + 1]!; targetN[0] = 0; targetN[1] = 1; targetN[2] = 0; }
    v.targetYaw = v.heading;
  }

  /** swingPlan 1: horizontal reference state of the swing foot (x, z, vx, vz, ax, az), advanced every frame. */
  const swH = new Float64Array(6);
  /** Quintic from (p0, v0, a0) to (p1, v1, 0) over T, evaluated at τ: writes p, v, a into out[o], out[o+2], out[o+4]. */
  function quintic(p0: number, v0: number, a0: number, p1: number, v1: number, T: number, tau: number, out: Float64Array, o: number): void {
    const T2 = T * T, T3 = T2 * T, d = p1 - p0;
    const c3 = (20 * d - (8 * v1 + 12 * v0) * T - 3 * a0 * T2) / (2 * T3);
    const c4 = (-30 * d + (14 * v1 + 16 * v0) * T + 3 * a0 * T2) / (2 * T3 * T);
    const c5 = (12 * d - 6 * (v1 + v0) * T - a0 * T2) / (2 * T3 * T2);
    const t = tau, t2 = t * t, t3 = t2 * t;
    out[o] = p0 + v0 * t + 0.5 * a0 * t2 + c3 * t3 + c4 * t3 * t + c5 * t3 * t2;
    out[o + 2] = v0 + a0 * t + 3 * c3 * t2 + 4 * c4 * t3 + 5 * c5 * t3 * t;
    out[o + 4] = a0 + 6 * c3 * t + 12 * c4 * t2 + 20 * c5 * t3;
  }
  const qtmp = new Float64Array(6);
  /** Advance swH to the swing time v.t (horizontal motion between 8 % and 92 % of the swing, as the min-jerk path). */
  function advanceSwingPlan(dt: number): void {
    const t0 = 0.08 * v.swingDur, t1 = 0.92 * v.swingDur, t = v.t;
    if (t <= t0) { swH[0] = swingStart[0]!; swH[1] = swingStart[2]!; swH[2] = swH[3] = swH[4] = swH[5] = 0; return; }
    const fx = Math.sin(v.heading), fz = Math.cos(v.heading), ve = params.swingEndVel;
    const prev = Math.max(t0, t - dt), T = t1 - prev;
    if (T <= dt * 1.01) { swH[0] = target[0]!; swH[1] = target[2]!; swH[2] = 0; swH[3] = 0; swH[4] = swH[5] = 0; return; }
    const tau = t - prev;
    quintic(swH[0]!, swH[2]!, swH[4]!, target[0]!, ve * fx, T, tau, qtmp, 0);
    quintic(swH[1]!, swH[3]!, swH[5]!, target[2]!, ve * fz, T, tau, qtmp, 1);
    swH[0] = qtmp[0]!; swH[2] = qtmp[2]!; swH[4] = qtmp[4]!;
    swH[1] = qtmp[1]!; swH[3] = qtmp[3]!; swH[5] = qtmp[5]!;
  }

  /** Swing sole reference at progress s into out. */
  function swingPoint(s: number, out: Float64Array): void {
    const sc = s < 0 ? 0 : s;
    const a = minJerk((sc - 0.08) / 0.84);
    out[0] = swingStart[0]! + (target[0]! - swingStart[0]!) * a;
    out[2] = swingStart[2]! + (target[2]! - swingStart[2]!) * a;
    const top = Math.max(swingStart[1]!, target[1]!);
    const yb = swingStart[1]! + (target[1]! - swingStart[1]!) * minJerk((sc - 0.1) / 0.8);
    const arc = sc >= 1 ? 0 : Math.sin(Math.PI * Math.min(1, sc));
    // clearance measured above the higher ground; the arc peaks early (toes clear the ground sooner) and lands flat
    out[1] = yb + (top - yb) * arc + v.swingH * arc * (1 - 0.25 * sc) - (sc > 0.9 ? 0.015 * (sc - 0.9) / 0.1 : 0);
  }

  function touchdown(ctx: BehaviourContext): void {
    const k = v.sw;
    planted[3 * k] = footPos[3 * k]!; planted[3 * k + 1] = footPos[3 * k + 1]!; planted[3 * k + 2] = footPos[3 * k + 2]!;
    plantedYaw[k] = v.targetYaw;
    plantedN[3 * k] = targetN[0]!; plantedN[3 * k + 1] = targetN[1]!; plantedN[3 * k + 2] = targetN[2]!;
    const st = ctx.sensors, f = k === 0 ? st.footL : st.footR;
    const vy = -f.velocity[1]!;
    stepEv.foot = FOOT_NAMES[k]!; stepEv.x = footPos[3 * k]!; stepEv.y = footPos[3 * k + 1]!; stepEv.z = footPos[3 * k + 2]!;
    stepEv.strength = Math.min(1, Math.max(0.05, 0.25 * Math.max(0, vy) + 0.15 * v.speed));
    ctx.emit('footstep', stepEv);
    v.steps++;
    v.lastTd = ctx.time;
    if (k === 0) v.stridePhase = 0; else v.stridePhase = 0.5;
    // the trailing foot swings next
    v.sw = 1 - k;
    v.phase = PHASE_DOUBLE;
    v.t = 0;
    v.dsDur = Math.max(0.06, gp.doubleSupport);
    v.firstStep = false;
  }

  function checkGiveUp(ctx: BehaviourContext): void {
    if (v.lostSent) return;
    const s = ctx.sensors;
    let reason = '';
    const gy = Math.min(groundH[0]!, groundH[1]!);
    if (s.tilt > params.giveUpTilt * Math.PI / 180) reason = 'tilt';
    else if (P[1]! - gy < params.giveUpHeight * standPelvisH) reason = 'low';
    else if (s.nonFootContact) reason = 'bodyContact';
    if (reason !== '') {
      v.lostSent = true;
      v.phase = PHASE_LOST;
      lostEv.reason = reason;
      ctx.emit('balanceLost', lostEv);
    }
  }

  // ---- per-step logic ------------------------------------------------------------------------------------
  function logic(ctx: BehaviourContext): void {
    const dt = ctx.dt;
    v.t += dt;
    const sp = Math.sqrt(vCmd[0]! * vCmd[0]! + vCmd[1]! * vCmd[1]!);
    const wantMove = sp > 0.05 || Math.sqrt(command[CMD_VX]! ** 2 + command[CMD_VZ]! ** 2) > 0.05 || params.stepInPlace > 0.5;
    if (v.phase === PHASE_DOUBLE) {
      // standing still: nothing commanded, the body nearly at rest and the capture point inside the feet
      const midX = 0.5 * (planted[0]! + planted[3]!), midZ = 0.5 * (planted[2]! + planted[5]!);
      const xe = Math.sqrt((xi[0]! - midX) ** 2 + (xi[1]! - midZ) ** 2);
      const settled = !wantMove && v.speed < 0.12 && xe < 0.1;
      if (settled) {
        v.standT += dt;
        if (v.standT > 0.3 && !v.standingSent) { v.standingSent = true; ctx.emit('standing', STANDING); }
        return;
      }
      v.standT = 0;
      if (v.standingSent && wantMove) v.standingSent = false;
      // gait initiation: from rest the first swing foot is the one behind (else the one the capture point is away
      // from); the weight first moves off it
      if (v.firstStep && v.t < 2 * dt) {
        const fx = sp > 0.05 ? vCmd[0]! / sp : Math.sin(v.heading), fz = sp > 0.05 ? vCmd[1]! / sp : Math.cos(v.heading);
        const dl = (planted[0]! - planted[3]!) * fx + (planted[2]! - planted[5]!) * fz;
        // deliberate first foot (params.firstFoot 0 left / 1 right), else the trailing foot, else the left
        v.sw = params.firstFoot >= 0 ? (params.firstFoot > 0.5 ? 1 : 0) : dl < -0.03 ? 0 : dl > 0.03 ? 1 : 0;
      }
      if (v.t >= v.dsDur && (load[v.sw]! < 0.35 || v.t >= v.dsDur + params.dsHoldMax)) beginSwing(ctx);
      return;
    }
    if (v.phase === PHASE_SWING) {
      const k = v.sw;
      const s = v.t / v.swingDur;
      planTarget(ctx, false);
      // touchdown: sole down near the foothold late in the swing (a scuff far from it is not a landing)
      const dx = footPos[3 * k]! - target[0]!, dz = footPos[3 * k + 2]! - target[2]!;
      const near = dx * dx + dz * dz < TD_NEAR * TD_NEAR;
      if ((s > 0.6 && contact[k] === 1 && (near || s > 0.95)) || s >= 1.3) touchdown(ctx);
    }
  }

  function ensurePlanted(): void {
    for (let k = 0; k < 2; k++) {
      if (v.phase === PHASE_SWING && v.sw === k) continue;
      // a supporting foot that slipped is re-anchored where it is
      if (contact[k] === 1) {
        const dx = footPos[3 * k]! - planted[3 * k]!, dz = footPos[3 * k + 2]! - planted[3 * k + 2]!;
        if (dx * dx + dz * dz > 0.02 * 0.02) { planted[3 * k] = footPos[3 * k]!; planted[3 * k + 2] = footPos[3 * k + 2]!; }
        planted[3 * k + 1] = footPos[3 * k + 1]!;
      }
    }
  }

  // ---- outputs -------------------------------------------------------------------------------------------
  function computeQdes(): void {
    const half = 0.5 * v.heading, sy = Math.sin(half), cy = Math.cos(half);
    const lean = v.lean, ph = 0.5 * lean, sx = Math.sin(ph), cx = Math.cos(ph);
    Qdes[0] = cy * sx; Qdes[1] = cx * sy; Qdes[2] = -sy * sx; Qdes[3] = cy * cx;
  }

  /** Heel rise of foot k (rad): the trailing foot in double support while walking, ramping to params.heelRise over
   *  the nominal double-support time; 0 otherwise. */
  function heelRiseOf(k: number): number {
    if (!(params.heelRise > 0) || v.phase !== PHASE_DOUBLE || v.firstStep || v.standT > 0 || v.standingSent || k !== v.sw) return 0;
    return params.heelRise * Math.PI / 180 * smooth01(v.t / Math.max(0.05, v.dsDur));
  }

  function writeLegs(ctx: BehaviourContext): void {
    const out = ctx.out;
    const gy = v.phase === PHASE_SWING ? groundH[1 - v.sw]! : 0.5 * (groundH[0]! + groundH[1]!);
    const hd = gy + standPelvisH - gp.pelvisDrop;
    v.groundY = gy;
    // stance pose targets lead the measured pelvis by the hip drive's lag c/k = 2ζ·sqrt(I/k) (the drive damps the
    // joint's velocity toward zero, so a steadily rotating stance hip trails a target that only follows the body)
    const kS = hipK * Math.min(params.legStiffness * (0.4 + 0.6 * params.strength), TONE_MAX);
    const lead = 2 * STANCE_ZETA_HIP * Math.sqrt(hipI / kS);
    pelvisCmd[0] = P[0]! + pelVel[0]! * lead; pelvisCmd[2] = P[2]! + pelVel[2]! * lead;
    pelvisCmd[1] = Math.min(Math.max(hd, P[1]! - 0.04), P[1]! + 0.03);
    for (let k = 0; k < 2; k++) {
      const swingNow = v.phase === PHASE_SWING && v.sw === k;
      if (!swingNow) {
        sA[0] = planted[3 * k]!; sA[1] = planted[3 * k + 1]!; sA[2] = planted[3 * k + 2]!;
        if (contact[k] === 0) sA[1] = sA[1]! - 0.015;
        // double support: the leg that should carry less is shortened a little (the stiff pose drives, not the
        // feed-forward force, decide how two planted legs share the load)
        else if (v.phase === PHASE_DOUBLE && !v.standingSent) sA[1] = sA[1]! + SPLIT_LEN * Math.max(0, 0.5 - wsplit[k]!);
        nrm[0] = plantedN[3 * k]!; nrm[1] = plantedN[3 * k + 1]!; nrm[2] = plantedN[3 * k + 2]!;
        if (contact[k] === 1) { nrm[0] = footNrm[3 * k]!; nrm[1] = footNrm[3 * k + 1]!; nrm[2] = footNrm[3 * k + 2]!; }
        fwd[0] = Math.sin(plantedYaw[k]!); fwd[1] = 0; fwd[2] = Math.cos(plantedYaw[k]!);
        const rise = heelRiseOf(k);
        if (rise > 0) {
          // push-off: the trailing foot rolls onto its toe (pivot at the front of the sole): the sole centre rises and
          // moves back toward the pivot by the rotation, the sole normal tilts forward
          const sn = Math.sin(rise), cs = Math.cos(rise);
          sA[0] = sA[0]! + fwd[0]! * footHZ * (1 - cs); sA[2] = sA[2]! + fwd[2]! * footHZ * (1 - cs); sA[1] = sA[1]! + footHZ * sn;
          nrm[0] = plantedN[3 * k]! * cs + fwd[0]! * sn; nrm[1] = plantedN[3 * k + 1]! * cs; nrm[2] = plantedN[3 * k + 2]! * cs + fwd[2]! * sn;
        }
        footRotation(nrm, 0, fwd, 0, mat, footQ, 0);
        kneeDir[0] = fwd[0]!; kneeDir[1] = 0; kneeDir[2] = fwd[2]!;
        ik[k]!.solve(pelvisCmd, 0, Qdes, 0, sA, 0, footQ, 0, kneeDir, 0, out.pose);
      } else {
        const lead = params.swingLead;
        const s = v.t / v.swingDur, ds = ctx.dt / v.swingDur;
        swingPoint(s, swingRef);
        swingPoint(s + lead / v.swingDur, swingCmd);
        if (params.swingPlan > 0.5) {
          advanceSwingPlan(ctx.dt);
          const hold = s > 1;
          const vx = hold ? 0 : swH[2]!, vz = hold ? 0 : swH[3]!, ax = hold ? 0 : swH[4]!, az = hold ? 0 : swH[5]!;
          swingRef[0] = swH[0]!; swingRef[2] = swH[1]!;
          swingCmd[0] = swH[0]! + vx * lead + 0.5 * ax * lead * lead; swingCmd[2] = swH[1]! + vz * lead + 0.5 * az * lead * lead;
        }
        if (s < 0.95) {
          let ex = (swingRef[0]! - footPos[3 * k]!) * 1.0, ey = (swingRef[1]! - footPos[3 * k + 1]!) * 1.0, ez = (swingRef[2]! - footPos[3 * k + 2]!) * 1.0;
          const el = Math.sqrt(ex * ex + ey * ey + ez * ez);
          if (el > 0.05) { ex *= 0.05 / el; ey *= 0.05 / el; ez *= 0.05 / el; }
          swingCmd[0] = swingCmd[0]! + ex; swingCmd[1] = swingCmd[1]! + ey; swingCmd[2] = swingCmd[2]! + ez;
        }
        // the clearance is meant for the lowest point of the sole: when the knee folds more than the ankle can
        // follow the toe hangs below the sole centre; lift the command by that hang (until the set-down)
        const cc = (k === 0 ? ctx.sensors.footL : ctx.sensors.footR).cornerClearance;
        if (cc && s > 0.05 && s < 0.85) {
          const cmin = Math.min(cc[0]!, cc[1]!, cc[2]!, cc[3]!);
          const clr = (k === 0 ? ctx.sensors.footL : ctx.sensors.footR).clearance;
          const hang = cmin === cmin ? Math.min(Math.max(clr - cmin, 0), 0.06) : 0;
          swingCmd[1] = swingCmd[1]! + hang * (1 - smooth01((s - 0.7) / 0.15));
        }
        swingPoint(s + ds, sA);
        swingPoint(Math.max(0, s - ds), sB);
        const idt2 = 1 / (ctx.dt * ctx.dt);
        for (let i = 0; i < 3; i++) swingAcc[i] = s > 1 ? 0 : (sA[i]! - 2 * swingRef[i]! + sB[i]!) * idt2;
        if (params.swingPlan > 0.5) {
          // horizontal: the replanned quintic state replaces the min-jerk path (position, velocity, acceleration)
          const dtt = ctx.dt;
          const px = swH[0]!, pz = swH[1]!, vx = s > 1 ? 0 : swH[2]!, vz = s > 1 ? 0 : swH[3]!, ax = s > 1 ? 0 : swH[4]!, az = s > 1 ? 0 : swH[5]!;
          sA[0] = px + vx * dtt; sA[2] = pz + vz * dtt; sB[0] = px - vx * dtt; sB[2] = pz - vz * dtt;
          swingAcc[0] = ax; swingAcc[2] = az;
        }
        // velocity feedback on the swing foot (outer loop, horizontal): the joint drives alone overshoot the foothold
        // and land with the foot still moving; this brings it to the reference velocity (zero at the set-down)
        debug.swingRef[0] = swingRef[0]!; debug.swingRef[1] = swingRef[1]!; debug.swingRef[2] = swingRef[2]!;
        for (let i = 0; i < 3; i++) debug.swingRefVel[i] = s > 1 ? 0 : (sA[i]! - sB[i]!) * (0.5 / ctx.dt);
        if (SWING_KD > 0) {
          const fv = (k === 0 ? ctx.sensors.footL : ctx.sensors.footR).velocity, i2 = 0.5 / ctx.dt;
          const evx = (s > 1 ? 0 : (sA[0]! - sB[0]!) * i2) - fv[0]!, evz = (s > 1 ? 0 : (sA[2]! - sB[2]!) * i2) - fv[2]!;
          swingCmd[0] = swingCmd[0]! + SWING_KD * evx; swingCmd[2] = swingCmd[2]! + SWING_KD * evz;
        }
        const sb = Math.min(Math.max(s + lead / v.swingDur, 0), 1);
        const yaw = v.startYaw + wrapPi(v.targetYaw - v.startYaw) * minJerk(sb);
        const fx = Math.sin(yaw), fz = Math.cos(yaw);
        const pitch = 0.12 * Math.sin(Math.PI * sb) * (1 - sb);
        const nb = smooth01((sb - 0.5) / 0.4);
        nrm[0] = targetN[0]! * nb - fx * pitch; nrm[1] = 1 - nb + targetN[1]! * nb; nrm[2] = targetN[2]! * nb - fz * pitch;
        fwd[0] = fx; fwd[1] = pitch; fwd[2] = fz;
        footRotation(nrm, 0, fwd, 0, mat, footQ, 0);
        kneeDir[0] = fx; kneeDir[1] = 0; kneeDir[2] = fz;
        const pl = 0.04;
        pSw[0] = P[0]! + pelVel[0]! * pl; pSw[1] = P[1]!; pSw[2] = P[2]! + pelVel[2]! * pl;
        ik[k]!.solve(pSw, 0, Q, 0, swingCmd, 0, footQ, 0, kneeDir, 0, out.pose);
      }
    }
    for (let i = 0; i < 6; i++) out.poseWeight[legJ[i]!] = 1;
    // swingHipRate: the swing hip's target turns at most this fast (deg/s) from the last written one (no jumps at
    // lift-off or from a replanned foothold); the stance hip is written as solved
    const rate = params.swingHipRate * Math.PI / 180 * ctx.dt;
    for (let k = 0; k < 2; k++) {
      const o = 4 * ik[k]!.hipJoint, p = 4 * k;
      if (rate > 0 && hipPrevOk && v.phase === PHASE_SWING && k === v.sw) {
        let ax = out.pose[o]!, ay = out.pose[o + 1]!, az = out.pose[o + 2]!, aw = out.pose[o + 3]!;
        const bx = hipPrev[p]!, by = hipPrev[p + 1]!, bz = hipPrev[p + 2]!, bw = hipPrev[p + 3]!;
        let d = ax * bx + ay * by + az * bz + aw * bw;
        if (d < 0) { ax = -ax; ay = -ay; az = -az; aw = -aw; d = -d; }
        const ang = 2 * Math.acos(Math.min(1, d));
        if (ang > rate) { // nlerp by the allowed fraction
          const u = rate / ang;
          let x = bx + (ax - bx) * u, y = by + (ay - by) * u, z = bz + (az - bz) * u, w = bw + (aw - bw) * u;
          const n = 1 / Math.sqrt(x * x + y * y + z * z + w * w); x *= n; y *= n; z *= n; w *= n;
          out.pose[o] = x; out.pose[o + 1] = y; out.pose[o + 2] = z; out.pose[o + 3] = w;
        }
      }
      for (let i = 0; i < 4; i++) hipPrev[p + i] = out.pose[o + i]!;
    }
    hipPrevOk = true;
    for (let k = 0; k < 2; k++) { const o = 4 * ik[k]!.hipJoint; for (let i = 0; i < 4; i++) debug.hipPose[4 * k + i] = out.pose[o + i]!; }
  }

  function writeTones(ctx: BehaviourContext): void {
    const out = ctx.out;
    const st = 0.4 + 0.6 * params.strength;
    for (let k = 0; k < 2; k++) {
      const g = ik[k]!;
      const hip = g.hipJoint, knee = g.kneeJoint, ankle = g.ankleJoint;
      const swingNow = v.phase === PHASE_SWING && v.sw === k;
      if (swingNow) {
        const tone = Math.min(params.swingStiffness * st, TONE_MAX);
        const s = v.t / v.swingDur;
        const z = 0.75 + (1.2 - 0.75) * smooth01((s - 0.7) / 0.25);
        const lift = 1 - smooth01((s - 0.16) / 0.15);
        out.tone[hip] = Math.min(tone * (1 + lift), TONE_MAX); out.tone[knee] = tone * 0.9 * (1 - 0.6 * lift); out.tone[ankle] = tone * 0.6;
        out.dampingRatio[hip] = z; out.dampingRatio[knee] = z; out.dampingRatio[ankle] = 1;
      } else {
        const fav = k === 0 ? params.favourLeft : params.favourRight;
        const tone = Math.min(params.legStiffness * st * (1 - FAVOUR_TONE * fav), TONE_MAX);
        // single-support ankle: soft, so the feed-forward ankle torque sets the commanded centre of pressure
        out.tone[hip] = tone; out.tone[knee] = tone; out.tone[ankle] = tone * (v.phase === PHASE_SWING ? params.stanceAnkleTone : 0.8);
        // landing: the foot that just touched down yields for LAND_T: compliant ankle (the sole settles flat under
        // the load instead of bouncing) and a knee that gives a little, tone back up by mid double support
        if (v.phase === PHASE_DOUBLE && !v.firstStep && k === 1 - v.sw && v.t < LAND_T) {
          const u = v.t / LAND_T;
          out.tone[ankle] = tone * params.stanceAnkleTone;
          out.tone[knee] = tone * (LAND_KNEE + (1 - LAND_KNEE) * u);
        }
        const pl = contact[k] === 1 ? 1 : 0;
        out.dampingRatio[hip] = 1 + (STANCE_ZETA_HIP - 1) * pl; out.dampingRatio[knee] = 1 + 0.5 * pl; out.dampingRatio[ankle] = 1 + 1.0 * pl;
      }
      out.toneWeight[hip] = 1; out.toneWeight[knee] = 1; out.toneWeight[ankle] = 1;
    }
    const tt = Math.min(params.trunkStiffness * st, TONE_MAX);
    out.tone[lumbar] = tt; out.tone[thoracic] = tt; out.toneWeight[lumbar] = 1; out.toneWeight[thoracic] = 1;
    out.dampingRatio[lumbar] = 1.4; out.dampingRatio[thoracic] = 1.4;
    for (let i = 0; i < armJ.length; i++) {
      const j = armJ[i]!;
      out.tone[j] = params.armTone; out.toneWeight[j] = 1; out.dampingRatio[j] = 1.1;
    }
    out.tone[neck] = Math.max(params.armTone, 0.8); out.toneWeight[neck] = 1; out.dampingRatio[neck] = 1.2;
    out.tone[head] = Math.max(params.armTone, 0.8); out.toneWeight[head] = 1; out.dampingRatio[head] = 1.2;
  }

  function writeUpper(ctx: BehaviourContext): void {
    const out = ctx.out;
    const fx = Math.sin(v.heading), fz = Math.cos(v.heading);
    refIn.phase = v.stridePhase; refIn.speed = v.speed; refIn.commandSpeed = Math.sqrt(vCmd[0]! ** 2 + vCmd[1]! ** 2);
    refIn.gait = v.gait; refIn.heading = v.heading; refIn.turnRate = v.headingRate; refIn.lean = v.lean; refIn.bank = 0;
    refIn.stance = v.phase === PHASE_SWING ? 1 - v.sw : -1;
    refIn.footSplit = (footPos[3]! - footPos[0]!) * fx + (footPos[5]! - footPos[2]!) * fz;
    refIn.time = ctx.time; refIn.dt = ctx.dt;
    refOut.weight.fill(0);
    reference.sample(refIn, refOut);
    for (let i = 0; i < upper.length; i++) {
      const j = upper[i]!, w = refOut.weight[j]!;
      if (!(w > 0)) continue;
      const o = 4 * j;
      out.pose[o] = refOut.pose[o]!; out.pose[o + 1] = refOut.pose[o + 1]!; out.pose[o + 2] = refOut.pose[o + 2]!; out.pose[o + 3] = refOut.pose[o + 3]!;
      out.poseWeight[j] = w > 1 ? 1 : w;
    }
  }

  /** Load share each foot should carry (into wsplit): 1 on the stance foot in swing, the lateral capture-point law in double support. */
  function computeSplit(): void {
    // stance feet and their weights
    let wl = 0, wr = 0;
    if (v.phase === PHASE_SWING) { if (v.sw === 0) wr = 1; else wl = 1; }
    else {
      // double support: the lateral centre of pressure regulates the capture point toward where the periodic gait
      // wants it at lift-off (just inside the foot that stays: offset b_y·e^{ω·Tds}); the split between the feet
      // follows from it. At gait initiation this first loads the swing foot, which moves the body over the stance
      // foot (the human anticipatory postural adjustment), then unloads it.
      const lx = Math.cos(v.heading), lz = -Math.sin(v.heading);
      const st = 1 - v.sw, side = v.sw === 0 ? 1 : -1;
      const W = Math.max(params.minWidth, gp.stepWidth * params.stepWidthScale);
      const T = v.swingDur + v.dsDur;
      const bIn = W / (1 + Math.exp(v.omega * T)) * Math.exp(v.omega * v.dsDur) + DS_LAT_MARGIN;
      const latSt = footPos[3 * st]! * lx + footPos[3 * st + 2]! * lz;
      const latXi = xi[0]! * lx + xi[1]! * lz;
      const pLat = latXi + DS_KXI * (latXi - (latSt + side * bIn));
      const la = footPos[0]! * lx + footPos[2]! * lz, lb = footPos[3]! * lx + footPos[5]! * lz;
      // fore-aft: the capture point goes to where the next single support's reference starts, (L + b)·e^{−ω·Tss}
      // ahead of the foot that stays; what the split does not give, a fore-aft shift of the pressure points does
      const fx = Math.sin(v.heading), fz = Math.cos(v.heading);
      const sp = Math.sqrt(vCmd[0]! * vCmd[0]! + vCmd[1]! * vCmd[1]!);
      const Tss = Math.max(MIN_SWING, gp.swingTime), Ts = Tss + Math.max(0.05, gp.doubleSupport);
      const L = sp * Ts, b = L / (Math.exp(v.omega * Ts) - 1);
      const f0 = (L + b) * Math.exp(-v.omega * Tss);
      const fSt = footPos[3 * st]! * fx + footPos[3 * st + 2]! * fz, fXi = xi[0]! * fx + xi[1]! * fz;
      const pF = fXi + DS_KXI * (fXi - (fSt + f0));
      let a: number;
      if (Math.abs(lb - la) > 0.04) a = Math.min(0.98, Math.max(0.02, (pLat - la) / (lb - la)));
      else a = 0.5;
      wl = 1 - a; wr = a;
      const fSplit = (1 - a) * (footPos[0]! * fx + footPos[2]! * fz) + a * (footPos[3]! * fx + footPos[5]! * fz);
      let eF = pF - fSplit;
      const em = footHZ * SOLE_USE;
      eF = eF > em ? em : eF < -em ? -em : eF;
      dsOff[0] = eF * fx; dsOff[1] = eF * fz;
      if (v.standT > 0 || v.standingSent) { wl = 0.5; wr = 0.5; dsOff[0] = 0; dsOff[1] = 0; }
    }
    wsplitPhase[0] = wl; wsplitPhase[1] = wr;
    if (contact[0] === 0) wl = 0;
    if (contact[1] === 0) wr = 0;
    wsplit[0] = wl; wsplit[1] = wr;
  }

  /** Debug: the hip feed-forward added since the previous snapshot, as term `term` (0 stance, 1 trunk, 2 rest). */
  function hipSnap(term: number): void {
    const h = debug.hipFF, J = tq.joint;
    for (let k = 0; k < 2; k++) {
      const j = 3 * ik[k]!.hipJoint, o = 9 * k + 3 * term;
      let px = 0, py = 0, pz = 0;
      for (let t = 0; t < term; t++) { px += h[9 * k + 3 * t]!; py += h[9 * k + 3 * t + 1]!; pz += h[9 * k + 3 * t + 2]!; }
      h[o] = J[j]! - px; h[o + 1] = J[j + 1]! - py; h[o + 2] = J[j + 2]! - pz;
    }
  }

  function feedForward(ctx: BehaviourContext): void {
    tq.clear();
    debug.hipFF.fill(0);
    const ff = params.feedForward;
    if (!(ff > 0)) return;
    const h = Math.max(0.3, com[1]! - v.groundY);
    const wl = wsplit[0]!, wr = wsplit[1]!;
    const ws = wl + wr;
    if (ws > 1e-3) {
      const mg = M * G * ff;
      let hT = pelvisCmd[1]!, vyT = 0;
      if (params.ffHeightMode > 0.5 && !(v.standT > 0 || v.standingSent) && !v.firstStep) {
        // inverted-pendulum arc of the pelvis over the supporting foot: z = sqrt(Lp² − d²), ż = −d·ḋ / z
        const kf = 1 - v.sw; // single support: the stance foot; double: the leading foot
        const dx = P[0]! - planted[3 * kf]!, dz = P[2]! - planted[3 * kf + 2]!, d = Math.sqrt(dx * dx + dz * dz);
        const Lp = standPelvisH - gp.pelvisDrop, z = Math.sqrt(Math.max(Lp * Lp - d * d, 0.64 * Lp * Lp));
        hT = planted[3 * kf + 1]! + z;
        vyT = d > 1e-4 ? -(dx * pelVel[0]! + dz * pelVel[2]!) / z : 0;
      }
      let dF = ff * params.ffHeightGain * (12000 * Math.min(Math.max(hT - P[1]!, -0.05), 0.05) - 1500 * (pelVel[1]! - vyT));
      const spC = Math.sqrt(vCmd[0]! * vCmd[0]! + vCmd[1]! * vCmd[1]!);
      const fast = !(v.standT > 0 || v.standingSent) && spC > params.ffFastSpeed;
      debug.ffResidual = 0;
      if (fast && params.ffPendulumCap > 0) {
        const vh = Math.sqrt(vel[0]! * vel[0]! + vel[2]! * vel[2]!), cap = params.ffPendulumCap * M * ff * vh * vh / Math.max(0.5, standPelvisH);
        const c = dF > cap ? cap : dF < -cap ? -cap : dF;
        debug.ffResidual = dF - c; dF = c;
      }
      const fyT = mg + dF;
      const axial = fast && params.ffDsAxial > 0.5 && v.phase === PHASE_DOUBLE && !v.firstStep;
      // pressure point: the sole centres, moved against the speed error (ankle strategy: a centre of pressure behind
      // the COM accelerates it), within the sole
      // (fore-aft only: the speed error along the heading; lateral balance is the foot placement's job)
      const hx = Math.sin(v.heading), hz = Math.cos(v.heading);
      let el = ((vCmd[0]! - vel[0]!) * hx + (vCmd[1]! - vel[2]!) * hz) * COP_KV;
      const em = footHZ * 0.6;
      if (el > em) el = em; else if (el < -em) el = -em;
      // moving: the double-support capture-point law's fore-aft shift (computeSplit) replaces the speed term
      const moving = !(v.standT > 0 || v.standingSent);
      const ex = moving ? -dsOff[0]! : el * hx, ez = moving ? -dsOff[1]! : el * hz;
      for (let k = 0; k < 2; k++) {
        const w = (k === 0 ? wl : wr) / ws;
        if (w < 1e-3) continue;
        // single support: the commanded centre of pressure of the capture-point tracking law (planTarget)
        const ss = v.phase === PHASE_SWING;
        let px = ss ? copCmd[0]! : footPos[3 * k]! - ex, pz = ss ? copCmd[1]! : footPos[3 * k + 2]! - ez;
        const rz = heelRiseOf(k);
        if (rz > 0) { // a rising heel puts the pressure on the ball of the foot
          const u = Math.min(1, rz / (params.heelRise * Math.PI / 180)), hx = Math.sin(plantedYaw[k]!), hz2 = Math.cos(plantedYaw[k]!);
          const bx = footPos[3 * k]! + hx * footHZ * SOLE_USE, bz = footPos[3 * k + 2]! + hz2 * footHZ * SOLE_USE;
          px = px + (bx - px) * u; pz = pz + (bz - pz) * u;
        }
        let fy = w * fyT, fx = fy * (com[0]! - px) / h, fz = fy * (com[2]! - pz) / h, py = com[1]! - h;
        if (axial) {
          if (k === v.sw) { // trailing: along the leg from the ball of the foot to the hip, vertical part w·m·g
            const hy = Math.sin(plantedYaw[k]!), hz3 = Math.cos(plantedYaw[k]!);
            px = footPos[3 * k]! + hy * footHZ * SOLE_USE; pz = footPos[3 * k + 2]! + hz3 * footHZ * SOLE_USE; py = footPos[3 * k + 1]!;
            const jp = kin.jointPos, hj = 3 * ik[k]!.hipJoint;
            const lx = jp[hj]! - px, ly = Math.max(0.2, jp[hj + 1]! - py), lz = jp[hj + 2]! - pz;
            fy = w * mg; fx = fy * lx / ly; fz = fy * lz / ly;
          } else { // leading: its share of m·g plus the whole height correction
            fy = w * mg + dF; fx = fy * (com[0]! - px) / h; fz = fy * (com[2]! - pz) / h;
          }
        }
        tq.arg[0] = px; tq.arg[1] = py; tq.arg[2] = pz; tq.arg[3] = fx; tq.arg[4] = fy; tq.arg[5] = fz;
        tq.addForceArg(kin, stanceChain[k]!, -1);
      }
    }
    hipSnap(0);
    // trunk attitude (SIMBICON-style, in the world frame): a torque on the pelvis toward the commanded orientation,
    // reacted by the stance thigh(s) in proportion to their load: the stance hip holds the trunk upright however the
    // leg under it is inclined
    // trunkNoContact: the stance hip keeps holding the trunk while its foot is off contact (rolling onto the toe late
    // in stance, a bounce): the weights come from the phase, not the contact
    const keep = params.trunkNoContact > 0.5 && v.phase !== PHASE_LOST;
    const tl = keep ? wsplitPhase[0]! : wl, tr = keep ? wsplitPhase[1]! : wr, tw = tl + tr;
    if (tw > 1e-3) {
      // rotation vector of Qdes·conj(Q) (world)
      const ax = Qdes[0]!, ay = Qdes[1]!, az = Qdes[2]!, aw = Qdes[3]!;
      const bx = -Q[0]!, by = -Q[1]!, bz = -Q[2]!, bw = Q[3]!;
      let ex = aw * bx + ax * bw + ay * bz - az * by, ey = aw * by - ax * bz + ay * bw + az * bx, ez = aw * bz + ax * by - ay * bx + az * bw;
      const ew = aw * bw - ax * bx - ay * by - az * bz;
      const sg = ew < 0 ? -2 : 2;
      ex *= sg; ey *= sg; ez *= sg;
      const po = pelvis * S, st = ctx.sensors.states;
      const kp = TORSO_KP * ff * params.ffTrunkGain, kd = TORSO_KD * ff * params.ffTrunkGain;
      const tx = kp * ex - kd * st[po + 10]!, ty = 0.5 * (kp * ey - kd * st[po + 11]!), tz = kp * ez - kd * st[po + 12]!;
      for (let k = 0; k < 2; k++) {
        const w = (k === 0 ? tl : tr) / tw;
        if (w < 1e-3) continue;
        tq.add(ik[k]!.hipJoint, -w * tx, -w * ty, -w * tz);
      }
    }
    hipSnap(1);
    tq.gravityScale = ff; tq.addGravityS(kin, lumbar);
    tq.gravityScale = ff; tq.addGravityS(kin, thoracic);
    tq.gravityScale = ff; tq.addGravityS(kin, neck);
    tq.gravityScale = ff; tq.addGravityS(kin, head);
    if (v.phase === PHASE_SWING) {
      const k = v.sw, g = ik[k]!;
      tq.gravityScale = ff; tq.addGravityS(kin, g.hipJoint);
      tq.gravityScale = ff; tq.addGravityS(kin, g.kneeJoint);
      tq.gravityScale = ff; tq.addGravityS(kin, g.ankleJoint);
      const m = 4 * ff;
      tq.arg[0] = footPos[3 * k]!; tq.arg[1] = footPos[3 * k + 1]!; tq.arg[2] = footPos[3 * k + 2]!;
      tq.arg[3] = m * swingAcc[0]!; tq.arg[4] = m * swingAcc[1]!; tq.arg[5] = m * swingAcc[2]!;
      tq.addForceArg(kin, swingChain[k]!, 1);
    }
    hipSnap(2);
    const str = 0.4 + 0.6 * params.strength;
    for (let j = 0; j < J; j++) {
      const ts = Math.max(0, ctx.below.torqueScale[j]!);
      const isLeg = rig.jointRegion[j] === 'leg_l' || rig.jointRegion[j] === 'leg_r';
      tqLimit[j] = rig.jointMaxTorque[j]! * ts * 0.85 * (isLeg ? str : 1);
    }
    for (let j = 0; j < J; j++) {
      const x = tq.joint[3 * j]!, y = tq.joint[3 * j + 1]!, z = tq.joint[3 * j + 2]!;
      debug.ffRatio[j] = Math.sqrt(x * x + y * y + z * z) / Math.max(tqLimit[j]!, 1e-9);
    }
    tq.emit(ctx.out.assists, tqLimit);
    debug.ffClamp = tq.lastClamp;
  }

  /**
   * Assists (all 0 by default = pure physics): bounded external force / torque on the pelvis.
   *  forward / lateral: F = −a·m·g·sat((ξ − ξ_ref)/0.1 m) per heading axis (single support: the stance reference;
   *    double support: none, its law has no ξ reference); lift: a·m·g up in single support; upright: torque
   *    −a·m·g·h·sat(e/0.2 rad) about the axis of the tilt error e (tilt minus the gait lean). |F| ≤ assistMax·m·g,
   *    |τ| ≤ assistMax·m·g·h. A gate fades it (0.2 s) to 0 while |ξ − ξ_ref| > assistCutoff or the tilt error > 25°,
   *    and it is 0 once the layer gives up; the layer's own fade scales it out at a hand-over (balance, falls).
   */
  const aF = new Float64Array(3), aT = new Float64Array(3);
  function writeAssist(ctx: BehaviourContext): void {
    const on = params.assistForward + params.assistLateral + params.assistUpright + params.assistLift > 0 && params.assistMax > 0;
    aF[0] = aF[1] = aF[2] = 0; aT[0] = aT[1] = aT[2] = 0;
    if (!on || v.phase === PHASE_LOST) { debug.assistGate = 0; recordAssist(); return; }
    const s = ctx.sensors, mg = M * G, hh = v.h;
    const fx = Math.sin(v.heading), fz = Math.cos(v.heading), lx = fz, lz = -fx;
    const ss = v.phase === PHASE_SWING;
    const ex = ss ? xi[0]! - xiRef[0]! : 0, ez = ss ? xi[1]! - xiRef[1]! : 0;
    // tilt error: tilt vector (lean direction × angle) minus the gait's forward lean
    const tx = s.tilt * s.tiltDirection[0]! - v.lean * fx, tz = s.tilt * s.tiltDirection[2]! - v.lean * fz;
    const te = Math.sqrt(tx * tx + tz * tz);
    const disturbed = Math.sqrt(ex * ex + ez * ez) > params.assistCutoff || te > 25 * Math.PI / 180;
    const gT = disturbed ? 0 : 1, rate = ctx.dt / 0.2;
    debug.assistGate += Math.max(-rate, Math.min(rate, gT - debug.assistGate));
    const g = debug.assistGate;
    if (g <= 0) { recordAssist(); return; }
    const sat = (x: number): number => (x > 1 ? 1 : x < -1 ? -1 : x);
    const eF = ex * fx + ez * fz, eL = ex * lx + ez * lz;
    const kF = -params.assistForward * mg * sat(eF / 0.1), kL = -params.assistLateral * mg * sat(eL / 0.1);
    aF[0] = kF * fx + kL * lx; aF[2] = kF * fz + kL * lz;
    aF[1] = ss ? params.assistLift * mg : 0;
    let fm = Math.sqrt(aF[0]! * aF[0]! + aF[1]! * aF[1]! + aF[2]! * aF[2]!);
    const fCap = params.assistMax * mg;
    if (fm > fCap) { const q = fCap / fm; aF[0]! *= q; aF[1]! *= q; aF[2]! *= q; fm = fCap; }
    if (params.assistUpright > 0 && te > 1e-4) {
      // leaning along u (horizontal unit) rotates up toward u about axis up × u = (u_z, 0, −u_x); correct the opposite way
      const ux = tx / te, uz = tz / te, mag = Math.min(params.assistUpright * mg * hh * Math.min(1, te / 0.2), params.assistMax * mg * hh);
      aT[0] = -mag * uz; aT[2] = mag * ux;
    }
    for (let i = 0; i < 3; i++) { aF[i]! *= g; aT[i]! *= g; }
    if (fm > 0) ctx.out.assists.addForce(pelvis, aF as unknown as [number, number, number]);
    if (aT[0] !== 0 || aT[2] !== 0) ctx.out.assists.addTorque(pelvis, aT as unknown as [number, number, number]);
    recordAssist();
  }
  function recordAssist(): void {
    for (let i = 0; i < 3; i++) { debug.assistF[i] = aF[i]!; debug.assistT[i] = aT[i]!; }
    debug.assistFrac = Math.sqrt(aF[0]! * aF[0]! + aF[1]! * aF[1]! + aF[2]! * aF[2]!) / (M * G);
  }

  function updateDebug(): void {
    debug.phase = v.phase; debug.swingSide = v.phase === PHASE_SWING ? v.sw : -1;
    debug.swingS = v.phase === PHASE_SWING ? v.t / v.swingDur : 0;
    debug.gait = v.gait; debug.heading = v.heading; debug.turnRate = v.headingRate;
    debug.shortfall = v.shortfall; debug.standing = v.standingSent; debug.steps = v.steps;
    debug.swingTime = v.swingDur; debug.dsTime = v.dsDur;
    // stride phase: advance continuously between touchdowns
    debug.stridePhase = v.stridePhase;
  }

  const ctrl: LocomotionController = {
    debug,
    command,
    setReference(ref) { reference = ref ?? proc; },
    onStart(ctx) {
      readState(ctx);
      for (let k = 0; k < 2; k++) {
        planted[3 * k] = footPos[3 * k]!; planted[3 * k + 1] = footPos[3 * k + 1]!; planted[3 * k + 2] = footPos[3 * k + 2]!;
        plantedYaw[k] = footYaw[k]!;
        plantedN[3 * k] = footNrm[3 * k]!; plantedN[3 * k + 1] = footNrm[3 * k + 1]!; plantedN[3 * k + 2] = footNrm[3 * k + 2]!;
      }
      v.heading = ctx.sensors.heading;
      vCmd[0] = vel[0]!; vCmd[1] = vel[2]!;
      v.phase = PHASE_DOUBLE; v.t = 0; v.dsDur = 0.3; v.firstStep = true;
      if (params.warmStart > 0.5) {
        // hand-over down from the tracked gait: already walking, a foot has just landed
        gaitAt(GAIT_WALK, Math.sqrt(vel[0]! * vel[0]! + vel[2]! * vel[2]!), gp);
        v.dsDur = Math.max(0.06, gp.doubleSupport); v.firstStep = false;
        const fx = Math.sin(v.heading), fz = Math.cos(v.heading);
        const dl = (planted[0]! - planted[3]!) * fx + (planted[2]! - planted[5]!) * fz;
        v.sw = params.firstFoot >= 0 ? (params.firstFoot > 0.5 ? 1 : 0) : dl < 0 ? 0 : 1;
        v.lastTd = ctx.time; v.steps = 1;
      }
      v.started = true;
    },
    update(ctx): BehaviourStatus {
      if (!v.started) ctrl.onStart!(ctx);
      ctx.out.minSubsteps = 2;
      ctx.out.minVelocityIterations = 40;
      readState(ctx);
      const s = ctx.sensors;
      const ph = s.pendulumHeight ?? s.comHeight;
      v.h = Math.max(0.4, ph === ph ? ph : 0.9);
      v.omega = Math.sqrt(G / v.h);
      debug.omega = v.omega; debug.h = v.h;
      xi[0] = com[0]! + vel[0]! / v.omega; xi[1] = com[2]! + vel[2]! / v.omega;
      updateCommand(ctx);
      checkGiveUp(ctx);
      if (v.phase !== PHASE_LOST) {
        logic(ctx);
        ensurePlanted();
        if (params.recoverHandOver > 0.5 && v.shortfall > params.recoverDistance && !v.recoverSent) { v.recoverSent = true; recEv.distance = v.shortfall; ctx.emit('recover', recEv); }
      }
      if (v.gaitSent !== v.gait) { v.gaitSent = v.gait; gaitEv.gait = v.gait === GAIT_RUN ? 'run' : 'walk'; ctx.emit('gaitChanged', gaitEv); }
      // stride phase between touchdowns
      if (v.phase === PHASE_SWING || v.phase === PHASE_DOUBLE) {
        const T = Math.max(0.2, v.swingDur + v.dsDur);
        const base = v.sw === 1 ? 0 : 0.5; // after a left touchdown the right foot swings
        const prog = Math.min(1, (ctx.time - v.lastTd) / T) * 0.5;
        v.stridePhase = v.steps === 0 ? 0 : base + prog;
      }
      computeQdes();
      computeSplit();
      writeLegs(ctx);
      writeTones(ctx);
      writeUpper(ctx);
      feedForward(ctx);
      writeAssist(ctx);
      updateDebug();
      return 'running';
    },
  };
  void legLen;
  return ctrl;
}
