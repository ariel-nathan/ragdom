/**
 * Tracked gait (`gaitTrack` layer): the physically simulated body follows a kinematic gait reference (a
 * GaitPoseSource: the procedural walk / jog of proceduralGait.ts, or a host animation) with stiff muscles. This is how
 * active-ragdoll games are publicly described to do locomotion: animation drives the walk, the body stays a simulated body
 * (contacts, hits and pushes act on it), and physics takes over on a disturbance (hand-over to the balancer).
 *
 * Per step:
 *  1. Command: acceleration-limited velocity and rate-limited heading (as the physical walker); the source is steered
 *     with the commanded speed and turn rate and sampled at its own clock (which slows down, at most to 30 %, while a
 *     swing foot the clip has already put down has not reached the ground: time warping, not a pose jump).
 *  2. Reference geometry by forward kinematics of the sampled pose (pelvis at the origin, the clip's pelvis rotation in
 *     the heading frame): sole centres, foot orientations and the whole-body COM. Everything the tracker uses is
 *     RELATIVE to the clip's support foot, so the clip's root motion is never applied: the body moves by its contacts.
 *  3. Feet: each foot follows the clip's contact schedule. A stance foot stays planted where it really landed (slip
 *     re-anchors it); a swing foot goes to  planted support foot + the clip's swing-foot offset from its support foot
 *     + a capture-point correction placeGain·(ξ − ξ_ref) (ramped in over the first half of the swing, capped at
 *     placeLimit; ξ = c + ċ/ω relative to the support foot, ξ_ref the same from the clip's COM and its finite-difference
 *     velocity). Its height is the clip's clearance above the ground the sensors / ray probes report (no ground offset
 *     is assumed). Touchdown on contact late in the swing.
 *  4. Joint targets ("soft keyframe"): stance legs by leg IK from the commanded pelvis (measured horizontal position
 *     led by the stance drive's lag, the clip's pelvis height above the support ground, the clip's pelvis orientation
 *     on the commanded heading) to the planted feet, with the clip's heel rise; the swing leg by IK from the measured
 *     pelvis to the swing target; spine, neck, head and arms straight from the clip.
 *  5. Internal feed-forward torques (momentum-conserving pairs, balance2/dynamics.ts, as the physical walker): the
 *     stance support force F = (m g + height PD)·(1, (c − p)/h) through the stance leg(s) at a centre of pressure that
 *     tracks the capture point (ankle strategy), trunk attitude reacted by the stance hip(s), gravity of the trunk,
 *     neck, head and swing leg.
 *  6. Optional ROOT ASSIST (rootAssistMax, 0 = off): an external force on the pelvis m·k_v·(v_ref − v_COM) and a torque
 *     against trunk tilt error, both capped (|F| ≤ cap·m·g, |τ| ≤ cap·m·g·1 m). Logged every step (debug.assistF,
 *     assistT, assistFrac, assistImpulse); zero once a hand-over or give-up has fired.
 *  7. Hand-over: |v_COM − v_ref| > handOverVelErr for 0.1 s, a one-step horizontal momentum jump > handOverImpulse,
 *     or |ξ − ξ_ref| > handOverCapture → event 'recover' {distance, vx, vz, reason} (the CharacterController starts
 *     bodyBalanceB warm on the moving body: velocity continuity is physical, nothing is reset). Tilt / height / body
 *     contact → 'balanceLost' {reason}.
 *
 * EVENTS: 'footstep' {foot, x, y, z, strength}, 'liftoff' {foot}, 'recover', 'balanceLost'.
 */
import { GRAVITY, STATE_STRIDE } from '../../../core/types.js';
import type { RigInfo } from '../../../rig/types.js';
import type { Behaviour, BehaviourContext, BehaviourStatus } from '../../types.js';
import { TONE_MAX } from '../../types.js';
import type { InferParams } from '../../params.js';
import { createLegIk, footRotation, type LegIk } from '../../ik/leg.js';
import { forwardKinematics } from '../../kinematics.js';
import { createBodyKinematics, createJointTorques } from '../balance2/dynamics.js';
import { createGaitSample, type GaitPoseSource } from './gaitSource.js';
import { createProceduralGait, type ProceduralGait } from './proceduralGait.js';
import type { TRACK_PARAMS } from './trackerParams.js';
import { CMD_FACING, CMD_VX, CMD_VZ } from './controller.js';

export type TrackParams = Readonly<InferParams<typeof TRACK_PARAMS>>;

export const TRACK_LAYER_ID = 'gaitTrack';

const S = STATE_STRIDE;
const G = GRAVITY;
const FOOT_NAMES = ['l', 'r'] as const;
const STANCE_ZETA_HIP = 1.1;
const TORSO_KP = 900, TORSO_KD = 90;
const SOLE_USE = 0.8;
/** Slowest source clock while waiting for a late touchdown, and the longest wait (s). */
const WARP_MIN = 0.3, WARP_MAX_T = 0.2, EARLY_RATE = 1.5;
/** A loaded swing foot counts as landed past this swing progress; swing position feedback gain and cap (m). */
const LOADED_PROG = 0.75, SWING_FB = 0.5, SWING_FB_MAX = 0.05;

export interface TrackDebug {
  /** Support foot (0 left, 1 right), foot states (1 planted, 0 swing). */
  sup: number;
  readonly planted: Uint8Array;
  /** Source phase, source clock rate (1 = real time). */
  phase: number;
  rate: number;
  heading: number;
  turnRate: number;
  /** Commanded (acceleration-limited) speed and the speed the clip is run at (m/s). */
  speedCmd: number;
  clipSpeed: number;
  /** Reference COM velocity (world x, z) and the capture-point error ξ − ξ_ref (heading frame: left, forward). */
  readonly vRef: Float64Array;
  readonly xiErr: Float64Array;
  /** |v_COM − v_ref| (m/s), commanded minus measured pelvis height (m). */
  trackErr: number;
  heightErr: number;
  /** Root assist this step: force (world N), torque (world N·m), |F| / m·g, and its running impulse ∫|F|dt (N·s). */
  readonly assistF: Float64Array;
  readonly assistT: Float64Array;
  assistFrac: number;
  assistImpulse: number;
  steps: number;
  /** '' until a hand-over / give-up: 'velocity' | 'impulse' | 'capture' | 'tilt' | 'low' | 'bodyContact'. */
  handOver: string;
  /** Feed-forward clamp ratio (1 = nothing clamped). */
  ffClamp: number;
  /** Sole targets this step (world, left xyz then right xyz) and the clip's sole positions (heading frame, pelvis at the origin). */
  readonly target: Float64Array;
  readonly soleRef: Float64Array;
}

export interface GaitTracker extends Behaviour {
  readonly debug: TrackDebug;
  /** Written by the host every frame (CMD_VX, CMD_VZ, CMD_FACING of controller.ts; CMD_GAIT ignored). */
  readonly command: Float64Array;
  /** Replace the pose source (null = the built-in procedural gait). */
  setSource(src: GaitPoseSource | null): void;
  /**
   * Warm start from a walking body (call before the first update): the foot that just touched down (0 left, 1 right,
   * -1 unknown: the one behind starts swinging next), the commanded velocity to continue from (world m/s) and heading.
   */
  init(landedFoot: number, vx: number, vz: number, heading: number): void;
}

export function createGaitTracker(params: TrackParams, rig: RigInfo): GaitTracker {
  const J = rig.jointCount, M = rig.totalMass, P_ = rig.partCount;
  const pelvis = rig.pelvis;
  const ik: readonly LegIk[] = [createLegIk(rig, 'l'), createLegIk(rig, 'r')];
  const lumbar = rig.jointIndex('lumbar'), thoracic = rig.jointIndex('thoracic');
  const neck = rig.jointIndex('neck'), head = rig.jointIndex('head');
  const footPart = [rig.footL, rig.footR];
  const stanceChain = [Int32Array.of(ik[0]!.ankleJoint, ik[0]!.kneeJoint, ik[0]!.hipJoint), Int32Array.of(ik[1]!.ankleJoint, ik[1]!.kneeJoint, ik[1]!.hipJoint)];
  const upper = rig.jointsIn(['spine', 'neck', 'head', 'arm_l', 'arm_r']);
  const armJ = rig.jointsIn(['arm_l', 'arm_r']);
  const kin = createBodyKinematics(rig);
  const tq = createJointTorques(rig);
  const tqLimit = new Float64Array(J);
  const fshape = rig.def.parts[rig.footL]!.shape;
  const footHZ = fshape.kind === 'box' ? fshape.halfExtents[2] : 0.13;
  const footHX = fshape.kind === 'box' ? fshape.halfExtents[0] : 0.045;
  const footHY = fshape.kind === 'box' ? fshape.halfExtents[1] : 0.03;
  const restSoleY = rig.partRestPosition[3 * rig.footL + 1]! - footHY;
  const standPelvisH = rig.partRestPosition[3 * pelvis + 1]! - restSoleY;
  const hipI = rig.jointChainInertia[ik[0]!.hipJoint]!, hipK = rig.jointStiffness[ik[0]!.hipJoint]!;

  const proc: ProceduralGait = createProceduralGait(rig);
  let source: GaitPoseSource = proc;
  const smp = createGaitSample(rig);
  const fk = new Float64Array(P_ * 7);
  const origin = new Float64Array(3);

  // ---- state (doubles in typed arrays: no boxing) -----------------------------------------------------------
  // s: 0 tS (source clock), 1 heading, 2 headingRate, 3 lateT, 4 velErrT, 5 swingDurEst, 6 omega, 7 started, 8 lost/recover sent,
  //    9 swingStartT[0], 10 swingStartT[1], 11 refLoT[0], 12 refLoT[1], 13 initFoot, 14 initVx, 15 initVz, 16 initHeading, 17 inited, 18 waitT,
  //    19 body speed along the heading (filtered over ~a step), 20 clip speed
  const s = new Float64Array(28);
  s[5] = 0.4; s[13] = -1;
  const command = Float64Array.of(0, 0, Number.NaN, -1);
  const vCmd = new Float64Array(2);
  const fstate = Uint8Array.of(1, 1);
  const rcPrev = Float64Array.of(1, 1);
  const pendingLift = new Uint8Array(2);
  const liftP = new Float64Array(4), hold = new Float64Array(4).fill(Number.NaN);
  const scuff = new Float64Array(2), sensorsLoad = new Float64Array(2);
  let sup = 0, rf = 0;
  const P = new Float64Array(3), Q = new Float64Array(4), Qdes = Float64Array.of(0, 0, 0, 1), Qyaw = Float64Array.of(0, 0, 0, 1);
  const pelVel = new Float64Array(3), com = new Float64Array(3), vel = new Float64Array(3), velPrev = new Float64Array(3);
  const footPos = new Float64Array(6), footNrm = new Float64Array(6), groundH = new Float64Array(2);
  const contact = new Uint8Array(2);
  const planted = new Float64Array(6), plantedYaw = new Float64Array(2);
  // reference (heading frame): soles, foot forward / up vectors, COM; previous COM-minus-sole and swing offsets
  const soleRef = new Float64Array(6), fwdRef = new Float64Array(6), upRef = new Float64Array(6), comRef = new Float64Array(3);
  const prevC = new Float64Array(4), prevD = new Float64Array(4);
  let prevOk = false;
  const vcRef = new Float64Array(2), xiErr = new Float64Array(2), vRefW = new Float64Array(2);
  const target = new Float64Array(6), pelvisCmd = new Float64Array(3), pSw = new Float64Array(3);
  const sole = new Float64Array(3), nrm = new Float64Array(3), fwd = new Float64Array(3), mat = new Float64Array(9), footQ = new Float64Array(4), kneeDir = new Float64Array(3);
  const tmpV = new Float64Array(3);
  const wsplit = new Float64Array(2);
  const rayO: [number, number, number] = [0, 0, 0];
  const rayD: [number, number, number] = [0, -1, 0];
  const hit = { body: -1, userData: -1, distance: 0, point: [0, 0, 0] as [number, number, number], normal: [0, 1, 0] as [number, number, number] };
  const hitN = new Float64Array(6);
  const stepEv = { foot: 'l' as string, x: 0.5, y: 0.5, z: 0.5, strength: 0.5 };
  const liftEv = { foot: 'l' as string };
  const lostEv = { reason: '' as string };
  const recEv = { distance: 0.5, vx: 0.5, vz: 0.5, reason: '' as string };
  const aF = new Float64Array(3), aT = new Float64Array(3);

  const debug: TrackDebug = {
    sup: 0, planted: fstate, phase: 0.5, rate: 1.5, heading: 0.5, turnRate: 0.5, speedCmd: 0.5, vRef: vRefW, xiErr,
    clipSpeed: 0.5, trackErr: 0.5, heightErr: 0.5, assistF: aF, assistT: aT, assistFrac: 0.5, assistImpulse: 0.5, steps: 0, handOver: '', ffClamp: 1.5, target, soleRef,
  };
  debug.phase = 0; debug.rate = 1; debug.heading = 0; debug.turnRate = 0; debug.speedCmd = 0; debug.trackErr = 0; debug.heightErr = 0;
  debug.assistFrac = 0; debug.assistImpulse = 0; debug.ffClamp = 1;

  function smooth01(x: number): number { const t = x < 0 ? 0 : x > 1 ? 1 : x; return t * t * (3 - 2 * t); }
  function minJerk01(x: number): number { const t = x < 0 ? 0 : x > 1 ? 1 : x; return t * t * t * (10 + t * (-15 + 6 * t)); }
  function wrapPi(a: number): number { return a - 2 * Math.PI * Math.floor((a + Math.PI) / (2 * Math.PI)); }

  function readState(ctx: BehaviourContext): void {
    const sn = ctx.sensors, st = sn.states, po = pelvis * S;
    P[0] = st[po]!; P[1] = st[po + 1]!; P[2] = st[po + 2]!;
    Q[0] = st[po + 3]!; Q[1] = st[po + 4]!; Q[2] = st[po + 5]!; Q[3] = st[po + 6]!;
    pelVel[0] = st[po + 7]!; pelVel[1] = st[po + 8]!; pelVel[2] = st[po + 9]!;
    com[0] = sn.com[0]!; com[1] = sn.com[1]!; com[2] = sn.com[2]!;
    vel[0] = sn.comVel[0]!; vel[1] = sn.comVel[1]!; vel[2] = sn.comVel[2]!;
    for (let k = 0; k < 2; k++) {
      const f = k === 0 ? sn.footL : sn.footR;
      footPos[3 * k] = f.position[0]!; footPos[3 * k + 1] = f.position[1]!; footPos[3 * k + 2] = f.position[2]!;
      contact[k] = f.contact ? 1 : 0; sensorsLoad[k] = f.contact ? f.load : 0;
      const gh = f.groundHeight;
      groundH[k] = gh === gh ? gh : footPos[3 * k + 1]! - f.clearance;
      if (f.contact) { footNrm[3 * k] = f.groundNormal[0]!; footNrm[3 * k + 1] = f.groundNormal[1]!; footNrm[3 * k + 2] = f.groundNormal[2]!; }
      else { footNrm[3 * k] = 0; footNrm[3 * k + 1] = 1; footNrm[3 * k + 2] = 0; }
    }
    kin.update(st);
  }

  /** Ground height below (x, z) (NaN if none); normal into hitN[o..o+2]. */
  function probe(ctx: BehaviourContext, x: number, z: number, fromY: number, o: number): number {
    rayO[0] = x; rayO[1] = fromY; rayO[2] = z;
    if (!ctx.world.raycast(rayO, rayD, 3, hit)) { hitN[o] = 0; hitN[o + 1] = 1; hitN[o + 2] = 0; return Number.NaN; }
    hitN[o] = hit.normal[0]; hitN[o + 1] = hit.normal[1]; hitN[o + 2] = hit.normal[2];
    if (hitN[o + 1]! < 0.7) { hitN[o] = 0; hitN[o + 1] = 1; hitN[o + 2] = 0; }
    return hit.point[1];
  }

  function updateCommand(dt: number): void {
    let cx = command[CMD_VX]!, cz = command[CMD_VZ]!;
    if (!(cx === cx)) cx = 0;
    if (!(cz === cz)) cz = 0;
    const dx = cx - vCmd[0]!, dz = cz - vCmd[1]!, dl = Math.sqrt(dx * dx + dz * dz);
    const cur = Math.sqrt(vCmd[0]! * vCmd[0]! + vCmd[1]! * vCmd[1]!), want = Math.sqrt(cx * cx + cz * cz);
    const lim = (want >= cur ? params.maxAccel : params.maxDecel) * dt;
    if (dl > lim) { vCmd[0] = vCmd[0]! + dx * lim / dl; vCmd[1] = vCmd[1]! + dz * lim / dl; } else { vCmd[0] = cx; vCmd[1] = cz; }
    const f = command[CMD_FACING]!;
    let h = s[1]!;
    if (f === f) h = f; else if (want > 0.15) h = Math.atan2(cx, cz);
    const e = wrapPi(h - s[1]!), rl = params.turnRate * dt;
    const d = e > rl ? rl : e < -rl ? -rl : e;
    s[1] = wrapPi(s[1]! + d); s[2] = d / dt;
  }

  /** Reference geometry from the sampled pose (heading frame, pelvis at the origin). */
  function refGeometry(): void {
    forwardKinematics(rig, smp.pose, origin, smp.pelvisRotation, fk, 7);
    let cx = 0, cy = 0, cz = 0;
    for (let p = 0; p < P_; p++) { const m = rig.partMass[p]!; cx += m * fk[7 * p]!; cy += m * fk[7 * p + 1]!; cz += m * fk[7 * p + 2]!; }
    comRef[0] = cx / M; comRef[1] = cy / M; comRef[2] = cz / M;
    for (let k = 0; k < 2; k++) {
      const b = 7 * footPart[k]!;
      const x = fk[b + 3]!, y = fk[b + 4]!, z = fk[b + 5]!, w = fk[b + 6]!;
      // body axes of the foot: down (sole), forward (+Z), up (+Y)
      rot(x, y, z, w, 0, -footHY, 0, tmpV);
      soleRef[3 * k] = fk[b]! + tmpV[0]!; soleRef[3 * k + 1] = fk[b + 1]! + tmpV[1]!; soleRef[3 * k + 2] = fk[b + 2]! + tmpV[2]!;
      rot(x, y, z, w, 0, 0, 1, tmpV); fwdRef[3 * k] = tmpV[0]!; fwdRef[3 * k + 1] = tmpV[1]!; fwdRef[3 * k + 2] = tmpV[2]!;
      rot(x, y, z, w, 0, 1, 0, tmpV); upRef[3 * k] = tmpV[0]!; upRef[3 * k + 1] = tmpV[1]!; upRef[3 * k + 2] = tmpV[2]!;
    }
  }

  /** Lowest point of the reference foot k below its sole centre (the heel or toe of a pitched foot). */
  function refLowY(k: number): number { return soleRef[3 * k + 1]! - footHZ * Math.abs(fwdRef[3 * k + 1]!); }

  /** World rotation of the reference foot k on the commanded heading, tilted to the ground normal (nx, ny, nz), into footQ. */
  function footRotFromRef(k: number, nx: number, ny: number, nz: number, yawC: number, yawS: number): void {
    // heading frame → world: x' = x cos h + z sin h, z' = −x sin h + z cos h
    const ux = upRef[3 * k]!, uy = upRef[3 * k + 1]!, uz = upRef[3 * k + 2]!, fx = fwdRef[3 * k]!, fy = fwdRef[3 * k + 1]!, fz = fwdRef[3 * k + 2]!;
    nrm[0] = ux * yawC + uz * yawS + nx; nrm[1] = uy + ny - 1; nrm[2] = -ux * yawS + uz * yawC + nz;
    fwd[0] = fx * yawC + fz * yawS; fwd[1] = fy; fwd[2] = -fx * yawS + fz * yawC;
    footRotation(nrm, 0, fwd, 0, mat, footQ, 0);
  }

  function touchdown(ctx: BehaviourContext, k: number): void {
    fstate[k] = 1;
    planted[3 * k] = footPos[3 * k]!; planted[3 * k + 1] = footPos[3 * k + 1]!; planted[3 * k + 2] = footPos[3 * k + 2]!;
    plantedYaw[k] = s[1]!;
    sup = k;
    const f = k === 0 ? ctx.sensors.footL : ctx.sensors.footR;
    stepEv.foot = FOOT_NAMES[k]!; stepEv.x = footPos[3 * k]!; stepEv.y = footPos[3 * k + 1]!; stepEv.z = footPos[3 * k + 2]!;
    stepEv.strength = Math.min(1, Math.max(0.05, 0.25 * Math.max(0, -f.velocity[1]!) + 0.15 * Math.sqrt(vel[0]! * vel[0]! + vel[2]! * vel[2]!)));
    ctx.emit('footstep', stepEv);
    debug.steps++;
    s[3] = 0;
  }

  function logic(ctx: BehaviourContext): void {
    const rc = smp.contact;
    let late = false, early = false;
    for (let k = 0; k < 2; k++) {
      const o = 1 - k;
      const r = rc[k]! > 0.5 ? 1 : 0, rp = rcPrev[k]! > 0.5 ? 1 : 0;
      if (r === 0 && rp === 1) { s[11 + k] = s[0]!; pendingLift[k] = 1; } // the clip lifts this foot
      if (r === 1 && rp === 0) { const d = s[0]! - s[11 + k]!; if (d > 0.1 && d < 1.5) s[5] = d; pendingLift[k] = 0; { const st = s[0]! - s[22 - k]!; if (st > 0.2 && st < 1.2) s[24] = s[24]! + (st - s[24]!) * 0.5; } s[21 + k] = s[0]!; } // clip touchdown
      if (fstate[k] === 1) {
        if (pendingLift[k] === 1) {
          // lift off when the clip does, unless the other foot is still in the air in a gait without flight
          const flightGait = rc[o]! < 0.5;
          // waited long enough: the other foot, if it touches the ground anywhere, lands where it is
          if (fstate[o] === 0 && !flightGait && s[18]! > WARP_MAX_T && contact[o] === 1) { touchdown(ctx, o); scuff[o] = 0; }
          if (fstate[o] === 1 || flightGait || (s[18]! > WARP_MAX_T && contact[o] === 1)) {
            fstate[k] = 0; pendingLift[k] = 0; s[9 + k] = s[0]!; s[18] = 0;
            liftP[2 * k] = footPos[3 * k]!; liftP[2 * k + 1] = footPos[3 * k + 2]!; hold[2 * k] = Number.NaN;
            liftEv.foot = FOOT_NAMES[k]!; ctx.emit('liftoff', liftEv);
            if (fstate[o] === 1) sup = o;
          } else { late = true; s[18] = s[18]! + ctx.dt; }
        } else {
          if (r === 0) early = true; // landed before the clip puts it down
          if (contact[k] === 1) {
            // a planted foot that slipped is re-anchored where it is
            const dx = footPos[3 * k]! - planted[3 * k]!, dz = footPos[3 * k + 2]! - planted[3 * k + 2]!;
            if (dx * dx + dz * dz > 0.02 * 0.02) { planted[3 * k] = footPos[3 * k]!; planted[3 * k + 2] = footPos[3 * k + 2]!; }
            planted[3 * k + 1] = footPos[3 * k + 1]!;
          }
        }
      } else {
        const prog = (s[0]! - s[9 + k]!) / Math.max(0.1, s[5]!);
        // a contact counts as the landing near the swing target (last step's) or late in the swing; earlier it is a scuff
        const ex = footPos[3 * k]! - target[3 * k]!, ez = footPos[3 * k + 2]! - target[3 * k + 2]!;
        const near = ex * ex + ez * ez < 0.12 * 0.12;
        const loaded = sensorsLoad[k]! > 0.5;
        if (contact[k] === 1 && ((near && (prog > 0.5 || r === 1)) || (loaded && prog > LOADED_PROG) || prog > 1.1)) { touchdown(ctx, k); scuff[k] = 0; }
        else {
          if (contact[k] === 1) scuff[k] = Math.min(1, scuff[k]! + ctx.dt / 0.1);
          else scuff[k] = Math.max(0, scuff[k]! - ctx.dt / 0.2);
          if (r === 1) { late = true; s[3] = s[3]! + ctx.dt; }
        }
      }
      rcPrev[k] = rc[k]!;
    }
    // time warp: hold the clip back (to WARP_MIN) while a foot it has put down is still in the air; run it faster
    // (EARLY_RATE) while a foot that landed early waits for the clip's touchdown
    if (late && s[3]! < WARP_MAX_T && s[18]! < WARP_MAX_T) debug.rate = WARP_MIN; else if (early) debug.rate = EARLY_RATE; else debug.rate = 1;
    if (!late) s[3] = 0;
  }

  function checkGiveUp(ctx: BehaviourContext): boolean {
    const sn = ctx.sensors;
    let reason = '';
    const gy = Math.min(groundH[0]!, groundH[1]!);
    if (sn.tilt > params.giveUpTilt * Math.PI / 180) reason = 'tilt';
    else if (P[1]! - gy < params.giveUpHeight * standPelvisH) reason = 'low';
    else if (sn.nonFootContact) reason = 'bodyContact';
    if (reason === '') return false;
    s[8] = 1; debug.handOver = reason;
    lostEv.reason = reason;
    ctx.emit('balanceLost', lostEv);
    return true;
  }

  /**
   * DCM foothold for swing foot k over stance foot o (as the physical walker, controller.ts planTarget): nominal
   * p1 = p0 + L·d + side·W·l with L = v_clip·T_step, W the clip's step width; periodic offsets b = L/(e^{ωT}−1),
   * b_y = W/(1+e^{ωT}); ξ_ref(τ) = p0 + (ξ_end − p0)·e^{−ωτ}; the stance CoP law p = p0 + g·(ξ − ξ_ref) (sole-clamped)
   * integrated to touchdown predicts ξ_td; the foothold moves by the miss ξ_td − ξ_end. Frozen late in the swing.
   * Also sets xiErr (heading frame) to ξ − ξ_ref for the stance CoP law (feedForward).
   */
  function dcmFoothold(ctx: BehaviourContext, k: number, prog: number, fx: number, fz: number, lx: number, lz: number): void {
    const o = 1 - k, om = s[6]!;
    const px = planted[3 * o]!, pz = planted[3 * o + 2]!;
    const T = Math.max(0.3, s[24]!);
    const tau = Math.max(0, 1 - prog) * Math.max(0.1, s[5]!);
    const L = s[20]! * T;
    const W = Math.max(params.minWidth, Math.abs(soleRef[0]! - soleRef[3]!));
    const side = k === 0 ? 1 : -1;
    const eT = Math.exp(om * T), b = L / (eT - 1), by = W / (1 + eT);
    const nx = px + L * fx + side * W * lx, nz = pz + L * fz + side * W * lz;
    const endX = nx + b * fx - side * by * lx, endZ = nz + b * fz - side * by * lz;
    const xiX = com[0]! + vel[0]! / om, xiZ = com[2]! + vel[2]! / om;
    const er = Math.exp(-om * tau);
    const rX = px + (endX - px) * er, rZ = pz + (endZ - pz) * er;
    const exl = (xiX - rX) * lx + (xiZ - rZ) * lz, exf = (xiX - rX) * fx + (xiZ - rZ) * fz;
    xiErr[0] = exl; xiErr[1] = exf;
    // closed-loop prediction (8 sub-steps)
    const gk = 1 + params.copGain / om, am = footHZ * SOLE_USE, lm = footHX * SOLE_USE;
    let sx = xiX, sz = xiZ;
    const n = 8, hh = tau / n, g = Math.exp(om * hh);
    for (let i = 0; i < n; i++) {
      const e2 = Math.exp(-om * (tau - i * hh));
      const qx = px + (endX - px) * e2, qz = pz + (endZ - pz) * e2;
      let a = gk * ((sx - qx) * fx + (sz - qz) * fz), l = gk * ((sx - qx) * lx + (sz - qz) * lz);
      a = a > am ? am : a < -am ? -am : a; l = l > lm ? lm : l < -lm ? -lm : l;
      const cx = px + a * fx + l * lx, cz = pz + a * fz + l * lz;
      sx = cx + (sx - cx) * g; sz = cz + (sz - cz) * g;
    }
    let x = nx + (sx - endX) * params.placeGain, z = nz + (sz - endZ) * params.placeGain;
    let rf2 = (x - px) * fx + (z - pz) * fz, rl = ((x - px) * lx + (z - pz) * lz) * side;
    if (rl < params.minWidth) rl = params.minWidth; else if (rl > 0.45) rl = 0.45;
    if (rf2 > 1.1) rf2 = 1.1; else if (rf2 < -0.45) rf2 = -0.45;
    x = px + rf2 * fx + side * rl * lx; z = pz + rf2 * fz + side * rl * lz;
    if (prog <= 0.8 || !(hold[2 * k]! === hold[2 * k]!)) {
      const mx = x - hold[2 * k]!, mz = z - hold[2 * k + 1]!, ml = Math.sqrt(mx * mx + mz * mz), lim = 3 * ctx.dt;
      if (!(ml === ml) || prog < 0.02) { hold[2 * k] = x; hold[2 * k + 1] = z; }
      else if (ml > lim) { hold[2 * k] = hold[2 * k]! + mx * lim / ml; hold[2 * k + 1] = hold[2 * k + 1]! + mz * lim / ml; }
      else { hold[2 * k] = x; hold[2 * k + 1] = z; }
    }
  }

  function writeOutputs(ctx: BehaviourContext): void {
    const out = ctx.out, dt = ctx.dt;
    const h = s[1]!, yawC = Math.cos(h), yawS = Math.sin(h);
    const fx = yawS, fz = yawC, lx = yawC, lz = -yawS;
    const dtS = dt * debug.rate;
    // ---- reference frame foot: planted in the body AND down in the clip (the one the clip put down last); kept while
    // none is (flight, a late or early landing), so the clip and the body are always compared over the same foot ----
    const ok0 = fstate[0] === 1 && smp.contact[0]! > 0.5, ok1 = fstate[1] === 1 && smp.contact[1]! > 0.5;
    const consistent = ok0 || ok1;
    const rfPrev = rf;
    if (ok0 && ok1) rf = s[21]! >= s[22]! ? 0 : 1; else if (ok0) rf = 0; else if (ok1) rf = 1;
    const rfSame = rf === rfPrev;
    // ---- reference relative to the support foot ----
    const csx = comRef[0]! - soleRef[3 * rf]!, csz = comRef[2]! - soleRef[3 * rf + 2]!;
    if (!consistent || !prevOk || !(dtS > 1e-6)) { vcRef[0] = smp.rootVelocity[0]!; vcRef[1] = smp.rootVelocity[2]!; }
    // the clip's body velocity over its support foot: the pelvis (origin) relative to the sole, differenced (the COM
    // itself would carry the swing leg's motion relative to the pelvis, ±0.5 m/s in this frame)
    else { vcRef[0] = -(prevC[2 * rf]! + soleRef[3 * rf]!) / dtS; vcRef[1] = -(prevC[2 * rf + 1]! + soleRef[3 * rf + 2]!) / dtS; }
    const refGround = refLowY(rf);
    // ---- measured, relative to the planted support foot, heading frame ----
    const om = s[6]!;
    const rx = com[0]! - planted[3 * rf]!, rz = com[2]! - planted[3 * rf + 2]!;
    const xl = rx * lx + rz * lz, xf = rx * fx + rz * fz;
    const vl = vel[0]! * lx + vel[2]! * lz, vf = vel[0]! * fx + vel[2]! * fz;
    xiErr[0] = xl + vl / om - (csx + vcRef[0]! / om);
    xiErr[1] = xf + vf / om - (csz + vcRef[1]! / om);
    vRefW[0] = vcRef[0]! * lx + vcRef[1]! * fx; vRefW[1] = vcRef[0]! * lz + vcRef[1]! * fz;
    debug.trackErr = Math.sqrt((vel[0]! - vRefW[0]!) ** 2 + (vel[2]! - vRefW[1]!) ** 2);
    // ---- commanded pelvis ----
    const gSup = groundH[rf]! === groundH[rf]! ? groundH[rf]! : planted[3 * rf + 1]!;
    const kS = hipK * Math.min(params.legStiffness, TONE_MAX);
    const lead = 2 * STANCE_ZETA_HIP * Math.sqrt(hipI / kS);
    pelvisCmd[0] = P[0]! + pelVel[0]! * lead; pelvisCmd[2] = P[2]! + pelVel[2]! * lead;
    const hd = gSup - refGround;
    pelvisCmd[1] = Math.min(Math.max(hd, P[1]! - 0.04), P[1]! + 0.03);
    debug.heightErr = hd - P[1]!;
    Qyaw[0] = 0; Qyaw[1] = Math.sin(0.5 * h); Qyaw[2] = 0; Qyaw[3] = Math.cos(0.5 * h);
    mulQ(Qyaw, smp.pelvisRotation, Qdes);
    // ---- legs ----
    for (let k = 0; k < 2; k++) {
      const dx0 = soleRef[3 * k]! - soleRef[3 * rf]!, dz0 = soleRef[3 * k + 2]! - soleRef[3 * rf + 2]!;
      if (fstate[k] === 1) {
        sole[0] = planted[3 * k]!; sole[1] = planted[3 * k + 1]!; sole[2] = planted[3 * k + 2]!;
        if (contact[k] === 0) sole[1] = sole[1]! - 0.015;
        let nx = 0, ny = 1, nz = 0;
        if (contact[k] === 1) { nx = footNrm[3 * k]!; ny = footNrm[3 * k + 1]!; nz = footNrm[3 * k + 2]!; }
        // the clip's heel rise: pivot on the toe (sole centre up and forward by the pitch)
        const pitch = fwdRef[3 * k + 1]!;
        if (pitch < -0.02) {
          const sp = -pitch, cp = Math.sqrt(1 - sp * sp), pfx = Math.sin(plantedYaw[k]!), pfz = Math.cos(plantedYaw[k]!);
          sole[0] = sole[0]! + pfx * footHZ * (1 - cp); sole[2] = sole[2]! + pfz * footHZ * (1 - cp); sole[1] = sole[1]! + footHZ * sp;
        }
        footRotFromRef(k, nx, ny, nz, Math.cos(plantedYaw[k]!), Math.sin(plantedYaw[k]!));
        kneeDir[0] = Math.sin(plantedYaw[k]!); kneeDir[1] = 0; kneeDir[2] = Math.cos(plantedYaw[k]!);
        ik[k]!.solve(pelvisCmd, 0, Qdes, 0, sole, 0, footQ, 0, kneeDir, 0, out.pose);
        target[3 * k] = sole[0]!; target[3 * k + 1] = sole[1]!; target[3 * k + 2] = sole[2]!;
      } else {
        // swing: the clip's offset from the support foot (led by swingLead) + the capture-point correction
        const vdx = prevOk && rfSame && dtS > 1e-6 ? (dx0 - prevD[2 * k]!) / dtS : 0, vdz = prevOk && rfSame && dtS > 1e-6 ? (dz0 - prevD[2 * k + 1]!) / dtS : 0;
        const prog = (s[0]! - s[9 + k]!) / Math.max(0.1, s[5]!);
        const gr = smooth01(prog / 0.5);
        let cl = params.placeGain * xiErr[0]! * gr, cf = params.placeGain * xiErr[1]! * gr;
        const cm = Math.sqrt(cl * cl + cf * cf);
        if (cm > params.placeLimit) { cl *= params.placeLimit / cm; cf *= params.placeLimit / cm; }
        let tl = dx0 + vdx * params.swingLead + cl, tf = dz0 + vdz * params.swingLead + cf;
        const side = k === 0 ? 1 : -1;
        if (tl * side < params.minWidth) tl = side * params.minWidth;
        if (tl * side > 0.5) tl = side * 0.5;
        if (tf > 1.4) tf = 1.4; else if (tf < -1.2) tf = -1.2;
        let wx = planted[3 * rf]! + tl * lx + tf * fx, wz = planted[3 * rf + 2]! + tl * lz + tf * fz;
        if (params.placement > 0.5 && fstate[1 - k] === 1) {
          dcmFoothold(ctx, k, prog, fx, fz, lx, lz);
          const m = minJerk01((prog - 0.05) / 0.8);
          wx = liftP[2 * k]! + (hold[2 * k]! - liftP[2 * k]!) * m; wz = liftP[2 * k + 1]! + (hold[2 * k + 1]! - liftP[2 * k + 1]!) * m;
        }
        let gy = probe(ctx, wx, wz, Math.max(P[1]!, footPos[3 * k + 1]! + 0.5), 3 * k);
        if (!(gy === gy)) gy = gSup;
        let clr = soleRef[3 * k + 1]! - refGround;
        if (smp.contact[k]! > 0.5) clr = Math.min(clr, 0) - Math.min(0.03, s[3]! * 0.2); // late: reach down
        clr += 0.04 * scuff[k]! + params.swingClearance * Math.sin(Math.PI * Math.min(1, Math.max(0, prog))); // extra clearance; a scuffing foot lifts
        target[3 * k] = wx; target[3 * k + 1] = gy + clr; target[3 * k + 2] = wz;
        sole[0] = wx; sole[1] = gy + clr; sole[2] = wz;
        // position feedback on the swing foot (the drives alone lag), at most 5 cm
        let ex = sole[0]! - footPos[3 * k]!, ey = sole[1]! - footPos[3 * k + 1]!, ez = sole[2]! - footPos[3 * k + 2]!;
        const el = Math.sqrt(ex * ex + ey * ey + ez * ez);
        if (el > SWING_FB_MAX) { ex *= SWING_FB_MAX / el; ey *= SWING_FB_MAX / el; ez *= SWING_FB_MAX / el; }
        if (prog < 0.9) { sole[0] = sole[0]! + SWING_FB * ex; sole[1] = sole[1]! + SWING_FB * ey; sole[2] = sole[2]! + SWING_FB * ez; }
        const nb = smooth01((prog - 0.5) / 0.4);
        footRotFromRef(k, hitN[3 * k]! * nb, 1 - nb + hitN[3 * k + 1]! * nb, hitN[3 * k + 2]! * nb, yawC, yawS);
        kneeDir[0] = fx; kneeDir[1] = 0; kneeDir[2] = fz;
        pSw[0] = P[0]! + pelVel[0]! * 0.04; pSw[1] = P[1]!; pSw[2] = P[2]! + pelVel[2]! * 0.04;
        ik[k]!.solve(pSw, 0, Q, 0, sole, 0, footQ, 0, kneeDir, 0, out.pose);
      }
      out.poseWeight[ik[k]!.hipJoint] = 1; out.poseWeight[ik[k]!.kneeJoint] = 1; out.poseWeight[ik[k]!.ankleJoint] = 1;
      prevD[2 * k] = dx0; prevD[2 * k + 1] = dz0;
      prevC[2 * k] = -soleRef[3 * k]!; prevC[2 * k + 1] = -soleRef[3 * k + 2]!;
    }
    prevOk = true;
    // ---- upper body straight from the clip ----
    for (let i = 0; i < upper.length; i++) {
      const j = upper[i]!, w = smp.weight[j]!;
      if (!(w > 0)) continue;
      const o = 4 * j;
      out.pose[o] = smp.pose[o]!; out.pose[o + 1] = smp.pose[o + 1]!; out.pose[o + 2] = smp.pose[o + 2]!; out.pose[o + 3] = smp.pose[o + 3]!;
      out.poseWeight[j] = w > 1 ? 1 : w;
    }
    // ---- tones ----
    for (let k = 0; k < 2; k++) {
      const g = ik[k]!, hip = g.hipJoint, knee = g.kneeJoint, ankle = g.ankleJoint;
      if (fstate[k] === 0) {
        const t = Math.min(params.swingStiffness, TONE_MAX);
        out.tone[hip] = t; out.tone[knee] = t * 0.9; out.tone[ankle] = t * 0.6;
        out.dampingRatio[hip] = 0.9; out.dampingRatio[knee] = 0.9; out.dampingRatio[ankle] = 1;
      } else {
        const t = Math.min(params.legStiffness, TONE_MAX);
        const single = fstate[1 - k] === 0;
        out.tone[hip] = t; out.tone[knee] = t; out.tone[ankle] = t * (single ? params.stanceAnkleTone : 0.8);
        const pl = contact[k] === 1 ? 1 : 0;
        out.dampingRatio[hip] = 1 + (STANCE_ZETA_HIP - 1) * pl; out.dampingRatio[knee] = 1 + 0.5 * pl; out.dampingRatio[ankle] = 1 + pl;
      }
      out.toneWeight[hip] = 1; out.toneWeight[knee] = 1; out.toneWeight[ankle] = 1;
      out.torqueScale[hip] = params.legStrength; out.torqueScale[knee] = params.legStrength; out.torqueScale[ankle] = params.legStrength;
    }
    const tt = Math.min(params.trunkStiffness, TONE_MAX);
    out.tone[lumbar] = tt; out.tone[thoracic] = tt; out.toneWeight[lumbar] = 1; out.toneWeight[thoracic] = 1;
    out.dampingRatio[lumbar] = 1.4; out.dampingRatio[thoracic] = 1.4;
    for (let i = 0; i < armJ.length; i++) { const j = armJ[i]!; out.tone[j] = params.armTone; out.toneWeight[j] = 1; out.dampingRatio[j] = 1.1; }
    out.tone[neck] = Math.max(params.armTone, 0.8); out.toneWeight[neck] = 1; out.dampingRatio[neck] = 1.2;
    out.tone[head] = Math.max(params.armTone, 0.8); out.toneWeight[head] = 1; out.dampingRatio[head] = 1.2;
    feedForward(ctx, hd);
  }

  function feedForward(ctx: BehaviourContext, hd: number): void {
    tq.clear();
    const ff = params.feedForward;
    if (!(ff > 0)) { debug.ffClamp = 1; return; }
    const sn = ctx.sensors;
    const gy = groundH[rf]! === groundH[rf]! ? groundH[rf]! : planted[3 * rf + 1]!;
    const hgt = Math.max(0.3, com[1]! - gy);
    // stance feet carrying load and their share (lever rule along the line between the soles)
    let wl = fstate[0] === 1 && contact[0] === 1 ? 1 : 0, wr = fstate[1] === 1 && contact[1] === 1 ? 1 : 0;
    if (wl > 0 && wr > 0) {
      const ax = footPos[3]! - footPos[0]!, az = footPos[5]! - footPos[2]!, l2 = ax * ax + az * az;
      const a = l2 > 1e-4 ? Math.min(0.98, Math.max(0.02, ((com[0]! - footPos[0]!) * ax + (com[2]! - footPos[2]!) * az) / l2)) : 0.5;
      wl = 1 - a; wr = a;
    }
    wsplit[0] = wl; wsplit[1] = wr;
    const ws = wl + wr;
    if (ws > 1e-3) {
      const dF = ff * (12000 * Math.min(Math.max(hd - P[1]!, -0.05), 0.05) - 1500 * pelVel[1]!);
      const fyT = M * G * ff + dF;
      const h = s[1]!, fx = Math.sin(h), fz = Math.cos(h), lx = fz, lz = -fx;
      const gk = 1 + params.copGain / s[6]!;
      for (let k = 0; k < 2; k++) {
        const w = (k === 0 ? wl : wr) / ws;
        if (w < 1e-3) continue;
        let px = footPos[3 * k]!, pz = footPos[3 * k + 2]!;
        if (ws === 1 || w > 0.97) {
          // single support: the centre of pressure tracks the capture-point error (ankle strategy), within the sole
          let a = gk * xiErr[1]!, l = gk * xiErr[0]!;
          const am = footHZ * SOLE_USE, lm = footHX * SOLE_USE;
          a = a > am ? am : a < -am ? -am : a; l = l > lm ? lm : l < -lm ? -lm : l;
          px += a * fx + l * lx; pz += a * fz + l * lz;
        }
        const fy = w * fyT;
        tq.arg[0] = px; tq.arg[1] = com[1]! - hgt; tq.arg[2] = pz;
        tq.arg[3] = fy * (com[0]! - px) / hgt; tq.arg[4] = fy; tq.arg[5] = fy * (com[2]! - pz) / hgt;
        tq.addForceArg(kin, stanceChain[k]!, -1);
      }
      // trunk attitude through the stance hip(s): rotation vector of Qdes·conj(Q)
      const ax = Qdes[0]!, ay = Qdes[1]!, az = Qdes[2]!, aw = Qdes[3]!;
      const bx = -Q[0]!, by = -Q[1]!, bz = -Q[2]!, bw = Q[3]!;
      let ex = aw * bx + ax * bw + ay * bz - az * by, ey = aw * by - ax * bz + ay * bw + az * bx, ez = aw * bz + ax * by - ay * bx + az * bw;
      const ew = aw * bw - ax * bx - ay * by - az * bz, sg = ew < 0 ? -2 : 2;
      ex *= sg; ey *= sg; ez *= sg;
      const st = sn.states, po = pelvis * S, kp = TORSO_KP * ff, kd = TORSO_KD * ff;
      const tx = kp * ex - kd * st[po + 10]!, ty = 0.5 * (kp * ey - kd * st[po + 11]!), tz = kp * ez - kd * st[po + 12]!;
      for (let k = 0; k < 2; k++) {
        const w = (k === 0 ? wl : wr) / ws;
        if (w < 1e-3) continue;
        tq.add(ik[k]!.hipJoint, -w * tx, -w * ty, -w * tz);
      }
    }
    tq.gravityScale = ff; tq.addGravityS(kin, lumbar);
    tq.gravityScale = ff; tq.addGravityS(kin, thoracic);
    tq.gravityScale = ff; tq.addGravityS(kin, neck);
    tq.gravityScale = ff; tq.addGravityS(kin, head);
    for (let k = 0; k < 2; k++) {
      if (fstate[k] !== 0) continue;
      const g = ik[k]!;
      tq.gravityScale = ff; tq.addGravityS(kin, g.hipJoint);
      tq.gravityScale = ff; tq.addGravityS(kin, g.kneeJoint);
      tq.gravityScale = ff; tq.addGravityS(kin, g.ankleJoint);
    }
    for (let j = 0; j < J; j++) tqLimit[j] = rig.jointMaxTorque[j]! * Math.max(0, ctx.below.torqueScale[j]!) * 0.85;
    tq.emit(ctx.out.assists, tqLimit);
    debug.ffClamp = tq.lastClamp;
  }

  /** The optional external root assist (see the header); always logged. */
  function rootAssist(ctx: BehaviourContext): void {
    aF[0] = 0; aF[1] = 0; aF[2] = 0; aT[0] = 0; aT[1] = 0; aT[2] = 0;
    const cap = params.rootAssistMax;
    if (cap > 0 && s[8] === 0) {
      const mg = M * G;
      aF[0] = M * params.rootAssistKv * (vRefW[0]! - vel[0]!); aF[2] = M * params.rootAssistKv * (vRefW[1]! - vel[2]!);
      const fm = Math.sqrt(aF[0]! * aF[0]! + aF[2]! * aF[2]!), fc = cap * mg;
      if (fm > fc) { aF[0] = aF[0]! * fc / fm; aF[2] = aF[2]! * fc / fm; }
      // trunk tilt beyond the clip's pelvis lean: torque about up × u, opposite
      const sn = ctx.sensors, h = s[1]!;
      const leanRef = 2 * Math.asin(Math.max(-1, Math.min(1, smp.pelvisRotation[0]!)));
      const tx = sn.tilt * sn.tiltDirection[0]! - leanRef * Math.sin(h), tz = sn.tilt * sn.tiltDirection[2]! - leanRef * Math.cos(h);
      const te = Math.sqrt(tx * tx + tz * tz);
      if (params.rootAssistUpright > 0 && te > 1e-4) {
        const mag = Math.min(params.rootAssistUpright * mg * te, cap * mg);
        aT[0] = -mag * tz / te; aT[2] = mag * tx / te;
      }
      if (aF[0] !== 0 || aF[2] !== 0) ctx.out.assists.addForce(pelvis, aF as unknown as [number, number, number]);
      if (aT[0] !== 0 || aT[2] !== 0) ctx.out.assists.addTorque(pelvis, aT as unknown as [number, number, number]);
    }
    debug.assistFrac = Math.sqrt(aF[0]! * aF[0]! + aF[1]! * aF[1]! + aF[2]! * aF[2]!) / (M * G);
    debug.assistImpulse += debug.assistFrac * M * G * ctx.dt;
  }

  function checkHandOver(ctx: BehaviourContext): void {
    if (params.handOver < 0.5 || s[8] !== 0) return;
    const dvx = vel[0]! - velPrev[0]!, dvz = vel[2]! - velPrev[2]!;
    const jump = M * Math.sqrt(dvx * dvx + dvz * dvz);
    const ce = Math.sqrt(xiErr[0]! * xiErr[0]! + xiErr[1]! * xiErr[1]!);
    if (debug.trackErr > params.handOverVelErr) s[4] = s[4]! + ctx.dt; else s[4] = 0;
    let reason = '';
    if (jump > params.handOverImpulse) reason = 'impulse';
    else if (s[4]! >= 0.1) reason = 'velocity';
    else if (ce > params.handOverCapture) reason = 'capture';
    if (reason === '') return;
    s[8] = 1; debug.handOver = reason;
    recEv.distance = ce; recEv.vx = vel[0]!; recEv.vz = vel[2]!; recEv.reason = reason;
    ctx.emit('recover', recEv);
  }

  const tracker: GaitTracker = {
    debug, command,
    setSource(src) { source = src ?? proc; },
    init(landedFoot, vx, vz, heading) { s[13] = landedFoot; s[14] = vx; s[15] = vz; s[16] = heading; s[17] = 1; },
    onStart(ctx) {
      readState(ctx);
      for (let k = 0; k < 2; k++) {
        planted[3 * k] = footPos[3 * k]!; planted[3 * k + 1] = footPos[3 * k + 1]!; planted[3 * k + 2] = footPos[3 * k + 2]!;
        plantedYaw[k] = ctx.sensors.heading;
        fstate[k] = 1; rcPrev[k] = 1; pendingLift[k] = 0;
      }
      if (s[17] === 1) { s[1] = s[16]!; vCmd[0] = s[14]!; vCmd[1] = s[15]!; } else { s[1] = ctx.sensors.heading; vCmd[0] = vel[0]!; vCmd[1] = vel[2]!; }
      plantedYaw[0] = s[1]!; plantedYaw[1] = s[1]!;
      // the landed foot (else the one ahead along the heading) supports; the clip starts just after its touchdown
      let k = s[13]!;
      if (!(k >= 0)) {
        const fx = Math.sin(s[1]!), fz = Math.cos(s[1]!);
        k = (footPos[0]! - footPos[3]!) * fx + (footPos[2]! - footPos[5]!) * fz >= 0 ? 0 : 1;
      }
      sup = k; rf = k; s[21 + k] = 0.001; s[22 - k] = 0;
      const sp = Math.sqrt(vCmd[0]! * vCmd[0]! + vCmd[1]! * vCmd[1]!);
      s[0] = 0; s[19] = Math.sqrt(vel[0]! * vel[0]! + vel[2]! * vel[2]!); s[20] = s[19]!; s[24] = 0.55;
      source.reset?.(k === 0 ? 0.01 : 0.51, s[20]!);
      velPrev[0] = vel[0]!; velPrev[1] = vel[1]!; velPrev[2] = vel[2]!;
      prevOk = false;
      s[7] = 1;
    },
    update(ctx): BehaviourStatus {
      if (s[7] === 0) tracker.onStart!(ctx);
      ctx.out.minSubsteps = 2;
      ctx.out.minVelocityIterations = 40;
      readState(ctx);
      const sn = ctx.sensors, ph = sn.pendulumHeight ?? sn.comHeight;
      s[6] = Math.sqrt(G / Math.max(0.4, ph === ph ? ph : 0.9));
      updateCommand(ctx.dt);
      const sp = Math.sqrt(vCmd[0]! * vCmd[0]! + vCmd[1]! * vCmd[1]!);
      debug.speedCmd = sp; debug.heading = s[1]!; debug.turnRate = s[2]!;
      // clip speed: the command, but at most leadSpeed ahead of (0.3 behind) the body's own speed, so the clip's stride
      // stays one the body can take; the lead is what accelerates the body (capture-point error → shorter steps)
      const vb = vel[0]! * Math.sin(s[1]!) + vel[2]! * Math.cos(s[1]!);
      s[19] = s[19]! + (vb - s[19]!) * Math.min(1, ctx.dt / 0.4);
      const want = Math.min(Math.max(sp, s[19]! - 0.3), s[19]! + params.leadSpeed);
      const lim = 2 * params.maxAccel * ctx.dt;
      s[20] = s[20]! + Math.max(-lim, Math.min(lim, want - s[20]!));
      if (s[20]! < 0) s[20] = 0;
      debug.clipSpeed = s[20]!;
      source.setCommand?.(s[20]!, s[2]!);
      s[0] = s[0]! + ctx.dt * debug.rate;
      smp.weight.fill(0);
      source.sample(s[0]!, smp);
      debug.phase = smp.phase;
      refGeometry();
      if (s[8] === 0) checkGiveUp(ctx);
      logic(ctx);
      writeOutputs(ctx);
      rootAssist(ctx);
      checkHandOver(ctx);
      debug.sup = sup;
      velPrev[0] = vel[0]!; velPrev[1] = vel[1]!; velPrev[2] = vel[2]!;
      return 'running';
    },
  };
  return tracker;
}

/** Rotate (vx, vy, vz) by unit quaternion (x, y, z, w) into out. */
function rot(x: number, y: number, z: number, w: number, vx: number, vy: number, vz: number, out: Float64Array): void {
  const tx = 2 * (y * vz - z * vy), ty = 2 * (z * vx - x * vz), tz = 2 * (x * vy - y * vx);
  out[0] = vx + w * tx + (y * tz - z * ty);
  out[1] = vy + w * ty + (z * tx - x * tz);
  out[2] = vz + w * tz + (x * ty - y * tx);
}

/** out = a·b (xyzw). */
function mulQ(a: ArrayLike<number>, b: ArrayLike<number>, out: Float64Array): void {
  const ax = a[0]!, ay = a[1]!, az = a[2]!, aw = a[3]!, bx = b[0]!, by = b[1]!, bz = b[2]!, bw = b[3]!;
  out[0] = aw * bx + ax * bw + ay * bz - az * by;
  out[1] = aw * by - ax * bz + ay * bw + az * bx;
  out[2] = aw * bz + ax * by - ay * bx + az * bw;
  out[3] = aw * bw - ax * bx - ay * by - az * bz;
}
